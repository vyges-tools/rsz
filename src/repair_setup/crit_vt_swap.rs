//! `SetupCritVtSwapPolicy` (`CRIT_VT_SWAP`, the phase every legacy-compatible list ends with): from
//! the worst violating endpoints (at most 100), a backward walk through the violating fanin
//! (at most 50 critical instances per endpoint) collects the instances whose output slack
//! violates; each is swapped to its best VT-equivalent cell (`selectBetterRfDriveVtCell`) in one
//! batch, then the timer is updated once.
//!
//! `CAPTURE_VT_SWAP` (OpenROAD #12230) is the same policy with `capture_only`: of the critical
//! instances it swaps only the capture registers, each to the VT that shortens its setup check.
//!
//! The batch commits in discovery order (upstream a5756aefab: a vector, where an
//! `unordered_map<Instance*>` once gave a heap order) — the order shows through the
//! max-capacitance guard on a fanin net two swaps share.

use std::collections::{BTreeSet, HashSet};

use vyges_sta::fuzzy;
use vyges_sta::graph::EdgeKind;
use vyges_sta::graph::Graph;
use vyges_sta::liberty::{Direction, Model, Role, MAX, MIN};
use vyges_sta::search::Search;
use vyges_sta::netlist::Conn;

use super::{replacement_preserves_max_cap, CapCheck, MoveResult, Repair, Stop};
use crate::order::LibcxxHeap;
use crate::repair_timing::{collect_violating, Move};

/// `kMaxCritEndpoints`, `kMaxCritInstancesPerEndpoint`.
const MAX_CRIT_ENDPOINTS: usize = 100;
const MAX_CRIT_INSTANCES_PER_ENDPOINT: usize = 50;

/// One critical instance: its cell, its best VT cell, its fanin nets' capacitance checks.
struct CritInst {
    inst: String,
    cell: String,
    best: String,
    /// `outputPin(inst)`: its first output pin in the instance's pin order ([`first_output_port`]).
    out_pin: Option<String>,
    /// `getInstanceSlack`: the target's slack.
    slack: f32,
    fanin_caps: Vec<(String, Vec<CapCheck>)>,
    /// A capture register (OpenROAD #12230): the VT that shortens its setup check, which the swap
    /// takes instead of `best`.
    capture: Option<String>,
}

/// `Resizer::checkAndMarkVTSwappable`: not marked, not dont_touch, a logic standard cell with a
/// liberty cell and a better VT cell (`selectBetterRfDriveVtCell`) — the best cell; otherwise
/// marked not swappable.
fn check_and_mark_vt_swappable(ctx: &super::Ctx<'_>, dont_touch: &BTreeSet<String>, inst: &str, cell: &str, not_swappable: &mut HashSet<String>) -> Option<String> {
    if not_swappable.contains(inst) {
        return None;
    }
    let best = if dont_touch.contains(inst) || !ctx.sizing.masters.get(cell).is_some_and(|m| m.logic_std) || ctx.libs.link_cell(cell).is_none() {
        None
    } else {
        super::select_better_rf_drive_vt_cell(ctx, cell)
    };
    if best.is_none() {
        not_swappable.insert(inst.to_string());
    }
    best
}

impl Repair<'_, '_> {
    /// `SetupCritVtSwapPolicy::iterate`; `capture_only` for CAPTURE_VT_SWAP, which only
    /// `-skip_vt_swap` skips.
    pub(super) fn crit_vt_swap_phase(&mut self, capture_only: bool) -> Result<(), Stop> {
        // `hasVtSwapCells`: the dont_use VTs count (OpenROAD #12236)
        if crit_vt_swap_skipped(capture_only, self.args.skip_crit_vt_swap, self.args.skip_vt_swap) || self.ctx.vt_count_with_dont_use < 2 {
            return Ok(());
        }
        self.trk_capture_pre_phase_slack()?;
        if self.swap_vt_crit_cells(capture_only)? {
            self.retime(&[])?;
        }
        self.trk_phase_summary("VT Swap Phase Summary", None)
    }

    /// `swapVTCritCells`: the critical instances of the worst violating endpoints' fanin cones,
    /// each VT-swapped (`VtSwapCandidate::applyReplacement`: the max-capacitance guard, then
    /// `replaceCell`); the batch accepted and the timer updated when any swap was made.
    fn swap_vt_crit_cells(&mut self, capture_only: bool) -> Result<bool, Stop> {
        let mut ends = collect_violating(&self.timing.ends, self.ctx.margin);
        ends.truncate(MAX_CRIT_ENDPOINTS);
        let ends: Vec<String> = ends.into_iter().map(|e| e.pin).collect();
        let mut not_swappable: HashSet<String> = HashSet::new();
        let crit = self.collect_crit_insts(&ends, &mut not_swappable)?;
        self.debug("swap_crit_vt", 1, format!("identified {} critical instances", crit.len()));
        let dont_touch = self.design.net_info().dont_touch_insts.clone();
        let mut changed = false;
        for c in &crit {
            if check_and_mark_vt_swappable(self.ctx, &dont_touch, &c.inst, &c.cell, &mut not_swappable).is_none() {
                continue;
            }
            // A capture register swaps to its capture VT; CAPTURE_VT_SWAP swaps nothing else.
            let Some(best) = swap_cell(c, capture_only) else {
                cap_trace(|| format!("VYGC|skip_not_capture|{}", c.inst));
                continue;
            };
            cap_trace(|| format!("VYGC|swap|{}|{}|{best}|capture={}", c.inst, c.cell, c.capture.is_some()));
            // Level 2: each swap's output pin becomes the current endpoint and is tracked as a
            // violator (`trackViolatorWithTimingInfo`: the pin's slack read now, the target's
            // slack); the attempt is tracked before the apply, whatever the guard decides.
            if let (true, Some(out)) = (self.moves.is_some(), c.out_pin.as_deref()) {
                self.trk_set_current_endpoint(out)?;
                self.trk_violator_with_timing_info(out, c.slack)?;
                self.trk_attempt(out, Move::VtSwap)?;
            }
            if !replacement_preserves_max_cap(self.ctx.libs, &c.cell, best, &c.fanin_caps) {
                cap_trace(|| format!("VYGC|commit|{}|false", c.inst));
                self.debug("vt_swap_move", 2, format!("REJECT VTSwapMove {}: {} -> {} violates max capacitance", c.inst, c.cell, best));
                continue;
            }
            self.design.swap_master(&c.inst, best).map_err(|e| Stop::error("RSZ-REPLACE", e))?;
            cap_trace(|| format!("VYGC|commit|{}|true", c.inst));
            self.debug("vt_swap_move", 1, format!("ACCEPT VTSwapMove {}: {} -> {}", c.inst, c.cell, best));
            self.commit(MoveResult { kind: Move::VtSwap, count: 1, insts: vec![c.inst.clone()] });
            changed = true;
            self.debug("swap_crit_vt", 1, format!("inst {} did crit VT swap", c.inst));
        }
        // `acceptPendingMoves` / `rejectPendingMoves`, each with the tracker's flush.
        if changed {
            self.committer.accept_pending();
            if let Some(m) = self.moves.as_mut() {
                m.commit_moves();
            }
            self.retime(&[])?;
            self.num_viols = collect_violating(&self.timing.ends, self.ctx.margin).len() as i64;
        } else if let Some(m) = self.moves.as_mut() {
            m.reject_moves();
        }
        Ok(changed)
    }

    /// `traverseFaninCone` over each endpoint in order, in one timer read: from the endpoint, the
    /// violating fanin worst slack first (in-edges newest first; a register clock pin not followed), each
    /// swappable instance whose worst output slack violates collected once, at most 50 new ones
    /// per endpoint.
    fn collect_crit_insts(&mut self, ends: &[String], not_swappable: &mut HashSet<String>) -> Result<Vec<CritInst>, Stop> {
        let edits = self.design.take_timer_edits();
        self.timer.trace_at = self.out.trace.len();
        let ctx = self.ctx;
        let margin = ctx.margin;
        let design: &dyn super::SetupDesign = &*self.design;
        let dont_touch = &design.net_info().dont_touch_insts;
        let mut result: Vec<CritInst> = Vec::new();
        // Under a group, `findGroupFanout`'s side: whether its startpoints are inputs (None: any).
        let group_side = ctx.path_group.map(crate::path_group::group_starts_at_input);
        super::timed_all(ctx, design.as_design(), &mut self.timer, edits, |gs, ss, cs| {
            let (g, s) = (&gs[0], &ss[0]);
            let parasitics = std::slice::from_ref(design.parasitics(0));
            let sc = crate::timing::Scenes::new(std::slice::from_ref(g));
            let ideal: BTreeSet<usize> = g.ideal_clock.iter().copied().collect();
            // `Vertex::isRegClk`: the from pin of a clock-to-output arc.
            let is_reg_clk = |v: usize| is_reg_clk(g, v);
            // OpenROAD #12376: a group the SDC defines (`isSdcGroup`) is walked along each
            // endpoint's worst group path, not through a fanin cone.
            let user_group = ctx.path_group.filter(|n| crate::path_group::is_user_group(n));
            let group_fanout = group_side.filter(|_| user_group.is_none()).map(|from_inputs| find_group_fanout(g, &cs[0], from_inputs, &is_reg_clk));
            let group_ends = user_group.map(|n| s.group_path_ends(n, MAX, usize::MAX, -vyges_sta::search::INF_SLACK, vyges_sta::search::INF_SLACK)).unwrap_or_default();
            let mut visited: HashSet<usize> = HashSet::new();
            let mut crit_set: HashSet<String> = HashSet::new();
            for end in ends {
                let Some(ev) = (0..g.vertices.len()).find(|&x| &g.vname(x) == end && s.is_endpoint(x)) else { continue };
                if user_group.is_none() && !visited.insert(ev) {
                    continue;
                }
                let mut endpoint_insts = 0;
                let fanins = |cur: usize| {
                    // Under a group: logic no group startpoint reaches carries none of its paths.
                    let in_group = |f: usize| !matches!(&group_fanout, Some(r) if !r.contains(&f));
                    // A clock gate's clock pin is not a register clock, and is not followed either
                    // (`sta_->isClock(pin)`, OpenROAD #12261).
                    g.in_edges[cur].iter().rev().map(|&e| g.edges[e].from).filter(|&f| !is_reg_clk(f) && !cs[0].contains(&f) && in_group(f)).map(|f| (f, s.slack_of(f, MAX, None))).collect::<Vec<_>>()
                };
                let mut visit = |cur: usize| {
                    cap_trace(|| {
                        let inst = match &g.vertices[cur].conn {
                            Conn::Inst(k, _) => g.netlist.insts[*k].0.clone(),
                            _ => String::new(),
                        };
                        format!("VYGC|pop|{}|{}|{inst}", g.vname(cur), ce6(super::slack_over_scenes(gs, ss, cur, MAX, None)))
                    });
                    // Under a group an instance counts only through an output (its own delay on
                    // the group's paths; the endpoint's register is reached by its data pin).
                    let counted = counts_instance(group_fanout.is_some(), g.vertices[cur].is_driver);
                    if let (true, Conn::Inst(k, _)) = (counted, &g.vertices[cur].conn) {
                        let (inst, cell) = (&g.netlist.insts[*k].0, &g.netlist.insts[*k].1);
                        // A clock gate ends its enable check, but its delay is on the clock of
                        // every register it gates (`drivesClock`, OpenROAD #12261): never swapped,
                        // nor marked.
                        if drives_clock(g, &cs[0], *k) {
                            return endpoint_insts < MAX_CRIT_INSTANCES_PER_ENDPOINT;
                        }
                        if let Some(best) = check_and_mark_vt_swappable(ctx, dont_touch, inst, cell, not_swappable) {
                            // `getInstanceSlack`: the least (`std::min`) slack over the output pins.
                            let mut inst_slack = f32::MAX;
                            for (u, ux) in g.vertices.iter().enumerate() {
                                if ux.is_driver && matches!(&ux.conn, Conn::Inst(j, _) if j == k) {
                                    inst_slack = inst_slack.min(s.slack_of(u, MAX, None));
                                }
                            }
                            // `outputPin(inst)`: the first any-output pin in the instance's pin
                            // iterator order (its master's terminals, as LEF orders them).
                            let out_pin = first_output_port(ctx.master_pins.get(cell).map(Vec::as_slice).unwrap_or_default(), |port| ctx.libs.link_cell(cell).and_then(|c| c.port(port)).map(|p| p.direction))
                                .and_then(|port| (0..g.vertices.len()).find(|&u| g.vertices[u].port() == Some(port) && matches!(&g.vertices[u].conn, Conn::Inst(j, _) if j == k)).map(|u| g.vname(u)));
                            // OpenROAD #12230: a register reached through its data pin that is not
                            // critical by its outputs is critical by its setup check (`captureSlack`),
                            // swapped only to a VT that shortens that check (`bestCaptureVtCell`).
                            let mut capture = None;
                            if !fuzzy::less(inst_slack, margin) && group_fanout.is_none() && user_group.is_none() {
                                let capture_slack = capture_slack(gs, ss, &cs[0], *k);
                                cap_trace(|| format!("VYGC|capslack|{inst}|inst={}|capture={}", ce6(inst_slack), ce6(capture_slack)));
                                if capture_vt_swap_applies(inst_slack, capture_slack, margin) {
                                    let best = best_capture_vt_cell(ctx, gs, ss, inst, cell);
                                    cap_trace(|| format!("VYGC|capcell|{inst}|{}", best.as_deref().unwrap_or("-")));
                                    if let Some(cell) = best {
                                        capture = Some(cell);
                                        inst_slack = capture_slack;
                                    }
                                }
                            }
                            cap_trace(|| format!("VYGC|inst|{inst}|best={best}|slack={}", ce6(inst_slack)));
                            if fuzzy::less(inst_slack, margin) && crit_set.insert(inst.clone()) {
                                endpoint_insts += 1;
                                let mut fanin_caps = Vec::new();
                                for (u, ux) in g.vertices.iter().enumerate() {
                                    if ux.is_driver || !matches!(&ux.conn, Conn::Inst(j, _) if j == k) {
                                        continue;
                                    }
                                    let is_input = ctx.libs.link_cell(cell).and_then(|c| c.port(ux.port()?)).is_some_and(|p| p.direction == Direction::Input);
                                    // The target has no scene or path (`Target::mode` is null), so no
                                    // register clock pin is skipped (`max_cap_skips_pin(_, None)`);
                                    // a scan pin is.
                                    let scan = ctx.libs.link_cell(cell).zip(ux.port()).is_some_and(|(c, port)| super::is_scan_pin(c, port));
                                    if !is_input || scan {
                                        continue;
                                    }
                                    let checks = crate::timing::net_drivers(g, u)
                                        .into_iter()
                                        .map(|d| {
                                            let (cap, max_cap, slack, limited, _) = crate::timing::check_capacitance(&sc, d, parasitics, &ideal, self.ctx.limits);
                                            CapCheck { cap, max_cap, slack, limited }
                                        })
                                        .collect();
                                    fanin_caps.push((ux.port().map(str::to_string).unwrap_or_default(), checks));
                                }
                                result.push(CritInst { inst: inst.clone(), cell: cell.clone(), best, out_pin, slack: inst_slack, fanin_caps, capture });
                            }
                        }
                    }
                    endpoint_insts < MAX_CRIT_INSTANCES_PER_ENDPOINT
                };
                if user_group.is_some() {
                    // `collectGroupPathInsts`: the endpoint's worst group path
                    // (`findWorstSlackPath`), walked back from the endpoint to its startpoint, each
                    // driver pin's instance considered (capped per endpoint, nearest first).
                    let Some(e) = group_ends.iter().find(|e| e.vertex == ev) else { continue };
                    for v in group_path_drivers(g, s, ev, e.path) {
                        if !visit(v) {
                            break;
                        }
                    }
                } else {
                    walk_fanin_cone(ev, s.slack_of(ev, MAX, None), margin, &mut visited, fanins, &mut visit);
                }
            }
            Ok(())
        })?;
        Ok(result)
    }
}

/// `collectGroupPathInsts`' walk: the vertices of the path ending at `end` (its `k`-th path), from
/// the endpoint back to its startpoint — the launching register's output, past which the clock
/// network lies, or the root — the driver pins only.
fn group_path_drivers(g: &vyges_sta::graph::Graph<'_>, s: &vyges_sta::search::Search<'_, '_>, end: usize, k: usize) -> Vec<usize> {
    let mut out = Vec::new();
    let Some(mut p) = s.paths[end].get(k).copied() else { return out };
    let mut v = end;
    loop {
        if g.vertices[v].is_driver {
            out.push(v);
        }
        let Some(prev) = p.prev else { break };
        if super::edge_arc_set(g, prev.edge).is_some_and(|a| matches!(a.role, Role::RegClkToQ | Role::LatchEnToQ)) {
            break;
        }
        let Some(q) = s.paths[prev.vertex].iter().find(|q| q.tag == prev.tag).copied() else { break };
        p = q;
        v = prev.vertex;
    }
    out
}

/// `traverseFaninCone`'s capture test (OpenROAD #12230): an instance not critical by its
/// outputs whose checked data inputs violate the margin.
fn capture_vt_swap_applies(inst_slack: f32, capture_slack: f32, margin: f32) -> bool {
    !fuzzy::less(inst_slack, margin) && fuzzy::less(capture_slack, margin)
}

/// The phase's skip (`SetupCritVtSwapPolicy::iterate`): CAPTURE_VT_SWAP only by `-skip_vt_swap`,
/// CRIT_VT_SWAP by either flag.
fn crit_vt_swap_skipped(capture_only: bool, skip_crit_vt_swap: bool, skip_vt_swap: bool) -> bool {
    if capture_only {
        skip_vt_swap
    } else {
        skip_crit_vt_swap || skip_vt_swap
    }
}

/// The cell `swapVTCritCells` swaps a critical instance to: a capture register's capture VT, else
/// the drive-strength best — except under CAPTURE_VT_SWAP, which swaps capture registers only.
fn swap_cell(c: &CritInst, capture_only: bool) -> Option<&str> {
    match (&c.capture, capture_only) {
        (Some(cell), _) => Some(cell),
        (None, true) => None,
        (None, false) => Some(&c.best),
    }
}

/// `SetupCritVtSwapPolicy::captureSlack`: the worst setup slack (over every scene) at the
/// instance's input pins that are off the clock network and end a timing check between two pins
/// (`hasChecks`); `f32::MAX` with none. Any checked input counts, register or not.
fn capture_slack(gs: &[Graph<'_>], ss: &[Search<'_, '_>], clock_network: &BTreeSet<usize>, inst: usize) -> f32 {
    let g = &gs[0];
    let mut worst = f32::MAX;
    for (u, ux) in g.vertices.iter().enumerate() {
        if ux.is_driver || !matches!(&ux.conn, Conn::Inst(j, _) if *j == inst) || clock_network.contains(&u) {
            continue;
        }
        if has_checks(g, u) {
            worst = worst.min(super::slack_over_scenes(gs, ss, u, MAX, None));
        }
    }
    worst
}

/// `Vertex::hasChecks`: a timing check between two pins (`isTimingCheckBetween`) ends at it.
fn has_checks(g: &Graph<'_>, v: usize) -> bool {
    g.in_edges[v].iter().any(|&e| match g.edges[e].kind {
        EdgeKind::Gate { set } => g.arc_set(e, set).is_check_between(),
        _ => false,
    })
}

/// `bestCaptureVtCell`: of the register's VT equivalents (`getVTEquivCells`, in their order), the
/// one with the largest [`capture_setup_gain`]; ties keep the earlier; None when none gains.
fn best_capture_vt_cell(ctx: &super::Ctx<'_>, gs: &[Graph<'_>], ss: &[Search<'_, '_>], inst: &str, current: &str) -> Option<String> {
    let gains = ctx.sizing.vt_equiv_cells(current, ctx.vt_category_count).into_iter().map(|cand| {
        let gain = capture_setup_gain(ctx, gs, ss, inst, current, &cand);
        cap_trace(|| format!("VYGC|gain|{inst}|{cand}|{}", ce6(gain)));
        (cand, gain)
    });
    best_gain(gains)
}

/// The candidate whose gain is strictly the largest above zero, the first of equals.
fn best_gain(gains: impl IntoIterator<Item = (String, f32)>) -> Option<String> {
    let mut best = None;
    let mut best_gain = 0.0f32;
    for (cand, gain) in gains {
        if gain > best_gain {
            best_gain = gain;
            best = Some(cand);
        }
    }
    best
}

/// `captureSetupGain(inst, cell)`: the setup TNS that swapping the register to `cand` recovers at
/// its data inputs. For each of the current cell's setup and hold arc sets, per checked pin and
/// check kind, per data transition, the worst margin increase over every scene and clock edge: the
/// candidate's check value less the current one's, both read from their tables at the clock pin's
/// slew (an ideal clock's slew when ideal) and the data pin's slew of the check's min/max. Then the
/// gain sums, over the setup checks, the negative slack regained; 0 when a check is pushed into or
/// deeper into violation, or when a pin, port, arc or check table is missing.
fn capture_setup_gain(ctx: &super::Ctx<'_>, gs: &[Graph<'_>], ss: &[Search<'_, '_>], inst: &str, current: &str, cand: &str) -> f32 {
    if cand == current {
        return 0.0;
    }
    let (Some(cur), Some(cand_link)) = (ctx.libs.link_cell(current), ctx.libs.link_cell(cand)) else { return 0.0 };
    let g0 = &gs[0];
    // (data vertex, setup) in first-seen order, each with its per-transition margin increase.
    let mut deltas: Vec<((usize, bool), [f32; 2])> = Vec::new();
    for (set_index, arc_set) in cur.arc_sets.iter().enumerate() {
        let setup = arc_set.role == Role::Setup;
        if !setup && arc_set.role != Role::Hold {
            continue;
        }
        let clk = crate::timing::vertex_named(g0, &format!("{inst}/{}", arc_set.from), false);
        let data = crate::timing::vertex_named(g0, &format!("{inst}/{}", arc_set.to), false);
        let (Some(clk), Some(data)) = (clk, data) else { return 0.0 };
        if cand_link.port(&arc_set.from).is_none() || cand_link.port(&arc_set.to).is_none() {
            return 0.0;
        }
        let mm = if setup { MAX } else { MIN };
        let at = match deltas.iter().position(|(k, _)| *k == (data, setup)) {
            Some(at) => at,
            None => {
                deltas.push(((data, setup), [f32::NEG_INFINITY; 2]));
                deltas.len() - 1
            }
        };
        for (k, g) in gs.iter().enumerate() {
            let (Some(scene_cur), Some(scene_cand)) = (ctx.libs.scene_cell(k, current), ctx.libs.scene_cell(k, cand)) else { return 0.0 };
            let Some(scene_set) = scene_cur.arc_sets.get(set_index) else { return 0.0 };
            let (Some(ck), Some(dv)) = (super::same_vertex(g0, g, clk), super::same_vertex(g0, g, data)) else { return 0.0 };
            for arc in &scene_set.arcs {
                let (clk_rf, data_rf) = (arc.from_rf, arc.to_rf);
                // The candidate's arc with the same edges, the last of its same-role sets between
                // the two ports.
                let cand_arc = scene_cand.arc_sets.iter().filter(|s| s.from == arc_set.from && s.to == arc_set.to && s.role == arc_set.role).flat_map(|s| s.arcs.iter()).rev().find(|a| a.from_rf == clk_rf && a.to_rf == data_rf);
                let (Model::Check(table), Some(Model::Check(cand_table))) = (&arc.model, cand_arc.map(|a| &a.model)) else { return 0.0 };
                let clk_slew = if g.ideal_clock.contains(&ck) { g.ideal_clock_slew.get(&ck).map_or(0.0, |s| s[clk_rf][mm]) } else { g.slew[ck][clk_rf][mm] };
                let data_slew = g.slew[dv][data_rf][mm];
                let margin = check_value(table, clk_slew, data_slew);
                let cand_margin = check_value(cand_table, clk_slew, data_slew);
                let delta = &mut deltas[at].1[data_rf];
                *delta = delta.max(cand_margin - margin);
                cap_trace(|| format!("VYGC|term|{inst}|{cand}|{}|setup={}|clk_rf={}|data_rf={}|clk_slew={}|data_slew={}|margin={}|cand={}", g.vname(dv), setup, RF_NAME[clk_rf], RF_NAME[data_rf], ce6(clk_slew), ce6(data_slew), ce6(margin), ce6(cand_margin)));
            }
        }
    }
    // The reference walks a `std::unordered_map` keyed by (vertex, setup): libc++ links a key
    // landing in an empty bucket at the front of its node list, so distinct buckets come back
    // newest first. The verdict does not depend on the order; the trace and, across several
    // checked pins, the float sum do.
    let mut gain = 0.0f32;
    for ((v, setup), rf_delta) in deltas.iter().rev() {
        let mm = if *setup { MAX } else { MIN };
        let slacks = [0, 1].map(|rf| super::slack_over_scenes(gs, ss, *v, mm, Some(rf)));
        for rf in 0..2 {
            if rf_delta[rf].is_finite() && slacks[rf].is_finite() {
                cap_trace(|| format!("VYGC|key|{inst}|{cand}|{}|setup={}|rf={}|slack={}|delta={}", g0.vname(*v), setup, RF_NAME[rf], ce6(slacks[rf]), ce6(rf_delta[rf])));
            }
        }
        match setup_gain_term(*setup, rf_delta, &slacks) {
            None => return 0.0,
            Some(term) => gain += term,
        }
    }
    gain
}

/// One `captureSetupGain` check: over the transitions with a finite margin increase and a finite
/// slack, the worst slack before and after (slack less the increase). None (the swap is refused)
/// when after falls fuzzily below `min(before, 0)`; else a setup check's TNS regained,
/// `min(after, 0) − min(before, 0)`, a hold check's 0.
fn setup_gain_term(setup: bool, rf_delta: &[f32; 2], slacks: &[f32; 2]) -> Option<f32> {
    let (mut before, mut after) = (f32::INFINITY, f32::INFINITY);
    for rf in 0..2 {
        if !rf_delta[rf].is_finite() || !slacks[rf].is_finite() {
            continue;
        }
        before = before.min(slacks[rf]);
        after = after.min(slacks[rf] - rf_delta[rf]);
    }
    if !before.is_finite() {
        return Some(0.0);
    }
    if fuzzy::less(after, before.min(0.0)) {
        return None;
    }
    Some(if setup { after.min(0.0) - before.min(0.0) } else { 0.0 })
}

/// `RiseFall::name()`.
const RF_NAME: [&str; 2] = ["rise", "fall"];

/// The capture sweep's trace (`VYGES_RSZ_CAP_TRACE`, a file appended to): the lines the
/// instrumented reference prints with `VYG_CAP` (`rsz-cap-patch.py`), in the same order.
fn cap_trace(line: impl FnOnce() -> String) {
    let Some(path) = std::env::var_os("VYGES_RSZ_CAP_TRACE") else { return };
    use std::io::Write;
    if let Ok(mut f) = std::fs::OpenOptions::new().append(true).create(true).open(path) {
        let _ = writeln!(f, "{}", line());
    }
}

/// `fmt`'s `{:.6e}`: six decimals, the exponent signed and at least two digits.
fn ce6(x: f32) -> String {
    let s = format!("{x:.6e}");
    match s.split_once('e') {
        Some((m, e)) => {
            let e: i32 = e.parse().unwrap_or(0);
            format!("{m}e{}{:02}", if e < 0 { '-' } else { '+' }, e.abs())
        }
        None => s,
    }
}

/// `CheckTableModel::checkDelay`: the table at the related (clock) pin and constrained (data) pin
/// transitions, no output load.
fn check_value(table: &vyges_sta::table::Table, clk_slew: f32, data_slew: f32) -> f32 {
    let pick = |a: usize| match table.axes.get(a).map(|x| x.var) {
        Some(vyges_sta::table::AxisVar::RelatedPinTransition) => clk_slew,
        Some(vyges_sta::table::AxisVar::ConstrainedPinTransition) => data_slew,
        _ => 0.0,
    };
    table.find_value(pick(0), pick(1), pick(2))
}

/// `SetupCritVtSwapPolicy::outputPin`: the first of the instance's pins (`pinIterator`, its
/// master's terminals in order) whose direction `isAnyOutput` — output, tristate or bidirect.
fn first_output_port(ports: &[String], direction: impl Fn(&str) -> Option<Direction>) -> Option<&str> {
    ports.iter().map(String::as_str).find(|p| matches!(direction(p), Some(Direction::Output | Direction::Tristate | Direction::Bidirect)))
}

/// `SetupCritVtSwapPolicy::drivesClock(inst)` (OpenROAD #12261): an output pin of the instance is
/// in the clock network (`sta_->isClock(pin, cmdMode)`).
fn drives_clock(g: &vyges_sta::graph::Graph<'_>, clock_network: &BTreeSet<usize>, inst: usize) -> bool {
    g.vertices.iter().enumerate().any(|(u, ux)| ux.is_driver && matches!(&ux.conn, Conn::Inst(j, _) if *j == inst) && clock_network.contains(&u))
}

/// `Vertex::isRegClk`: the from pin of a clock-to-output arc.
fn is_reg_clk(g: &vyges_sta::graph::Graph<'_>, v: usize) -> bool {
    g.out_edges[v].iter().any(|&e| match g.edges[e].kind {
        EdgeKind::Gate { set } => {
            let vx = &g.vertices[g.edges[e].to];
            vx.lib.and_then(|l| g.libs.get(l)).and_then(|l| l.cells.get(vx.cell.as_deref()?)).is_some_and(|c| matches!(c.arc_sets[set].role, Role::RegClkToQ | Role::LatchEnToQ))
        }
        _ => false,
    })
}

/// Whether `traverseFaninCone` counts the instance of a pin it pops: under a group only through
/// an output (its own delay on the group's paths; the endpoint's register is reached by its data
/// pin), else through any pin.
fn counts_instance(group: bool, driver: bool) -> bool {
    !group || driver
}

/// `findGroupFanout`: every vertex a group startpoint reaches — from each top input, or each
/// register output (`Resizer::isRegister`: a sequential cell's), on its side of the group
/// (`startpointInGroup`: a top input exactly when the group starts at inputs) and off the clock
/// network, forward through every edge but a timing check and one into a register clock pin.
fn find_group_fanout(g: &vyges_sta::graph::Graph<'_>, clock_network: &BTreeSet<usize>, from_inputs: Option<bool>, is_reg_clk: &dyn Fn(usize) -> bool) -> HashSet<usize> {
    let register = |v: usize| {
        let vx = &g.vertices[v];
        vx.lib.and_then(|l| g.libs.get(l)).and_then(|l| l.cells.get(vx.cell.as_deref()?)).is_some_and(|c| c.is_sequential())
    };
    let seeds: Vec<usize> = (0..g.vertices.len()).filter(|&v| is_group_start(g.vertices[v].is_driver, clock_network.contains(&v), g.is_port(v), register(v), from_inputs)).collect();
    // An edge is followed unless it is a timing check or ends at a register clock pin.
    let next = |v: usize| -> Vec<usize> {
        g.out_edges[v]
            .iter()
            .filter(|&&e| !matches!(g.edges[e].kind, EdgeKind::Gate { set } if g.arc_set(e, set).role.is_timing_check()))
            .map(|&e| g.edges[e].to)
            .filter(|&to| !is_reg_clk(to))
            .collect()
    };
    reach_forward(&seeds, next)
}

/// A `findGroupFanout` seed: a driver off the clock network that is a top input or a register
/// output, a top input exactly when the group starts at inputs (`startpointInGroup`; either when
/// it starts anywhere, `kAny`).
fn is_group_start(driver: bool, on_clock: bool, input: bool, register: bool, from_inputs: Option<bool>) -> bool {
    driver && !on_clock && (input || register) && from_inputs.is_none_or(|f| input == f)
}

/// Breadth first from `seeds` along `next`: every vertex reached, the seeds included.
fn reach_forward(seeds: &[usize], next: impl Fn(usize) -> Vec<usize>) -> HashSet<usize> {
    let mut reached: HashSet<usize> = HashSet::new();
    let mut queue: std::collections::VecDeque<usize> = std::collections::VecDeque::new();
    for &v in seeds {
        if reached.insert(v) {
            queue.push_back(v);
        }
    }
    while let Some(v) = queue.pop_front() {
        for to in next(v) {
            if reached.insert(to) {
                queue.push_back(to);
            }
        }
    }
    reached
}

/// `traverseFaninCone`'s walk (6d88a0eb5b8): a min-slack `std::priority_queue` of (slack, vertex),
/// ordered by slack alone, seeded with the endpoint; each popped vertex is visited, then its
/// fanins (in the order given) not yet visited whose slack violates the margin are queued and
/// marked visited. The walk stops when the queue empties or `visit` reports the cap reached.
/// Equal slacks pop in the libc++ heap's order.
fn walk_fanin_cone(start: usize, start_slack: f32, margin: f32, visited: &mut HashSet<usize>, fanins: impl Fn(usize) -> Vec<(usize, f32)>, mut visit: impl FnMut(usize) -> bool) {
    let mut queue = LibcxxHeap::new(|a: &(f32, usize), b: &(f32, usize)| a.0 > b.0);
    queue.push((start_slack, start));
    while let Some((_, cur)) = queue.pop() {
        let more = visit(cur);
        for (fanin, slack) in fanins(cur) {
            if !visited.contains(&fanin) && fuzzy::less(slack, margin) {
                queue.push((slack, fanin));
                visited.insert(fanin);
            }
        }
        if !more {
            break;
        }
    }
}

#[cfg(test)]
mod tests {
    /// Rule (`outputPin`, upstream a5756aefab's tracker): the output pin a CRIT_VT swap is tracked
    /// at is the first any-output pin in the master's terminal order, not the first driver vertex
    /// the graph made — on a two-output cell (`COUT`, `SUM`) the two can differ, and the tracker
    /// then counts the swap at another pin than a later reroute of the same instance.
    #[test]
    fn the_tracked_output_pin_is_the_first_any_output_in_terminal_order() {
        use vyges_sta::liberty::Direction::*;
        let ports: Vec<String> = ["A", "B", "CI", "COUT", "SUM"].iter().map(|p| p.to_string()).collect();
        let dir = |p: &str| Some(if matches!(p, "COUT" | "SUM") { Output } else { Input });
        assert_eq!(super::first_output_port(&ports, dir), Some("COUT"));
        let ports: Vec<String> = ["A", "Z", "Y"].iter().map(|p| p.to_string()).collect();
        assert_eq!(super::first_output_port(&ports, |p| Some(match p { "A" => Input, "Z" => Tristate, _ => Output })), Some("Z"));
        assert_eq!(super::first_output_port(&ports, |p| Some(if p == "A" { Input } else { Internal })), None);
    }

    use super::*;

    /// Rules (`SetupCritVtSwapPolicy::findGroupFanout`, `PathGroupFilter::startpointInGroup`):
    /// a group's startpoints are the top inputs (in2reg, in2out) or the register outputs
    /// (reg2reg, reg2out), never a clock-network pin nor a load; the fanout is everything they
    /// reach forward, the walk stopping at a timing check and at a register clock pin (handed in
    /// `next`).
    #[test]
    fn a_groups_fanout_starts_on_its_side() {
        // (driver, on_clock, input, register)
        assert!(is_group_start(true, false, true, false, Some(true)));
        assert!(!is_group_start(true, false, true, false, Some(false)), "an input is no reg2reg start");
        assert!(is_group_start(true, false, false, true, Some(false)));
        assert!(!is_group_start(true, false, false, true, Some(true)), "a register is no in2reg start");
        assert!(!is_group_start(true, true, false, true, Some(false)), "a clock-network pin is none");
        assert!(!is_group_start(false, false, false, true, Some(false)), "a register's input is none");
        assert!(!is_group_start(true, false, false, false, Some(false)), "a combinational output is none");
        // gated_clock (`kAny`): an input and a register output both start it.
        assert!(is_group_start(true, false, true, false, None) && is_group_start(true, false, false, true, None));
        let next = [vec![1], vec![2, 3], vec![], vec![1]];
        let r = reach_forward(&[0], |v| next[v].clone());
        assert_eq!(r, HashSet::from([0, 1, 2, 3]));
        assert_eq!(reach_forward(&[2], |v| next[v].clone()), HashSet::from([2]));
    }

    /// Rules (`findGroupFanout` on a graph): reg2reg reaches from every register output on; in2reg
    /// from the inputs off the clock network, and an input driving a register's clock pin stops
    /// there (that register's output is not reached through it).
    #[test]
    fn a_groups_fanout_stops_at_register_clock_pins() {
        const D: &str = r#"cell_rise (t) { values ("0.01, 0.01", "0.01, 0.01"); } rise_transition (t) { values ("0.01, 0.01", "0.01, 0.01"); }
          cell_fall (t) { values ("0.01, 0.01", "0.01, 0.01"); } fall_transition (t) { values ("0.01, 0.01", "0.01, 0.01"); }"#;
        const C: &str = r#"rise_constraint (t) { values ("0.01, 0.01", "0.01, 0.01"); } fall_constraint (t) { values ("0.01, 0.01", "0.01, 0.01"); }"#;
        let lib = format!(
            r#"library (t) {{ time_unit : "1ns"; capacitive_load_unit (1, pf);
          lu_table_template (t) {{ variable_1 : input_net_transition; variable_2 : total_output_net_capacitance; index_1 ("0, 1"); index_2 ("0, 1"); }}
          cell (buf) {{ pin (A) {{ direction : input; capacitance : 0.001; }}
            pin (Z) {{ direction : output; function : "A"; timing () {{ related_pin : "A"; timing_sense : positive_unate; {D} }} }} }}
          cell (dff) {{ ff (IQ, IQN) {{ clocked_on : "CK"; next_state : "D"; }}
            pin (D) {{ direction : input; capacitance : 0.001; timing () {{ related_pin : "CK"; timing_type : setup_rising; {C} }} }}
            pin (CK) {{ direction : input; clock : true; capacitance : 0.001; }}
            pin (Q) {{ direction : output; function : "IQ"; timing () {{ related_pin : "CK"; timing_type : rising_edge; {D} }} }} }} }}"#
        );
        use vyges_sta::netlist::{inst, Conn, Net, Netlist, PortDir};
        let libs = vec![vyges_sta::liberty::Library::read(&vyges_sta::liberty_parse::parse(&lib).unwrap()).unwrap()];
        let i = |k: usize, p: &str| Conn::Inst(k, p.into());
        let netlist = Netlist {
            insts: vec![inst("b1", "buf"), inst("r1", "dff"), inst("b2", "buf"), inst("r2", "dff"), inst("r3", "dff")],
            ports: vec![("clk".into(), PortDir::Input), ("a".into(), PortDir::Input), ("en".into(), PortDir::Input), ("q".into(), PortDir::Output)],
            nets: vec![
                Net { name: "clk".into(), pins: vec![Conn::Port(0), i(1, "CK"), i(3, "CK")] }.into(),
                Net { name: "a".into(), pins: vec![Conn::Port(1), i(0, "A"), i(4, "D")] }.into(),
                Net { name: "n1".into(), pins: vec![i(0, "Z"), i(1, "D")] }.into(),
                Net { name: "n2".into(), pins: vec![i(1, "Q"), i(2, "A")] }.into(),
                Net { name: "n3".into(), pins: vec![i(2, "Z"), i(3, "D")] }.into(),
                Net { name: "en".into(), pins: vec![Conn::Port(2), i(4, "CK")] }.into(),
                Net { name: "q".into(), pins: vec![i(4, "Q"), Conn::Port(3)] }.into(),
            ],
        };
        let g = vyges_sta::graph::Graph::build(&libs, &netlist).unwrap();
        let clocks = crate::timing::clock_pins(&g, &["clk".to_string()]);
        let names = |from_inputs: bool| -> BTreeSet<String> { find_group_fanout(&g, &clocks, Some(from_inputs), &|v| is_reg_clk(&g, v)).into_iter().map(|v| g.vname(v)).collect() };
        let set = |xs: &[&str]| -> BTreeSet<String> { xs.iter().map(|x| x.to_string()).collect() };
        assert_eq!(names(true), set(&["a", "b1/A", "b1/Z", "en", "r1/D", "r3/D"]));
        assert_eq!(names(false), set(&["b2/A", "b2/Z", "q", "r1/Q", "r2/D", "r2/Q", "r3/Q"]));
    }

    /// Rule (`SetupCritVtSwapPolicy::drivesClock` / the fanin walk, OpenROAD #12261): an
    /// instance with an output in the clock network (a clock gate, a clock buffer) is never a
    /// critical VT swap, and a clock-network pin is not walked through.
    /// Rule (`traverseFaninCone` capture cells, OpenROAD #12230): only an instance passing by its
    /// outputs and failing at its checked inputs is a capture swap.
    #[test]
    fn a_register_failing_only_at_its_data_input_is_a_capture_swap() {
        assert!(capture_vt_swap_applies(0.1, -0.2, 0.0));
        assert!(!capture_vt_swap_applies(-0.1, -0.2, 0.0));
        assert!(!capture_vt_swap_applies(0.1, 0.2, 0.0));
        assert!(!capture_vt_swap_applies(0.1, f32::MAX, 0.0));
    }

    /// Rule (`captureSetupGain`'s verdict per check, OpenROAD #12230): over the transitions with a
    /// finite margin increase, the worst slack before and after the swap (slack less the
    /// increase); a check pushed into, or deeper into, violation refuses the swap; a longer margin
    /// on a check with slack to spare is fine; only setup checks add the TNS they regain.
    #[test]
    fn a_capture_swap_gains_the_setup_tns_and_never_breaks_a_check() {
        // setup at -8 ps, the candidate 6 ps shorter on rise only: 6 ps regained
        assert_eq!(setup_gain_term(true, &[-6.0, f32::NEG_INFINITY], &[-8.0, -1.0]), Some(6.0));
        // the worse transition rules: rise -8 -> -2, fall -1 -> -1 (no delta): worst after -2
        assert_eq!(setup_gain_term(true, &[-6.0, f32::NEG_INFINITY], &[-8.0, -1.0]).map(|g| g > 5.9), Some(true));
        // closing past zero regains only to zero
        assert_eq!(setup_gain_term(true, &[-10.0, -10.0], &[-4.0, -3.0]), Some(4.0));
        // a hold check with slack to spare may lose some: no gain, no refusal
        assert_eq!(setup_gain_term(false, &[5.0, 5.0], &[20.0, 30.0]), Some(0.0));
        // a hold check pushed into violation refuses the swap
        assert_eq!(setup_gain_term(false, &[5.0, 5.0], &[3.0, 30.0]), None);
        // a violating hold check the swap improves still adds nothing: only setup counts
        assert_eq!(setup_gain_term(false, &[-2.0, -2.0], &[-4.0, -4.0]), Some(0.0));
        // a setup check made worse refuses it
        assert_eq!(setup_gain_term(true, &[1.0, -1.0], &[-2.0, -2.0]), None);
        // a check with no finite delta or slack counts for nothing
        assert_eq!(setup_gain_term(true, &[f32::NEG_INFINITY; 2], &[-2.0, -2.0]), Some(0.0));
    }

    /// Rule (`bestCaptureVtCell`): the VT equivalent with strictly the largest positive gain, the
    /// first of equals in equivalent order; none when nothing gains (the cell itself gains 0).
    #[test]
    fn the_capture_vt_is_the_first_largest_gain() {
        let g = |xs: &[(&str, f32)]| best_gain(xs.iter().map(|(c, x)| (c.to_string(), *x)));
        assert_eq!(g(&[("R", 0.0), ("L", -1.0), ("SL", 3.0)]), Some("SL".into()), "the larger setup margin of L is never picked");
        assert_eq!(g(&[("SL", 3.0), ("X", 3.0)]), Some("SL".into()));
        assert_eq!(g(&[("R", 0.0), ("L", 0.0)]), None);
    }

    /// Rules (`SetupCritVtSwapPolicy::iterate` and `swapVTCritCells`, OpenROAD #12230): only
    /// `-skip_vt_swap` skips CAPTURE_VT_SWAP; a capture register swaps to its capture VT in both
    /// phases, any other critical instance only under CRIT_VT_SWAP.
    #[test]
    fn capture_vt_swap_swaps_capture_registers_only() {
        assert!(!crit_vt_swap_skipped(true, true, false) && crit_vt_swap_skipped(true, false, true));
        assert!(crit_vt_swap_skipped(false, true, false) && crit_vt_swap_skipped(false, false, true));
        let c = |capture: Option<&str>| CritInst { inst: "i".into(), cell: "R".into(), best: "L".into(), out_pin: None, slack: -1.0, fanin_caps: Vec::new(), capture: capture.map(str::to_string) };
        assert_eq!(swap_cell(&c(Some("SL")), true), Some("SL"));
        assert_eq!(swap_cell(&c(Some("SL")), false), Some("SL"));
        assert_eq!(swap_cell(&c(None), false), Some("L"));
        assert_eq!(swap_cell(&c(None), true), None);
    }

    /// Rule (`CheckTableModel::checkDelay` as `captureSetupGain` reads it): the related pin axis
    /// takes the clock slew and the constrained pin axis the data slew, whatever their order.
    #[test]
    fn a_check_table_reads_the_clock_and_data_slews_by_axis() {
        use vyges_sta::table::{Axis, AxisVar, Table};
        let t = Table { axes: vec![Axis { var: AxisVar::ConstrainedPinTransition, values: vec![0.0, 1.0] }, Axis { var: AxisVar::RelatedPinTransition, values: vec![0.0, 1.0] }], values: vec![0.0, 10.0, 100.0, 110.0] };
        assert!((check_value(&t, 1.0, 0.0) - 10.0).abs() < 1e-6, "clock slew on the second axis");
        assert!((check_value(&t, 0.0, 1.0) - 100.0).abs() < 1e-6);
    }

    #[test]
    fn a_clock_driver_is_no_critical_vt_swap() {
        const D: &str = r#"cell_rise (t) { values ("0.01, 0.01", "0.01, 0.01"); } rise_transition (t) { values ("0.01, 0.01", "0.01, 0.01"); }
          cell_fall (t) { values ("0.01, 0.01", "0.01, 0.01"); } fall_transition (t) { values ("0.01, 0.01", "0.01, 0.01"); }"#;
        let lib = format!(
            r#"library (t) {{ time_unit : "1ns"; capacitive_load_unit (1, pf);
          lu_table_template (t) {{ variable_1 : input_net_transition; variable_2 : total_output_net_capacitance; index_1 ("0, 1"); index_2 ("0, 1"); }}
          cell (buf) {{ pin (A) {{ direction : input; capacitance : 0.001; }}
            pin (Z) {{ direction : output; function : "A"; timing () {{ related_pin : "A"; timing_sense : positive_unate; {D} }} }} }}
          cell (dff) {{ ff (IQ, IQN) {{ clocked_on : "CK"; next_state : "D"; }}
            pin (D) {{ direction : input; capacitance : 0.001; }} pin (CK) {{ direction : input; clock : true; capacitance : 0.001; }}
            pin (Q) {{ direction : output; function : "IQ"; timing () {{ related_pin : "CK"; timing_type : rising_edge; {D} }} }} }} }}"#
        );
        use vyges_sta::netlist::{inst, Conn, Net, Netlist, PortDir};
        let libs = vec![vyges_sta::liberty::Library::read(&vyges_sta::liberty_parse::parse(&lib).unwrap()).unwrap()];
        let i = |k: usize, p: &str| Conn::Inst(k, p.into());
        let netlist = Netlist {
            insts: vec![inst("cg", "buf"), inst("db", "buf"), inst("r1", "dff")],
            ports: vec![("clk".into(), PortDir::Input), ("a".into(), PortDir::Input)],
            nets: vec![
                Net { name: "clk".into(), pins: vec![Conn::Port(0), i(0, "A")] }.into(),
                Net { name: "gclk".into(), pins: vec![i(0, "Z"), i(2, "CK")] }.into(),
                Net { name: "a".into(), pins: vec![Conn::Port(1), i(1, "A")] }.into(),
                Net { name: "d".into(), pins: vec![i(1, "Z"), i(2, "D")] }.into(),
            ],
        };
        let g = vyges_sta::graph::Graph::build(&libs, &netlist).unwrap();
        let clocks = crate::timing::clock_pins(&g, &["clk".to_string()]);
        assert!(drives_clock(&g, &clocks, 0), "the clock buffer drives the register clock");
        assert!(!drives_clock(&g, &clocks, 1), "the data buffer");
        assert!(!drives_clock(&g, &clocks, 2), "a register output is data");
    }

    /// Rule (`traverseFaninCone` under -path_group): an instance counts only through an output pin;
    /// with no group, through any pin.
    #[test]
    fn under_a_group_an_instance_counts_through_its_output() {
        assert!(counts_instance(false, false) && counts_instance(false, true));
        assert!(counts_instance(true, true) && !counts_instance(true, false));
    }

    // Rule (SetupCritVtSwapPolicy::traverseFaninCone, 6d88a0eb5b8): the violating fanin is walked
    // worst slack first (a min-slack priority queue, not FIFO), so the per-endpoint cap keeps the
    // most critical gates; fanins at or above the margin are not followed.
    #[test]
    fn the_fanin_cone_is_walked_worst_slack_first() {
        // 0 <- {1: -0.1, 2: -0.5}; 1 <- {3: -0.9}; 2 <- {4: -0.2, 5: 0.0 (not violating)}
        let slack = [-1.0, -0.1, -0.5, -0.9, -0.2, 0.0];
        let fanin_of: [&[usize]; 6] = [&[1, 2], &[3], &[4, 5], &[], &[], &[]];
        let order = |cap: usize| {
            let mut seen = Vec::new();
            let mut visited = HashSet::from([0]);
            walk_fanin_cone(0, slack[0], 0.0, &mut visited, |v| fanin_of[v].iter().map(|&f| (f, slack[f])).collect(), |v| {
                seen.push(v);
                seen.len() < cap
            });
            seen
        };
        assert_eq!(order(usize::MAX), vec![0, 2, 4, 1, 3], "FIFO would give 0, 1, 2, 3, 4");
        assert_eq!(order(3), vec![0, 2, 4], "the cap keeps the worst branch");
    }
}
