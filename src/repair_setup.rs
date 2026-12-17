// SPDX-License-Identifier: Apache-2.0
//! `repair_timing -setup`'s legacy repair — the LEGACY phase, SizeUp moves only — from the progress
//! table's row 0 to the summary lines, after the preamble [`crate::repair_timing`] prints.
//!
//! One function per stage, named after the reference's and in its call order:
//! - [`repair_setup`] — `Optimizer::run`: the LEGACY phase, then the final report (LAST_GASP is
//!   skipped by the caller's `-skip_last_gasp`; CRIT_VT_SWAP finds no VT cells);
//! - [`Repair::iterate`] — `SetupLegacyPolicy::iterate`: `initializeMainRepair`, then
//!   `runMainRepairLoop`;
//! - [`Repair::initialize_main_repair`] — the violating endpoints, row 0, the violation range;
//! - [`Repair::run_main_repair_loop`] — per violating endpoint in slack order:
//!   `beginEndpointRepair`, `repairEndpoint`; then the forced progress row;
//! - [`Repair::repair_endpoint`] — the pass loop: the margin test, `repairPath`, re-timing, the
//!   journal kept on an improvement and restored after too many worse passes or a pass with no move;
//! - [`Repair::repair_path`] — `SetupLegacyBase::repairPath`: the path's drivers ranked by
//!   load-dependent delay, each tried in turn until the pass budget is spent;
//! - [`size_up`] — `SizeUpGenerator::generate`: the first weaker-first equivalent cell that drives
//!   no worse and estimates a faster stage, if no fanin net's max capacitance suffers;
//! - [`Repair::finalize_and_report`] — `OptimizationPolicy::finalizeAndReport`.
//!
//! The timer is rebuilt over the design after each edit and timed in full ([`Snapshot`]): the
//! reference times incrementally, which reaches the same values. The journal is a stack of the
//! cells swapped (`MoveCommitter`'s, over odb's eco journal): a restore swaps them back, last first.

use std::collections::{BTreeMap, BTreeSet, HashMap};

use vyges_sta::fuzzy;
use vyges_sta::graph::{EdgeKind, Graph, SdcEnv};
use vyges_sta::liberty::{Cell, Model, Role, MAX};
use vyges_sta::incr::{EventCtx, IncTimer};
use vyges_sta::search::Search;

use crate::design::{Design, TimerEdits};
use crate::preamble::Libs;
use crate::repair_timing::{network_name, collect_violating, delay_as_string, progress_header, progress_row, startpoint_tns, timing_points, total_negative_slack, worst_slack, Args, Move, Point, Row};
use crate::sizing::Sizing;
use crate::timing::Limits;
use crate::{clone, move_tracker, rebuffer, swap_pins, unbuffer};
use crate::Stop;

mod batch_selector;
mod crit_vt_swap;
mod parallel_eval;
mod global_sizing;
mod tracked_moves;

pub use global_sizing::GlobalSizingConfig;
mod recover_power;
pub use recover_power::{recover_power, PowerArgs, PowerOutcome};

/// `decreasing_slack_max_passes_`, `print_interval_`, `opto_small_interval_`,
/// `opto_large_interval_`, `inc_fix_rate_threshold_`.
const DECREASING_SLACK_MAX_PASSES: i64 = 50;
const PRINT_INTERVAL: i64 = 10;
const OPTO_SMALL_INTERVAL: i64 = 100;
const OPTO_LARGE_INTERVAL: i64 = 1000;
const INC_FIX_RATE_THRESHOLD: f32 = 0.0001;
/// `MinMax::min()->initValue()`.
const INF: f32 = 1e30;
/// The LEGACY phase is phase 0: its marker is the first of `"*+^&@!-="`.
/// `phaseMarkerForIndex`: the marker each phase's rows and debug lines carry, by its index in
/// the phase list.
const PHASE_MARKERS: [char; 8] = ['*', '+', '^', '&', '@', '!', '-', '='];

/// What the repair reads besides the design.
pub struct Ctx<'a> {
    pub libs: &'a Libs,
    pub sizing: &'a Sizing<'a>,
    pub env: &'a SdcEnv,
    pub master_pins: &'a HashMap<String, Vec<String>>,
    pub ssdc: &'a vyges_sta::sdc::Sdc,
    pub clock_sources: &'a [String],
    /// The SDC defines a generated clock (`ClockSourceInstances` walks its source path).
    pub generated_clocks: bool,
    /// Some clock is ideal (not every clock propagated).
    pub ideal_clock: bool,
    /// The sources of the clocks that stay ideal (`ClkNetwork::isIdealClock` per clock, est
    /// 8e440c9's rule as the search resolves it): every clock source when none is propagated.
    pub ideal_sources: &'a [String],
    /// `-setup_margin`, seconds.
    pub margin: f32,
    pub time_scale: f32,
    /// The move sequence (`buildMainMoveSequence`), in order.
    pub sequence: &'a [Move],
    /// What the buffer-removal estimate reads: the constraints' limits, the database units, the
    /// signal wire RC, the slew shape factor.
    pub limits: &'a Limits,
    pub dbu: i32,
    pub wire_rc: crate::buffered_net::WireRc,
    pub slew_shape_factor: f32,
    /// `set_debug_level` per (tool, group): a debug line is traced when its group's level reaches it.
    pub debug: &'a BTreeMap<(String, String), i64>,
    /// BufferMove's characterized buffer sizes and units (`Rebuffer::init`), when the sequence has it.
    pub rebuffer: Option<&'a rebuffer::Ctx<'a>>,
    /// `buffer_lowest_drive_` (SplitLoadMove's buffer).
    pub lowest_buffer: &'a str,
    /// `buffer_fast_sizes_` (`findFastBuffers`): SizeDownFanout's sizes for a buffer load.
    pub fast_buffers: &'a [String],
    /// `vtCategoryCount()`: the VT categories among the buffers (`sorted_vt_categories`).
    pub vt_category_count: usize,
    /// `vtCategoryCountWithDontUse()` (OpenROAD #12236): the identified VTs among all buffers,
    /// dont_use ones included — whether VT swap is in the move sequence.
    pub vt_count_with_dont_use: usize,
    /// The reference's pin addresses, when the gate supplies them ([`unbuffer::PinAddr`]).
    pub pin_addr: Option<&'a unbuffer::PinAddr>,
    /// `dbNetwork::hasHierarchy`: instance and net names print without their parent prefix.
    pub hierarchy: bool,
    /// The setup repair policies' tunables (`OptimizationPolicyConfig`): fixed, never read from the
    /// environment.
    pub policy: PolicyConfig,
    /// `Resizer::globalSizingConfig`: the block's `gs_*` properties over the defaults.
    pub gs: GlobalSizingConfig,
    /// `-path_group` resolved to a group (`restrictedToPathGroup`): the repair reads that group's
    /// path ends ([`crate::path_group`]) in place of the endpoints'.
    pub path_group: Option<&'a str>,
}

/// `OptimizationPolicyConfig`: every tunable of the setup repair policies and their moves, each at
/// its shipped value. Upstream c4fef946416 turned the `RSZ_*` environment knobs into these fields
/// (a run does not depend on its shell) and dropped the two that only the removed MT1 /
/// MEASURED_VT_SWAP policies read (the candidate cap and the committed-move cap).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PolicyConfig {
    /// Stages the delay estimator scores before and after the target stage (0: the target alone).
    pub delay_estimation_levels: i32,
    /// The estimator corrects the fanin driver stage's table slew with STA slews at three loads.
    pub sta_slew_bias: bool,
}

impl Default for PolicyConfig {
    fn default() -> Self {
        PolicyConfig { delay_estimation_levels: 1, sta_slew_bias: true }
    }
}

/// A driver's `checkCapacitance`: its load, limit and slack, and whether it has a limit at all.
#[derive(Debug, Clone, Copy)]
struct CapCheck {
    cap: f32,
    max_cap: f32,
    slack: f32,
    limited: bool,
}

/// One pin of an expanded path, with what the repair reads about it there.
#[derive(Debug, Clone)]
struct Stage {
    pin: String,
    is_driver: bool,
    top_port: bool,
    inst: Option<String>,
    cell: Option<String>,
    port: Option<String>,
    /// `arcDelay(prev_edge, prev_arc) − prev_arc->intrinsicDelay()`, for a pin reached by a gate arc.
    load_delay: Option<f32>,
    /// `arcDelay(prev_edge, prev_arc)` at the path's scene, any edge (`None`: the path's root).
    arc_delay: Option<f32>,
    /// `arcDelay(prev_edge, prev_arc)` at the path's scene, for a pin reached by a WIRE edge (the
    /// REROUTE phase ranks a driver by the wire into the next pin).
    in_wire_delay: Option<f32>,
    /// The from-port of the arc the path took into this pin.
    in_port: Option<String>,
    /// Wire edges out of the pin.
    fanout: usize,
    /// `GraphDelayCalc::loadCap` on a driver.
    load_cap: f32,
    /// Each input pin of the instance: its port, and its net's drivers' capacitance checks.
    fanin_caps: Vec<(String, Vec<CapCheck>)>,
    /// The path's transition at this pin.
    rf: usize,
    /// UnbufferMove's timer verdict on this driver (`None`: not asked, or `validTarget` fails).
    unbuffer: Option<unbuffer::Verdict>,
    /// On a driver: its instance's input pins' timed slews, rise and fall, by port
    /// (`annotateInputSlews`).
    in_slews: Vec<(String, [f32; 2])>,
    /// BufferMove's view of this driver (`None`: not asked).
    rebuffer: Option<RebufProbe>,
    /// CloneMove's fanouts by slack delta (`collectFanoutSlacks`; `None`: not asked).
    fanout_slacks: Option<Vec<clone::FanoutSlack>>,
    /// SplitLoadMove's (`collectRankedFanoutSlacks`: the driver's slack over both transitions,
    /// wire edges only).
    split_slacks: Option<Vec<clone::FanoutSlack>>,
}

/// What `rebufferPin` finds before it buffers.
#[derive(Debug, Clone)]
enum RebufProbe {
    /// The net has a top-level output port, or the driver no liberty port: nothing inserted.
    Skip,
    /// A warning, then nothing inserted (RSZ-2020 top port driver, RSZ-0075 no buffered net).
    Warn(String),
    /// The annotated net and the driver's timing.
    Ready(Box<rebuffer::Probe>),
}

/// A load of a driver's net as SizeDownFanout reads it.
#[derive(Debug, Clone)]
struct SdfLoad {
    pin: String,
    inst: Option<String>,
    cell: Option<String>,
    port: Option<String>,
    /// `Sta::slack(vertex, max)`.
    slack: f32,
    /// Over the instance's input pins (`std::min` from INF).
    worst_input_slack: f32,
    /// Over its output pins.
    worst_output_slack: f32,
    outputs: Vec<SdfOutput>,
}

/// One output of a load instance (`buildOutputProfile`).
#[derive(Debug, Clone)]
struct SdfOutput {
    pin: String,
    port: String,
    /// `GraphDelayCalc::loadCap`.
    cap: f32,
    /// `Sta::slew` over both transitions (max).
    slew: f32,
    /// `computeElmoreSlewFactor`: `slew / (drive resistance × load)`, 0 without either.
    slew_factor: f32,
}

/// `getWorstIntrinsicDelay(input_port)`: over the arc sets from the port, the largest arc
/// intrinsic delay; 0 with none.
fn worst_intrinsic_delay(cell: &Cell, port: &str) -> f32 {
    let mut max = -INF;
    for set in cell.arc_sets.iter().filter(|s| s.from == port) {
        for arc in &set.arcs {
            max = crate::rebuffer::std_max(max, arc_intrinsic(&arc.model));
        }
    }
    if max == -INF { 0.0 } else { max }
}

/// `PathExpanded`: the path from its root, and `startIndex`.
#[derive(Debug, Clone)]
struct PathView {
    stages: Vec<Stage>,
    start: usize,
    /// The scene of the path (`Path::scene`): its delays, loads and library cells.
    scene: usize,
    /// `visitLatchFaninSegments`: for a path through a latch D -> Q, the latch D path expanded on
    /// its own, then ITS latch D path, … (each latch D once).
    latch_segments: Vec<PathView>,
    /// The pins and tags the path was expanded on, root first (for [`restage`]).
    chain: Vec<ChainKey>,
}

/// The timer over the design as it is now: every endpoint's and startpoint's slack, and the worst
/// path of the endpoints asked for (and of the worst endpoint).
pub struct Snapshot {
    /// The endpoints, in the timer's order; under a group, the group's path ends in the group's
    /// order, each with the group's slack (`groupEndpointSlacks`).
    ends: Vec<Point>,
    starts: Vec<Point>,
    paths: HashMap<String, PathView>,
    /// Restricted to a path group (`restrictedToPathGroup`).
    group: bool,
    /// Under a group: every endpoint's own slack (`Sta::slack(vertex, max)`), which some reads
    /// keep (`getCurrentEndpointSlack`).
    sta_slacks: HashMap<String, f32>,
}

impl Snapshot {
    /// `RepairTargetCollector::endpointSlack`: `Sta::slack(vertex, max)` of an endpoint; under a
    /// group its group slack, INF when it has no path in the group.
    fn slack(&self, pin: &str) -> f32 {
        self.ends.iter().find(|p| p.pin == pin).map_or(INF, |p| p.slack)
    }

    /// `Sta::slack(vertex, max)` of an endpoint, under a group too (`getCurrentEndpointSlack`).
    fn sta_slack(&self, pin: &str) -> f32 {
        if self.group {
            return self.sta_slacks.get(pin).copied().unwrap_or(INF);
        }
        self.slack(pin)
    }

    /// `Sta::worstSlack(max)`: design wide, under a group too (the least of the endpoints' own
    /// slacks).
    fn design_worst(&self) -> f32 {
        if self.group {
            return self.sta_slacks.values().copied().fold(INF, f32::min);
        }
        self.worst().0
    }

    /// `RepairTargetCollector::worstSlack`: `Sta::worstSlack(max, wns, worst_vertex)`; under a
    /// group `groupWorst`, the group's first end (INF and none when it has none).
    fn worst(&self) -> (f32, Option<String>) {
        if self.group {
            return self.ends.first().map_or((INF, None), |p| (p.slack, Some(p.pin.clone())));
        }
        let (wns, at) = worst_slack(&self.ends);
        (wns, at.map(|p| p.pin.clone()))
    }

    /// `RepairTargetCollector::totalNegativeSlack`: `Sta::totalNegativeSlack(max)`; under a group
    /// the slacks of `groupEndpointSlacks(max, 0.0)` — every end fuzzily at or under zero — summed
    /// in float in the group's order.
    fn tns(&self) -> f32 {
        if self.group {
            let mut tns = 0.0f32;
            for p in self.ends.iter().filter(|p| fuzzy::less_equal(p.slack, 0.0)) {
                tns += p.slack;
            }
            return tns;
        }
        total_negative_slack(&self.ends)
    }

    /// A progress row's WNS, TNS and Worst (`getWns`, `getTns(false)`, `getWorstPin(false)`),
    /// over the endpoints fuzzily under `margin`: the timer's worst and total; under a group
    /// [`crate::path_group::group_row`].
    fn row(&self, margin: f32) -> (f32, f32, Option<String>) {
        if self.group {
            let violating: Vec<Point> = self.ends.iter().filter(|p| fuzzy::less(p.slack, margin)).cloned().collect();
            return crate::path_group::group_row(&violating, &self.ends);
        }
        let (wns, worst) = self.worst();
        (wns, self.tns(), worst)
    }
}

fn timer_stop(e: String) -> Stop {
    Stop::refused("RSZ-TIMER", e)
}

/// The arc set of a gate edge.
/// The arc set of a gate edge as the graph holds it — `Path::prevArc`'s: after an equivalent-arcs
/// replacement an output-to-output edge keeps the OLD cell's arcs (`Graph::arc_set`). Witness:
/// a VT-swapped HAxp5's CON -> SN arc ranks by the old cell's intrinsic delay
/// (`repair_setup_vt_swap2`, rankPathDrivers).
fn edge_arc_set<'g>(g: &'g Graph<'_>, e: usize) -> Option<&'g vyges_sta::liberty::ArcSet> {
    let EdgeKind::Gate { set } = g.edges[e].kind else { return None };
    let vx = &g.vertices[g.edges[e].to];
    vx.lib?;
    vx.cell.as_deref()?;
    Some(g.arc_set(e, set))
}

/// `TimingArc::intrinsicDelay`: the gate delay at slew 0 and load 0.
fn arc_intrinsic(model: &Model) -> f32 {
    match model {
        Model::Gate(m) => m.gate_delay(0.0, 0.0).0,
        _ => 0.0,
    }
}

/// `printMissedOpportunitiesReport`'s effort delays at a driver vertex (cmd scene, max): over its
/// in-edges (newest first) from a non-output pin, each transition's arc INTO it — `arcTo(rf)`, the
/// LAST arc of the set to that transition — the one whose from-pin slack at the arc's from
/// transition is least, a tie to the larger load delay; `(arc delay − intrinsic, intrinsic)`.
fn effort_delays(g: &Graph<'_>, s: &Search<'_, '_>, drvr: usize) -> Option<(f32, f32)> {
    let mut selected: Option<(f32, f32)> = None;
    let mut worst_slack = INF;
    for &e in g.in_edges[drvr].iter().rev() {
        let from = g.edges[e].from;
        let fx = &g.vertices[from];
        let from_output = match (fx.cell.as_deref(), fx.port()) {
            (Some(c), Some(p)) => g.libs[fx.lib.unwrap_or(0)].cells.get(c).and_then(|c| c.port(p)).is_some_and(|p| matches!(p.direction, vyges_sta::liberty::Direction::Output)),
            _ => false,
        };
        if from_output {
            continue;
        }
        let Some(set) = edge_arc_set(g, e) else { continue };
        for rf in [vyges_sta::liberty::RISE, vyges_sta::liberty::FALL] {
            // ⚠️ `arcTo` keeps the LAST arc added to that transition (read: `to_arc_[rf] = arc` on
            // every add); no run tells it from the first yet (its mutant `crit_arcto` survives).
            let Some((k, arc)) = set.arcs.iter().enumerate().rev().find(|(_, a)| a.to_rf == rf) else { continue };
            let from_slack = s.slack_of(from, MAX, Some(arc.from_rf));
            let intrinsic = arc_intrinsic(&arc.model);
            let load = g.delay[e][k][MAX] - intrinsic;
            if from_slack < worst_slack || (from_slack == worst_slack && selected.is_none_or(|(l, _)| load > l)) {
                worst_slack = from_slack;
                selected = Some((load, intrinsic));
            }
        }
    }
    selected
}

/// The timer's state across the repair: the reference's incremental timer, the database's edits
/// replayed into it at each update — a value it does not recompute stays as it was.
struct Timer<'n> {
    /// One per scene: every scene is timed on its own libraries and parasitics.
    inc: Vec<IncTimer>,
    /// Each update leaves its graphs and searches to the next one ([`HeldTiming`]); on only while
    /// the design holds its netlist's order ([`Timer::hold`]).
    holding: bool,
    held: Option<HeldTiming<'n>>,
    /// The decision trace's length when the update ran (for `VYGES_RSZ_INC_TRACE`).
    trace_at: usize,
    /// How many times the graphs were made, not edited in place: a vertex id read off a graph
    /// stands while this does.
    builds: std::sync::Arc<std::sync::atomic::AtomicU64>,
}

/// The scenes' graphs, clock pins and searches as the last update left them, edited in place by the
/// next: the reference has one graph and one search, which every edit's callback changes. Making
/// them again cost the whole design per update.
struct HeldTiming<'n> {
    graphs: Vec<Graph<'n>>,
    clocks: Vec<BTreeSet<usize>>,
    searches: Vec<vyges_sta::search::HeldSearch>,
}

/// One update's graphs, brought on to the design as it is now, and what stands of the last one.
struct Brought<'n> {
    graphs: Vec<Graph<'n>>,
    clocks: Vec<BTreeSet<usize>>,
    /// Each scene's last search and what the edits since changed under it (none: made again).
    searches: Vec<Option<(vyges_sta::search::HeldSearch, vyges_sta::graph::Edited)>>,
}

impl<'n> Timer<'n> {
    fn new(design: &mut dyn SetupDesign, scenes: usize, levels: Option<&BTreeMap<String, i32>>) -> Result<Timer<'n>, Stop> {
        design.start_timer_edits().map_err(timer_stop)?;
        let mut inc = IncTimer::default();
        inc.trace_edits = true;
        inc.track_netlist(design.netlist());
        // a carried session: its levels stand until an edit relevelizes them
        if let Some(l) = levels {
            inc.levels = l.iter().map(|(k, v)| (inc.intern(k), *v)).collect();
        }
        Ok(Timer { inc: vec![inc; scenes], holding: false, held: None, trace_at: 0, builds: Default::default() })
    }

    /// From here each update keeps its graphs and searches for the next, and the design its
    /// netlist's order. `VYGES_RSZ_GRAPH_REBUILD` makes them again every time.
    fn hold(&mut self, design: &mut dyn SetupDesign) -> Result<(), Stop> {
        design.hold_netlist_order(true).map_err(|e| Stop::refused("RSZ-ORDER", e))?;
        self.holding = std::env::var_os("VYGES_RSZ_GRAPH_REBUILD").is_none();
        Ok(())
    }

    /// The timer's last update was read: the held graphs and searches are dropped with every value
    /// in them (nothing reads the timer after but its levels, which it keeps itself), and the
    /// netlist goes back in the database's order.
    fn finish(&mut self, design: &mut dyn SetupDesign) -> Result<(), Stop> {
        self.holding = false;
        self.held = None;
        design.hold_netlist_order(false).map_err(|e| Stop::refused("RSZ-ORDER", e))
    }

    /// The held graphs and searches let go for ones made again: their values back by name.
    fn let_go(&mut self, graphs: Vec<Graph<'n>>, searches: Vec<vyges_sta::search::HeldSearch>) -> Result<(), Stop> {
        for ((inc, mut g), s) in self.inc.iter_mut().zip(graphs).zip(searches) {
            let edited = g.take_edited();
            inc.release_paths(&s, &g, &edited);
            inc.release(&mut g).map_err(timer_stop)?;
        }
        Ok(())
    }
}

/// The timer over the design and timed: `updateParasitics` has run, so the parasitics are the
/// estimator's current ones; `edits`, what the timer has not seen. `want`: the endpoints whose
/// worst path the repair will read.
fn snapshot<'n>(ctx: &Ctx<'n>, design: &dyn Design, want: &[String], timer: &mut Timer<'n>, edits: TimerEdits) -> Result<Snapshot, Stop> {
    timed_all(ctx, design, timer, edits, |gs, ss, cs| {
        // Each point's slack: the least over the scenes (`Sta::slack` over every path).
        let mut per_scene = Vec::with_capacity(gs.len());
        for k in 0..gs.len() {
            per_scene.push(timing_points(&gs[k], &ss[k], ctx.libs, &cs[k]).map_err(timer_stop)?);
        }
        let (ends, starts) = if gs.len() == 1 {
            per_scene.pop().expect("one scene")
        } else {
            (
                crate::repair_timing::least_over_scenes(per_scene.iter().map(|(e, _)| e.as_slice()).collect()).map_err(timer_stop)?,
                crate::repair_timing::least_over_scenes(per_scene.iter().map(|(_, s)| s.as_slice()).collect()).map_err(timer_stop)?,
            )
        };
        // Under a group (one scene): its path ends, each endpoint's path the group's worst there
        // (`findWorstSlackPath` -> `worstGroupEnd`), and the startpoints on its start side
        // (`startpointInGroup`).
        let sta_slacks: HashMap<String, f32> = if ctx.path_group.is_some() { ends.iter().map(|p| (p.pin.clone(), p.slack)).collect() } else { HashMap::new() };
        let (ends, starts, group_paths) = match ctx.path_group {
            None => (ends, starts, HashMap::new()),
            Some(_) if gs.len() > 1 => return Err(Stop::refused("RSZ-ABSENT", "repair_timing -path_group over several corners: not modelled".into())),
            Some(name) => {
                let group_ends = ss[0].group_path_ends(crate::path_group::sta_group_name(name), MAX, usize::MAX, -INF, INF);
                let points: Vec<Point> = group_ends.iter().map(|e| Point { pin: gs[0].vname(e.vertex), slack: e.slack, wns_slack: e.slack }).collect();
                let paths: HashMap<String, (usize, usize)> = group_ends.iter().map(|e| (gs[0].vname(e.vertex), (e.vertex, e.path))).collect();
                // `startpointInGroup`: every startpoint when the group starts anywhere (`kAny`).
                let side = crate::path_group::group_starts_at_input(name);
                let starts: Vec<Point> = starts.into_iter().filter(|p| side.is_none_or(|from_inputs| crate::timing::first_vertex_named(&gs[0], &p.pin).is_some_and(|v| (gs[0].is_port(v) && gs[0].vertices[v].is_driver) == from_inputs))).collect();
                (points, starts, paths)
            }
        };
        let group = ctx.path_group.is_some();
        let mut names: Vec<String> = want.to_vec();
        if group {
            if let Some(w) = ends.first() {
                names.push(w.pin.clone());
            }
        } else if let (_, Some(w)) = worst_slack(&ends) {
            names.push(w.pin.clone());
        }
        let mut paths = HashMap::new();
        for n in names {
            if paths.contains_key(&n) {
                continue;
            }
            if let Some(&(v, k)) = group_paths.get(&n) {
                let ideal: BTreeSet<usize> = gs[0].ideal_clock.iter().copied().collect();
                if let Some(view) = expand_at(ctx, gs, ss, cs, design, 0, v, Some(k), &ideal)? {
                    paths.insert(n, view);
                }
                continue;
            }
            // `vertexWorstSlackPath(end, max)` over every scene's paths: the fuzzily least slack,
            // the earlier scene on a tie; the path is expanded in its own scene.
            let mut best: Option<(usize, usize, f32)> = None;
            for k in 0..gs.len() {
                let Some(v) = crate::timing::first_vertex_named(&gs[k], &n) else { continue };
                let worst = ss[k].paths[v].iter().filter(|p| p.tag.mm == MAX).map(|p| p.required - p.arrival).fold(None, |m: Option<f32>, s| match m {
                    Some(m) if !fuzzy::less(s, m) => Some(m),
                    _ => Some(s),
                });
                if let Some(s) = worst {
                    if best.is_none_or(|(_, _, b)| fuzzy::less(s, b)) {
                        best = Some((k, v, s));
                    }
                }
            }
            let Some((k, v, _)) = best else { continue };
            let ideal: BTreeSet<usize> = gs[k].ideal_clock.iter().copied().collect();
            if let Some(view) = expand(ctx, gs, ss, cs, design, k, v, &ideal)? {
                paths.insert(n, view);
            }
        }
        Ok(Snapshot { ends, starts, paths, group, sta_slacks })
    })
}

/// The endpoints' setup points over every scene: each the least over the scenes (`Sta::slack`).
fn setup_ends(ctx: &Ctx<'_>, gs: &[Graph<'_>], ss: &[Search<'_, '_>], cs: &[BTreeSet<usize>]) -> Result<Vec<Point>, Stop> {
    let mut per_scene = Vec::with_capacity(gs.len());
    for k in 0..gs.len() {
        per_scene.push(timing_points(&gs[k], &ss[k], ctx.libs, &cs[k]).map_err(timer_stop)?.0);
    }
    if per_scene.len() == 1 {
        return Ok(per_scene.pop().expect("one scene"));
    }
    crate::repair_timing::least_over_scenes(per_scene.iter().map(|e| e.as_slice()).collect()).map_err(timer_stop)
}

/// Vertex `v` of `from` in another scene's graph of the same design. The reference has ONE graph,
/// its vertex holding every scene's paths: here each scene's graph is made from the same netlist,
/// so the vertex has the same id. A graph that differs (its ids have moved) is asked by name, as
/// the side (`is_driver`) of the pin. Never a walk over the vertices: this is read per driver.
fn same_vertex(from: &Graph<'_>, g: &Graph<'_>, v: usize) -> Option<usize> {
    let side = from.vertices[v].is_driver;
    from.with_vname(v, |name| {
        if g.vertices.get(v).is_some_and(|x| x.is_driver == side) && !g.is_free_vertex(v) && g.vname_is(v, name) {
            return Some(v);
        }
        crate::timing::vertex_named(g, name, side)
    })
}

/// Each scene's endpoint vertices, all in scene 0's vertex order.
fn endpoints_by_scene(gs: &[Graph<'_>], ss: &[Search<'_, '_>]) -> Result<Vec<Vec<usize>>, Stop> {
    let first: Vec<usize> = (0..gs[0].vertices.len()).filter(|&v| ss[0].is_endpoint(v)).collect();
    let mut out = vec![first];
    for (g, s) in gs.iter().zip(ss).skip(1) {
        let at: Option<Vec<usize>> = out[0].iter().map(|&v| same_vertex(&gs[0], g, v).filter(|&u| s.is_endpoint(u))).collect();
        match at {
            Some(at) if (0..g.vertices.len()).filter(|&v| s.is_endpoint(v)).count() == at.len() => out.push(at),
            _ => return Err(timer_stop("the scenes' timing points differ: not modelled".into())),
        }
    }
    Ok(out)
}

/// `Sta::slack(vertex[, rf], min_max)` over every scene: the fuzzily least over each scene's
/// paths, a later scene's after an earlier's. `v` is scene 0's vertex.
fn slack_over_scenes(gs: &[Graph<'_>], ss: &[Search<'_, '_>], v: usize, mm: usize, rf: Option<usize>) -> f32 {
    let mut slack = INF;
    for (k, (g, s)) in gs.iter().zip(ss).enumerate() {
        let u = if k == 0 { Some(v) } else { same_vertex(&gs[0], g, v) };
        let Some(u) = u else { continue };
        let x = s.slack_of(u, mm, rf);
        if fuzzy::less(x, slack) {
            slack = x;
        }
    }
    slack
}

/// The incremental timers brought up to date with the design (`edits` replayed, then delays,
/// arrivals and requireds in full — the reference's `findRequireds`), every scene on its own
/// libraries and parasitics; `read` run over the scenes' graphs, searches and clock pins.
fn timed_all<'n, R>(ctx: &Ctx<'n>, design: &dyn Design, timer: &mut Timer<'n>, edits: TimerEdits, read: impl FnOnce(&[Graph<'_>], &[Search<'_, '_>], &[BTreeSet<usize>]) -> Result<R, Stop>) -> Result<R, Stop> {
    timed_levels(ctx, design, timer, edits, &Levels::ALL, read)
}

/// A diagnostic (`VYGP_PIN=<load pin>` with `VYGES_RSZ_PE_TRACE`): the wire delays into the pin
/// as the graph holds them now, and whether the driver's net has a parasitic; `VYGW|<where>|...`,
/// as the reference's v8 printer.
pub(crate) fn vygw_probe(g: &Graph<'_>, design: &dyn Design, at: &str) {
    let (Some(pin), Some(path)) = (std::env::var_os("VYGP_PIN"), std::env::var_os("VYGES_RSZ_PE_TRACE")) else { return };
    let pin = pin.to_string_lossy();
    let mut s = String::new();
    for v in (0..g.vertices.len()).filter(|&v| !g.is_free_vertex(v) && g.vname_is(v, &pin)) {
        for &e in &g.in_edges[v] {
            if !matches!(g.edges[e].kind, vyges_sta::graph::EdgeKind::Wire) {
                continue;
            }
            let net = g.vertex_net[v].map(|n| g.netlist.nets[n].name.clone()).unwrap_or_default();
            let pi = u8::from(design.parasitics(0).contains_key(&net));
            let d = &g.delay[e];
            s.push_str(&format!("VYGW|{at}|{pin}|from={}|pi={pi}|rise={:.9e}|fall={:.9e}\n", g.vname(g.edges[e].from), d[0][MAX], d[1][MAX]));
        }
    }
    use std::io::Write;
    if let Ok(mut f) = std::fs::OpenOptions::new().append(true).create(true).open(path) {
        let _ = f.write_all(s.as_bytes());
    }
}

/// Nothing edited since the last take: no slot moved, so held graphs stand as they are.
fn no_edits() -> TimerEdits {
    TimerEdits { slots: Some(Default::default()), ..TimerEdits::default() }
}

/// How far one timer pass goes (`findDelays(level)`, `findArrivals(level)`, `findRequireds(level)`):
/// every level, none, the deepest level of some pins, or down to one pin's level.
#[derive(Debug, Clone)]
enum Upto {
    All,
    Skip,
    MaxOfPins(Vec<String>),
    DownToPin(String),
}

/// The three passes of one timer update and how far each goes.
#[derive(Debug, Clone)]
struct Levels {
    delays: Upto,
    arrivals: Upto,
    requireds: Upto,
}

impl Levels {
    const ALL: Levels = Levels { delays: Upto::All, arrivals: Upto::All, requireds: Upto::All };
    /// No pass: the graphs brought onto the edits and read as the last pass left them.
    const NONE: Levels = Levels { delays: Upto::Skip, arrivals: Upto::Skip, requireds: Upto::Skip };
}

/// A pass's level limit on the timer's levels: `None` for every level, `Some(None)` for no pass.
fn upto_level(u: &Upto, levels: &HashMap<vyges_sta::incr::Name, i32>) -> Option<Option<i32>> {
    let level = |p: &String| levels.get(p.as_str()).copied().unwrap_or(0);
    match u {
        Upto::All => Some(None),
        Upto::Skip => None,
        Upto::MaxOfPins(pins) => Some(Some(pins.iter().map(level).max().unwrap_or(0))),
        Upto::DownToPin(p) => Some(Some(level(p))),
    }
}

/// [`timed_all`] with each pass limited as `lv` says — what the reference times between
/// rebufferings: the delays and arrivals up to the deepest load of the tree it rewrote, the
/// requireds down to the next driver; a value past a limit stays as the last pass left it.
fn timed_levels<'n, R>(ctx: &Ctx<'n>, design: &dyn Design, timer: &mut Timer<'n>, edits: TimerEdits, lv: &Levels, read: impl FnOnce(&[Graph<'_>], &[Search<'_, '_>], &[BTreeSet<usize>]) -> Result<R, Stop>) -> Result<R, Stop> {
    let Brought { mut graphs, clocks: all_clocks, searches: last } = brought_on(ctx, design, timer, &edits)?;
    // `findDelays()`: one queue over every scene (the reference's one graph).
    let pars: Vec<&HashMap<String, vyges_sta::graph::NetParasitics>> = (0..graphs.len()).map(|k| design.parasitics(k)).collect();
    // `ensureLevelized`: the levels the limits are read on
    for (inc, gk) in timer.inc.iter_mut().zip(&graphs) {
        inc.relevelize(gk).map_err(timer_stop)?;
    }
    if let Some(to) = upto_level(&lv.delays, &timer.inc[0].levels) {
        vyges_sta::incr::find_delays_scenes(&mut timer.inc, &mut graphs, &pars, to).map_err(timer_stop)?;
    }
    for (inc, gk) in timer.inc.iter_mut().zip(&graphs) {
        inc.export(gk);
    }
    let g = &graphs[0];
    vygw_probe(g, design, "timed");
    // A diagnostic: one pin's slews at every snapshot (`VYGES_RSZ_SNAP_PIN=pin:path`).
    if let Some((pin, path)) = std::env::var("VYGES_RSZ_SNAP_PIN").ok().as_deref().and_then(|s| s.split_once(':')).map(|(a, b)| (a.to_string(), b.to_string())) {
        if let Some(v) = (0..g.vertices.len()).position(|x| !g.is_free_vertex(x) && g.vname(x) == pin) {
            use std::io::Write;
            let net = g.vertex_net[v].map(|n| g.netlist.nets[n].name.clone()).unwrap_or_default();
            let has_par = design.parasitics(0).contains_key(&net);
            if let Ok(mut f) = std::fs::OpenOptions::new().create(true).append(true).open(path) {
                let _ = writeln!(f, "SNAP {pin} slew={:e},{:e} min={:e},{:e} net={net} parasitic={has_par} ideal={}", g.slew[v][0][MAX], g.slew[v][1][MAX], g.slew[v][0][vyges_sta::liberty::MIN], g.slew[v][1][vyges_sta::liberty::MIN], g.ideal_clock.contains(&v));
            }
        }
    }
    if timer.holding && !timer.inc.iter().zip(&graphs).all(|(inc, gk)| inc.holds(gk)) {
        // a name shared by two vertices has one value by name and two on a held graph; asked of
        // every scene before any is held, so that none is left holding values alone
        if graphs.iter().all(|gk| gk.index().len() == gk.live_vertices() && gk.stale_out_arcs.is_empty()) {
            for (inc, gk) in timer.inc.iter_mut().zip(graphs.iter_mut()) {
                inc.hold_timed(gk).map_err(timer_stop)?;
                gk.hold_failed = true;
                gk.record_edited();
            }
        } else {
            edit_stat(|| "not held: a shared pin name or stale arcs".into());
            timer.holding = false;
        }
    }
    let g = &graphs[0];
    let mut searches: Vec<Search<'_, '_>> = Vec::with_capacity(graphs.len());
    let checking = timer.held_check();
    for ((inc, gk), last) in timer.inc.iter_mut().zip(&graphs).zip(last) {
        let resumed = last.and_then(|(s, edited)| match s.resume(gk, ctx.ssdc, &edited) {
            Ok(mut s) => {
                inc.import_paths_of(&mut s, edited.vertices.iter().copied());
                Some(s)
            }
            Err((s, why)) => {
                edit_stat(|| format!("search|made again|{why}"));
                inc.release_paths(&s, gk, &edited);
                None
            }
        });
        let mut search = match resumed {
            Some(s) => s,
            None => {
                let mut s = Search::in_graph_order(gk, ctx.ssdc);
                inc.import_paths(&mut s);
                s
            }
        };
        // the one copy of the paths is the search's, as the reference's is its vertices'
        if timer.holding && !inc.hold_paths(&mut search, checking) {
            edit_stat(|| "paths kept by name: a stored link is gone".into());
        }
        searches.push(search);
    }
    if checking {
        check_searches(ctx, design, timer, &searches, "before the passes")?;
    }
    // One queue over every scene for arrivals, then for requireds (a vertex's tag group holds
    // every scene's paths).
    if let Some(to) = upto_level(&lv.arrivals, &timer.inc[0].levels) {
        vyges_sta::incr::find_arrivals_scenes(&mut timer.inc, &mut searches, to).map_err(timer_stop)?;
    }
    if let Some(to) = upto_level(&lv.requireds, &timer.inc[0].levels) {
        vyges_sta::incr::find_requireds_scenes(&mut timer.inc, &mut searches, to).map_err(timer_stop)?;
    }
    if checking {
        check_searches(ctx, design, timer, &searches, "after the passes")?;
    }
    inc_trace(&timer.inc[0], timer.trace_at);
    let search = &searches[0];
    // A diagnostic: every instance pin's max slack per transition after this update, in fs
    // (`VYGES_RSZ_SLACKS=path`, rewritten each update — the last is the state the repair left).
    // With `VYGES_RSZ_SLACKS_FULL`, ports too, and each transition's latest data arrival and slew
    // (fs) after its slack.
    if let Some(path) = std::env::var_os("VYGES_RSZ_SLACKS") {
        let full = std::env::var_os("VYGES_RSZ_SLACKS_FULL").is_some();
        let mut s = String::new();
        for (v, vx) in g.vertices.iter().enumerate() {
            if g.is_free_vertex(v) || (vx.lib.is_none() && !full) {
                continue;
            }
            let slack = |rf: usize| {
                let mut m = INF;
                for p in search.paths[v].iter().filter(|p| p.tag.mm == MAX && p.tag.rf == rf) {
                    let x = p.required - p.arrival;
                    if fuzzy::less(x, m) {
                        m = x;
                    }
                }
                if m == INF { "INF".to_string() } else { format!("{:.9}", f64::from(m) * 1e15) }
            };
            s.push_str(&format!("{} {} {}", g.vname(v), slack(0), slack(1)));
            if full {
                for (rf, slew) in g.slew[v].iter().enumerate() {
                    let arr = search.paths[v].iter().filter(|p| p.tag.mm == MAX && p.tag.rf == rf && !p.tag.is_clock)
                        .map(|p| p.arrival).fold(-INF, f32::max);
                    s.push_str(&format!(" {:.6} {:.6}", f64::from(arr) * 1e15, f64::from(slew[MAX]) * 1e15));
                }
            }
            s.push('\n');
        }
        let _ = std::fs::write(path, s);
    }
    let out = read(&graphs, &searches, &all_clocks)?;
    if timer.holding {
        let searches = searches.into_iter().map(Search::hold).collect();
        timer.held = Some(HeldTiming { graphs, clocks: all_clocks, searches });
    }
    Ok(out)
}

/// `VYGES_RSZ_EDIT_STATS`: how each update's graphs and searches were brought on.
fn edit_stat(line: impl FnOnce() -> String) {
    if std::env::var_os("VYGES_RSZ_EDIT_STATS").is_some() {
        eprintln!("VYGEDIT|setup|{}", line());
    }
}

/// The scenes' graphs on the design as it is now, with `edits` taken by the timers and the timers'
/// slews and delays in the graphs: the held graphs edited in place, else made again.
fn brought_on<'n>(ctx: &Ctx<'n>, design: &dyn Design, timer: &mut Timer<'n>, edits: &TimerEdits) -> Result<Brought<'n>, Stop> {
    let started = std::time::Instant::now();
    let mut how = "built";
    let held = match timer.held.take() {
        None => None,
        Some(h) => match edit_held(ctx, design, h, edits) {
            Ok(b) => {
                how = "in_place";
                Some(b)
            }
            // the values the graphs held, back by name before they go
            Err((graphs, searches, why)) => {
                edit_stat(|| format!("fallback|{why}"));
                how = "fallback";
                timer.let_go(graphs, searches)?;
                None
            }
        },
    };
    let mut b = match held {
        Some(b) => b,
        None => {
            timer.builds.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            built(ctx, design, timer.inc.len())?
        }
    };
    for (gk, inc) in b.graphs.iter_mut().zip(timer.inc.iter_mut()) {
        inc_prepare(ctx, design, gk, inc, edits)?;
    }
    edit_stat(|| format!("call|{how}|{}|{:.3}ms", edits.events.len(), started.elapsed().as_secs_f64() * 1e3));
    if how == "in_place" && timer.held_check() {
        check_graphs(ctx, design, timer, &mut b.graphs)?;
    }
    Ok(b)
}

/// Every scene's graph and clock pins made from the design's netlist.
fn built<'n>(ctx: &Ctx<'n>, design: &dyn Design, scenes: usize) -> Result<Brought<'n>, Stop> {
    let netlist = design.netlist_shared();
    let mut b = Brought { graphs: Vec::with_capacity(scenes), clocks: Vec::with_capacity(scenes), searches: Vec::with_capacity(scenes) };
    for k in 0..scenes {
        let mut gk = crate::repair_design::timer_graph_shared(ctx.libs, k, netlist.clone(), ctx.env, ctx.master_pins)?;
        b.clocks.push(clock_sets(ctx, &mut gk));
        if let Some(stale) = design.stale_out_arcs() {
            gk.set_stale_out_arcs(stale);
        }
        b.graphs.push(gk);
        b.searches.push(None);
    }
    Ok(b)
}

/// The graph's clock pins, and its ideal ones set on it.
fn clock_sets(ctx: &Ctx<'_>, g: &mut Graph<'_>) -> BTreeSet<usize> {
    if ctx.ideal_clock {
        crate::timing::set_ideal_clock(g, ctx.ideal_sources);
    }
    crate::timing::clock_pins(g, ctx.clock_sources)
}

/// The held graphs with `edits` made on them in place. Each scene's clock pins stand unless an edit
/// touched one of them (an edge into or out of the clock network names a pin already in it). `Err`:
/// the graphs and searches handed back to have their values read by name, and why they cannot be
/// edited.
#[allow(clippy::type_complexity)]
fn edit_held<'n>(ctx: &Ctx<'n>, design: &dyn Design, held: HeldTiming<'n>, edits: &TimerEdits) -> Result<Brought<'n>, (Vec<Graph<'n>>, Vec<vyges_sta::search::HeldSearch>, String)> {
    let HeldTiming { mut graphs, mut clocks, searches } = held;
    let Some(slots) = &edits.slots else { return Err((graphs, searches, "the netlist's slots were not kept".into())) };
    if design.stale_out_arcs().is_some_and(|s| !s.is_empty()) {
        return Err((graphs, searches, "an equivalent cell's stale arcs".into()));
    }
    for k in 0..graphs.len() {
        if let Err(why) = graphs[k].apply_edits_held(&edits.events, design.netlist(), slots, Some(ctx.master_pins)) {
            return Err((graphs, searches, why.to_string()));
        }
    }
    let mut last = Vec::with_capacity(graphs.len());
    for ((g, ck), s) in graphs.iter_mut().zip(clocks.iter_mut()).zip(searches) {
        let edited = g.take_edited();
        if edited.vertices.iter().any(|v| ck.contains(v) || g.ideal_clock.contains(v)) {
            *ck = clock_sets(ctx, g);
            edit_stat(|| "clock pins walked again".into());
        }
        last.push(Some((s, edited)));
    }
    Ok(Brought { graphs, clocks, searches: last })
}

impl Timer<'_> {
    /// `VYGES_STA_CHECK_EDIT`: each held graph and search is compared with ones made again.
    fn held_check(&self) -> bool {
        self.holding && std::env::var_os("VYGES_STA_CHECK_EDIT").is_some()
    }

    /// A copy of scene `k`'s timer with its values by name, read from the graph that holds them.
    fn by_name(&self, k: usize, g: &Graph<'_>) -> IncTimer {
        self.inc[k].copied_out(g)
    }
}

/// Each graph edited in place against one made again from the netlist.
fn check_graphs(ctx: &Ctx<'_>, design: &dyn Design, timer: &Timer<'_>, graphs: &mut [Graph<'_>]) -> Result<(), Stop> {
    let mut fresh = built(ctx, design, graphs.len())?;
    for (k, (g, f)) in graphs.iter().zip(fresh.graphs.iter_mut()).enumerate() {
        let inc = timer.by_name(k, g);
        inc.import(f);
        if let Some(why) = crate::repair_design::edited_differs(g, f, &inc, &timer.inc[0].delay_queue) {
            return Err(Stop::refused("RSZ-EDIT", format!("scene {k}: the graph edited in place differs: {why}")));
        }
    }
    Ok(())
}

/// Each search against one made again over a new graph and given the stored paths.
fn check_searches(ctx: &Ctx<'_>, design: &dyn Design, timer: &Timer<'_>, searches: &[Search<'_, '_>], when: &str) -> Result<(), Stop> {
    let mut fresh = built(ctx, design, searches.len())?;
    for (k, (s, f)) in searches.iter().zip(fresh.graphs.iter_mut()).enumerate() {
        let inc = timer.by_name(k, s.graph);
        inc.import(f);
        let mut again = Search::in_graph_order(f, ctx.ssdc);
        inc.import_paths(&mut again);
        if let Some(why) = s.differs_from_fresh(&again) {
            return Err(Stop::refused("RSZ-EDIT", format!("scene {k}, {when}: the held search differs: {why}")));
        }
    }
    Ok(())
}

/// The edits replayed into one scene's incremental timer (`dbStaCbk`), the estimator's
/// `delaysInvalidFromFanin` on each net it estimated — but a skip net, driven by an ideal clock
/// pin (`isSkipNet`) — and the stored state imported into the scene's graph; `findDelays()`
/// follows over every scene at once.
fn inc_prepare(ctx: &Ctx<'_>, design: &dyn Design, g: &mut Graph<'_>, inc: &mut IncTimer, edits: &TimerEdits) -> Result<(), Stop> {
    let cx = EventCtx { libs: &ctx.libs.libs, ideal_clock_mode: ctx.ideal_clock };
    for ev in &edits.events {
        inc.apply_event(&cx, ev).map_err(timer_stop)?;
    }
    let netlist = design.netlist();
    let index = g.pin_index();
    for net in &edits.updated_nets {
        let Some(n) = design.net_slot(net).map(|k| &netlist.nets[k]) else { continue };
        let pins: Vec<String> = n.pins.iter().map(|c| netlist.pin_name(c)).collect();
        let skip = pins.iter().filter_map(|p| index.get(p)).any(|&v| g.vertices[v].is_driver && g.ideal_clock.contains(&v));
        if skip {
            continue;
        }
        for p in &pins {
            inc.delays_invalid_from(p);
        }
    }
    inc.import(g);
    Ok(())
}

/// What the last update visited (`VYGES_RSZ_INC_TRACE=path`), as the instrumented reference
/// prints it: `DV|pin`, `AV|pin|changed`, `RV|pin|changed`, after a `SNAP|<trace length>` line.
fn inc_trace(inc: &IncTimer, trace_at: usize) {
    let Some(path) = std::env::var_os("VYGES_RSZ_INC_TRACE") else { return };
    use std::io::Write;
    let Ok(mut f) = std::fs::OpenOptions::new().create(true).append(true).open(path) else { return };
    let _ = writeln!(f, "SNAP|{trace_at}");
    for v in &inc.visited {
        let _ = writeln!(f, "DV|{v}");
    }
    for (v, c) in &inc.arrival_visits {
        let _ = writeln!(f, "AV|{v}|{}", u8::from(*c));
    }
    for l in &inc.arrival_values {
        let _ = writeln!(f, "AA|{l}");
    }
    for (v, c) in &inc.required_visits {
        let _ = writeln!(f, "RV|{v}|{}", u8::from(*c));
    }
}

/// `Sta::vertexWorstSlackPath(end, max)`, then `PathExpanded`: the max path with the fuzzily
/// least slack (the first, in tag order), walked back through its prev paths to the root.
/// `startIndex`: the pin reached by the clock-to-output arc nearest the end, else the root.
#[allow(clippy::too_many_arguments)]
fn expand(ctx: &Ctx<'_>, gs: &[Graph<'_>], ss: &[Search<'_, '_>], cs: &[BTreeSet<usize>], design: &dyn Design, scene: usize, end: usize, ideal: &BTreeSet<usize>) -> Result<Option<PathView>, Stop> {
    expand_at(ctx, gs, ss, cs, design, scene, end, None, ideal)
}

/// [`expand`] of the path `path` (an index into the vertex's paths) when given — a group's worst
/// end (`worstGroupEnd(...)->path()`) — else of the vertex's worst max path.
#[allow(clippy::too_many_arguments)]
fn expand_at(ctx: &Ctx<'_>, gs: &[Graph<'_>], ss: &[Search<'_, '_>], cs: &[BTreeSet<usize>], design: &dyn Design, scene: usize, end: usize, path: Option<usize>, ideal: &BTreeSet<usize>) -> Result<Option<PathView>, Stop> {
    let search = &ss[scene];
    let mut worst = path.map(|k| search.paths[end][k]);
    let mut min_slack = INF;
    for p in search.paths[end].iter().filter(|p| p.tag.mm == MAX && path.is_none()) {
        let slack = p.required - p.arrival;
        if fuzzy::less(slack, min_slack) {
            min_slack = slack;
            worst = Some(*p);
        }
    }
    let Some(p) = worst else { return Ok(None) };
    let (mut view, mut latch_d) = expand_path(ctx, gs, ss, cs, design, scene, end, p, ideal)?;
    // `visitLatchFaninSegments`: each latch D path (`PathExpanded::latchPaths`) expanded in turn;
    // a latch D already followed ends it.
    let mut visited = BTreeSet::new();
    while let Some((d_v, d_p)) = latch_d {
        if !visited.insert(d_v) {
            break;
        }
        let (seg, next) = expand_path(ctx, gs, ss, cs, design, scene, d_v, d_p, ideal)?;
        view.latch_segments.push(seg);
        latch_d = next;
    }
    Ok(Some(view))
}

/// `PathExpanded` of path `p` at vertex `end`, and its latch D path when it passes a latch D -> Q.
#[allow(clippy::too_many_arguments)]
fn expand_path(ctx: &Ctx<'_>, gs: &[Graph<'_>], ss: &[Search<'_, '_>], cs: &[BTreeSet<usize>], design: &dyn Design, scene: usize, end: usize, p: vyges_sta::search::Path, ideal: &BTreeSet<usize>) -> Result<(PathView, Option<(usize, vyges_sta::search::Path)>), Stop> {
    let _ = cs;
    let (g, search) = (&gs[scene], &ss[scene]);
    let mut p = p;
    // From the end back to the root.
    let mut chain = vec![(end, p)];
    while let Some(prev) = p.prev {
        p = *search.paths[prev.vertex].iter().find(|q| q.tag == prev.tag).ok_or_else(|| timer_stop(format!("{}: a path's prev path is not at its vertex", g.vname(prev.vertex))))?;
        chain.push((prev.vertex, p));
    }
    let mut start_from_end = None;
    let mut latch_d = None;
    for (i, (_, p)) in chain.iter().enumerate() {
        let Some(prev) = p.prev else { continue };
        match edge_arc_set(g, prev.edge).map(|s| s.role) {
            Some(Role::RegClkToQ | Role::LatchEnToQ) => {
                start_from_end = Some(i);
                break;
            }
            // An enabled latch's D -> Q: the path starts at the Q, keeps the latch D path, and
            // stops there ("this breaks latch loop paths").
            Some(Role::LatchDtoQ) => {
                start_from_end = Some(i);
                latch_d = Some(i + 1);
                break;
            }
            _ => {}
        }
    }
    if let Some(k) = latch_d {
        chain.truncate(k + 1);
    }
    let latch_d_path = latch_d.map(|k| chain[k]);
    let n = chain.len();
    let start = n - 1 - start_from_end.unwrap_or(n - 1);
    chain.reverse();
    Ok((view_of_chain(ctx, gs, ss, cs, design, scene, &chain, start, ideal), latch_d_path))
}

/// A target kept from before a move, read on the timer the move changed: `sta::Path` objects live
/// in their vertices' path arrays, so the `PathExpanded` a pass ranked its targets on still names
/// the same pins and tags, and each now reads the timer as it is (`repairPath` takes no update
/// between its targets; a target's live values come from the queries its moves make). Each pin of
/// `view`'s chain is found again by name and tag and staged as [`expand_path`] stages it. An error
/// names a pin or tag that is gone (the reference would read freed memory).
#[allow(clippy::too_many_arguments)]
fn restage(ctx: &Ctx<'_>, gs: &[Graph<'_>], ss: &[Search<'_, '_>], cs: &[BTreeSet<usize>], design: &dyn Design, view: &PathView, ideal: &BTreeSet<usize>) -> Result<PathView, String> {
    let (g, search) = (&gs[view.scene], &ss[view.scene]);
    let find = |pin: &str, is_driver: bool| vertex_at(g, pin, is_driver);
    let chain = refind_chain(&view.chain, find, &search.paths)?;
    let mut out = view_of_chain(ctx, gs, ss, cs, design, view.scene, &chain, view.start, ideal);
    for seg in &view.latch_segments {
        out.latch_segments.push(restage(ctx, gs, ss, cs, design, seg, ideal)?);
    }
    Ok(out)
}

/// Each key's vertex (`find`) and the path there with the key's tag, as the timer has it now.
/// A tag's identity is its CRPR clock VERTEX (`Tag::cmp`), which our graph numbers afresh on each
/// rebuild: a key names that vertex by pin (`vertex_of` its pin now), the rest compared as is.
fn refind_chain(keys: &[ChainKey], find: impl Fn(&str, bool) -> Option<usize>, paths: &[Vec<vyges_sta::search::Path>]) -> Result<Vec<(usize, vyges_sta::search::Path)>, String> {
    let mut chain = Vec::with_capacity(keys.len());
    for key in keys {
        let v = find(&key.pin, key.is_driver).ok_or_else(|| format!("pin {} is gone", key.pin))?;
        let crpr_now = match &key.crpr_pin {
            Some((pin, d)) => Some(find(pin, *d).ok_or_else(|| format!("CRPR clock pin {pin} of {} is gone", key.pin))?),
            None => None,
        };
        let same = |t: &vyges_sta::search::Tag| {
            let mut want = *key.tag;
            if let (Some(c), Some(now)) = (want.crpr.as_mut(), crpr_now) {
                c.vertex = now;
            }
            **t == want
        };
        let p = paths.get(v).and_then(|ps| ps.iter().find(|q| same(&q.tag))).ok_or_else(|| format!("pin {} has no path with tag {:?}", key.pin, key.tag))?;
        chain.push((v, *p));
    }
    Ok(chain)
}

/// One pin of a path as [`restage`] finds it again: its vertex by name and kind, its path by tag.
#[derive(Debug, Clone, PartialEq)]
struct ChainKey {
    pin: String,
    is_driver: bool,
    tag: vyges_sta::search::Tag,
    /// The tag's CRPR clock vertex, by pin and kind.
    crpr_pin: Option<(String, bool)>,
}

/// The stages of `chain` (root first), each with what its moves read off the timer.
#[allow(clippy::too_many_arguments)]
fn view_of_chain(ctx: &Ctx<'_>, gs: &[Graph<'_>], ss: &[Search<'_, '_>], cs: &[BTreeSet<usize>], design: &dyn Design, scene: usize, chain: &[(usize, vyges_sta::search::Path)], start: usize, ideal: &BTreeSet<usize>) -> PathView {
    let g = &gs[scene];
    let n = chain.len();
    // `checkMaxCapOK` (`checkCapacitance` over every scene), in scene 0's vertices.
    let sc = crate::timing::Scenes::new(gs);
    let all_parasitics: Vec<HashMap<String, vyges_sta::graph::NetParasitics>>;
    let parasitics: &[HashMap<String, vyges_sta::graph::NetParasitics>] = if gs.len() == 1 {
        std::slice::from_ref(design.parasitics(0))
    } else {
        all_parasitics = (0..gs.len()).map(|k| design.parasitics(k).clone()).collect();
        &all_parasitics
    };
    let ideal0: BTreeSet<usize> = if scene == 0 { ideal.clone() } else { ideal.iter().filter_map(|&u| crate::timing::vertex_named(&gs[0], &g.vname(u), g.vertices[u].is_driver)).collect() };
    let to_scene0 = |u: usize| if scene == 0 { Some(u) } else { crate::timing::vertex_named(&gs[0], &g.vname(u), g.vertices[u].is_driver) };
    // The pins that are not drivers of each instance on the chain, in vertex order: one pass over
    // the vertices for the whole chain, not one for each stage.
    let mut inst_loads: HashMap<usize, Vec<usize>> = chain.iter().filter_map(|(v, _)| match &g.vertices[*v].conn {
        vyges_sta::netlist::Conn::Inst(k, _) => Some((*k, Vec::new())),
        vyges_sta::netlist::Conn::Port(_) => None,
    }).collect();
    for (u, ux) in g.vertices.iter().enumerate().filter(|(_, ux)| !ux.is_driver) {
        if let vyges_sta::netlist::Conn::Inst(k, _) = &ux.conn {
            if let Some(loads) = inst_loads.get_mut(k) {
                loads.push(u);
            }
        }
    }
    let mut stages = Vec::with_capacity(n);
    for (i, (v, p)) in chain.iter().enumerate() {
        let vx = &g.vertices[*v];
        let inst_index = match &vx.conn {
            vyges_sta::netlist::Conn::Inst(k, _) => Some(*k),
            vyges_sta::netlist::Conn::Port(_) => None,
        };
        let top_port = vx.lib.is_none();
        let mut st = Stage {
            pin: g.vname(*v),
            is_driver: vx.is_driver,
            top_port,
            inst: inst_index.map(|k| g.netlist.insts[k].0.clone()),
            cell: vx.cell.as_deref().map(str::to_string),
            port: vx.port().map(str::to_string),
            load_delay: None,
            arc_delay: None,
            in_wire_delay: None,
            in_port: None,
            fanout: g.out_edges[*v].iter().filter(|&&e| matches!(g.edges[e].kind, EdgeKind::Wire)).count(),
            load_cap: 0.0,
            fanin_caps: Vec::new(),
            rf: p.tag.rf,
            unbuffer: None,
            in_slews: Vec::new(),
            rebuffer: None,
            fanout_slacks: None,
            split_slacks: None,
        };
        if let Some(prev) = p.prev {
            st.arc_delay = Some(g.delay[prev.edge][prev.arc][MAX]);
            if matches!(g.edges[prev.edge].kind, EdgeKind::Wire) {
                st.in_wire_delay = Some(g.delay[prev.edge][prev.arc][MAX]);
            }
            if let Some(set) = edge_arc_set(g, prev.edge) {
                st.in_port = Some(set.from.clone());
                st.load_delay = Some(g.delay[prev.edge][prev.arc][MAX] - arc_intrinsic(&set.arcs[prev.arc].model));
            }
        }
        if i > 0 && vx.is_driver && !top_port {
            st.load_cap = g.load_cap(*v, design.parasitics(scene));
            // Each input pin of the instance, its net's drivers' capacitance checks.
            for &u in inst_index.and_then(|k| inst_loads.get(&k)).into_iter().flatten() {
                let ux = &g.vertices[u];
                let reg_clk = ux.cell.as_deref().and_then(|c| ctx.libs.link_cell(c)).zip(ux.port()).is_some_and(|(c, port)| c.arc_sets.iter().any(|a| a.from == port && matches!(a.role, Role::RegClkToQ | Role::LatchEnToQ)));
                let scan = ux.cell.as_deref().and_then(|c| ctx.libs.link_cell(c)).zip(ux.port()).is_some_and(|(c, port)| is_scan_pin(c, port));
                let checks = if scan || max_cap_skips_pin(reg_clk, Some(ideal.contains(&u))) {
                    Vec::new()
                } else {
                    crate::timing::net_drivers(g, u)
                    .into_iter()
                    .filter_map(to_scene0)
                    .map(|d| {
                        let (cap, max_cap, slack, limited, _) = crate::timing::check_capacitance(&sc, d, parasitics, &ideal0, ctx.limits);
                        CapCheck { cap, max_cap, slack, limited }
                    })
                    .collect()
                };
                st.fanin_caps.push((ux.port().map(str::to_string).unwrap_or_default(), checks));
                // annotateInputSlews: an input pin with a liberty port.
                let is_input = ux.cell.as_deref().and_then(|c| ctx.libs.link_cell(c)).and_then(|c| c.port(ux.port()?)).is_some_and(|p| p.direction == vyges_sta::liberty::Direction::Input);
                if is_input {
                    st.in_slews.push((ux.port().map(str::to_string).unwrap_or_default(), [g.slew[u][0][MAX], g.slew[u][1][MAX]]));
                }
            }
        }
        stages.push(st);
    }
    if ctx.sequence.contains(&Move::Unbuffer) {
        probe_unbuffer(ctx, gs, ss, cs, design, scene, ideal, chain, &mut stages);
    }
    if ctx.sequence.contains(&Move::Clone) {
        for (i, (v, _)) in chain.iter().enumerate() {
            let st = &stages[i];
            if i > 0 && st.is_driver && !st.top_port && st.fanout > clone::CLONE_MIN_FANOUT {
                stages[i].fanout_slacks = Some(fanout_slacks(gs, scene, *v, stages[i].rf, false, ss));
            }
        }
    }
    if ctx.sequence.contains(&Move::SplitLoad) {
        for (i, (v, _)) in chain.iter().enumerate() {
            let st = &stages[i];
            if i > 0 && st.is_driver && !st.top_port && st.fanout > clone::CLONE_MIN_FANOUT {
                stages[i].split_slacks = Some(fanout_slacks(gs, scene, *v, stages[i].rf, true, ss));
            }
        }
    }
    if ctx.sequence.contains(&Move::Buffer) {
        for (i, (v, _)) in chain.iter().enumerate() {
            let st = &stages[i];
            if i > 0 && st.is_driver && !st.top_port && buffer_fanout_applicable(st.fanout) {
                stages[i].rebuffer = Some(probe_rebuffer(ctx, gs, ss, cs, design, &g.vname(*v)));
            }
        }
    }
    let key = |v: usize| (g.vname(v), g.vertices[v].is_driver);
    let chain = chain.iter().map(|(v, p)| ChainKey { pin: key(*v).0, is_driver: key(*v).1, tag: p.tag, crpr_pin: p.tag.crpr.map(|c| key(c.vertex)) }).collect();
    PathView { stages, start, scene, latch_segments: Vec::new(), chain }
}

/// `rebufferPin` up to its buffering: the driver's checks, `makeBufferedNet`, `annotateLoadSlacks`
/// (each load's worst max path walked back to the driver: its slack, its transition, and the
/// first such path per transition as `arrival_paths_`), `drvrPinTiming`'s arcs and `setPin`.
/// `corner_` is `cmdScene()` (scene 0): the buffered net and `setPin`'s limits are read there;
/// each load's path is its worst over EVERY scene (`vertexWorstSlackPath`), and a transition's
/// driver arc is timed in its arrival path's scene.
fn probe_rebuffer(ctx: &Ctx<'_>, gs: &[Graph<'_>], ss: &[Search<'_, '_>], _cs: &[BTreeSet<usize>], design: &dyn Design, drvr_name: &str) -> RebufProbe {
    let g = &gs[0];
    let Some(drvr) = vertex_at(g, drvr_name, true) else { return RebufProbe::Skip };
    let vx = &g.vertices[drvr];
    if vx.lib.is_none() {
        return RebufProbe::Warn(format!("[WARNING RSZ-2020] rebuffering does not support top port as the driver pin: {}", g.vname(drvr)));
    }
    let Some(net) = g.vertex_net[drvr] else { return RebufProbe::Skip };
    let (Some(cell_name), Some(_)) = (vx.cell.as_deref(), vx.port()) else { return RebufProbe::Skip };
    if !g.libs[vx.lib.expect("an instance pin")].cells.contains_key(cell_name) {
        return RebufProbe::Skip;
    }
    // hasTopLevelOutputPort.
    let top_out = g.netlist.nets[net].pins.iter().any(|c| matches!(c, vyges_sta::netlist::Conn::Port(k) if g.netlist.ports[*k].1 == vyges_sta::netlist::PortDir::Output));
    if top_out {
        return RebufProbe::Skip;
    }
    let net_name = &g.netlist.nets[net].name;
    let bctx = crate::buffered_net::Ctx { graph: g, libs: ctx.libs, sdc: ctx.env, limits: ctx.limits, dbu: ctx.dbu, rc: ctx.wire_rc, search: ss.first(), pin_clocks: None };
    let Some((bn, root)) = design.net_shape(net_name, &g.vname(drvr)).and_then(|shape| crate::buffered_net::make_buffered_net(&bctx, &shape).ok().flatten()) else {
        return RebufProbe::Warn(format!("[WARNING RSZ-0075] makeBufferedNet failed for driver {}", g.vname(drvr)));
    };
    match rebuffer_probe_of_net(ctx, gs, ss, design, drvr, &bn, root) {
        Some(p) => RebufProbe::Ready(Box::new(p)),
        None => RebufProbe::Skip,
    }
}

/// `annotateLoadSlacks` over a buffered net (each load's worst max path walked back to the
/// driver), `drvrPinTiming`'s arcs and `setPin`'s limits: the planner's input for one driver.
/// None for a driver without a liberty cell and port.
fn rebuffer_probe_of_net(ctx: &Ctx<'_>, gs: &[Graph<'_>], ss: &[Search<'_, '_>], design: &dyn Design, drvr: usize, bn: &crate::buffered_net::BufferedNet, root: usize) -> Option<rebuffer::Probe> {
    let g = &gs[0];
    let ideal: BTreeSet<usize> = gs[0].ideal_clock.iter().copied().collect();
    let vx = &g.vertices[drvr];
    let (cell_name, port) = (vx.cell.as_deref()?, vx.port()?);
    let cell = g.libs[vx.lib?].cells.get(cell_name)?;
    // The buffered net as rebuffer nodes, its loads annotated in visit order.
    let mut nodes: Vec<rebuffer::Node> = Vec::with_capacity(bn.nodes.len());
    for n in &bn.nodes {
        let kind = match n.kind {
            crate::buffered_net::Kind::Load { pin } => rebuffer::Kind::Load { pin: g.vname(pin) },
            crate::buffered_net::Kind::Junction { r, r2 } => rebuffer::Kind::Junction { r, r2 },
            crate::buffered_net::Kind::Wire { r } => rebuffer::Kind::Wire { r },
            crate::buffered_net::Kind::Via { r, ref_layer } => rebuffer::Kind::Via { r, ref_layer },
        };
        nodes.push(rebuffer::Node { kind, x: n.x, y: n.y, layer: n.layer, cap: n.cap, fanout: n.fanout, max_load_slew: n.max_load_slew, area: 0.0, slack_rf: None, slack: rebuffer::FixedDelay::ZERO, delay: rebuffer::FixedDelay::ZERO, arrival: rebuffer::FixedDelay::ZERO });
    }
    let mut arrival_paths: [Option<(usize, vyges_sta::search::Path)>; 2] = [None, None];
    let mut warnings = Vec::new();
    annotate_load_slacks(gs, ss, bn, root, &g.vname(drvr), &mut nodes, &mut arrival_paths, &mut warnings);
    let mut arcs: [Option<Option<rebuffer::DriverArc>>; 2] = [None, None];
    let mut arc_scenes = [0usize; 2];
    for rf in 0..2 {
        let Some((k, ap)) = arrival_paths[rf] else { continue };
        arc_scenes[rf] = k;
        let (gk, sk) = (&gs[k], &ss[k]);
        arcs[rf] = Some(ap.prev.and_then(|prev| {
            let dp = sk.paths[prev.vertex].iter().find(|q| q.tag == prev.tag)?;
            let set = edge_arc_set(gk, prev.edge)?;
            let arc = &set.arcs[prev.arc];
            // edgeFromSlew(..., max): an ideal clock pin's clock-to-output edge reads the ideal
            // clock slew (`idealClkSlew`).
            let ideal_clk = set.role == Role::RegClkToQ && gk.ideal_clock.contains(&prev.vertex);
            let from_slew = if ideal_clk { crate::timing::ideal_clk_slew(gk, prev.vertex, arc.from_rf, MAX) } else { gk.slew[prev.vertex][arc.from_rf][MAX] };
            // clkPathArrival for a clock path: the ideal clock's `(insertion + edge) + latency`
            // (no insertion here), else its arrival.
            let prev_arrival = match dp.tag.clk_edge.and_then(|e| ctx.ssdc.clocks.get(e / 2).map(|c| (e, c))) {
                Some((e, c)) if dp.tag.is_clock && !c.propagated => c.edge_time(e % 2) + f32::from_bits(dp.tag.latency),
                _ => dp.arrival,
            };
            Some(rebuffer::DriverArc { model: arc.model.clone(), from_slew, prev_arrival, arrival: ap.arrival })
        }));
    }
    let link = ctx.libs.link_cell(cell_name).unwrap_or(cell);
    // setPin: the fanout limit (the resizer's check, with its backstop); the driver's slew limit
    // at `corner_` (`findSlewLimit(drvr_port_, corner_)`: the scene port and its library).
    let (_, max_fanout, _) = crate::timing::check_fanout(g, design.net_info(), drvr, ctx.limits, &ideal);
    let fanout_limit = if max_fanout > 0.0 { max_fanout } else { INF };
    let lib = ctx.libs.scene_library(0, cell_name).unwrap_or(&g.libs[vx.lib.expect("an instance pin")]);
    let p = ctx.libs.scene_cell(0, cell_name).unwrap_or(link).port(port);
    let (max_slew, exists) = crate::timing::find_slew_limit(lib, p.map_or(vyges_sta::liberty::Direction::Output, |p| p.direction), p.and_then(|p| p.max_transition), ctx.limits);
    let drvr_pin_max_slew = if exists { (f64::from(max_slew) * (1.0 - 20.0 / 100.0)) as f32 } else { INF };
    Some(rebuffer::Probe {
        nodes,
        root,
        arcs,
        arc_scenes,
        drvr_port_cap: port_capacitance(link, port).unwrap_or(0.0),
        drvr_resistance: drvr_pin_resistance(g, &ctx.libs.libs, drvr, link, port),
        fanout_limit,
        drvr_pin_max_slew,
        pin: g.vname(drvr),
        warnings,
    })
}

/// `Rebuffer::reportBnetFailure`, at `commitDrivers` in driver order (OpenROAD #12611): a buffer
/// inside the tree whose own tree failed is RSZ-2002 on that buffer's input pin (the logger's
/// error ends the run there); the driver's own failed import is RSZ-2001 on the driver.
fn report_bnet_failure(drvr_pin: &str, inner: Option<&str>) -> Stop {
    match inner {
        Some(pin) => Stop::error("RSZ-2002", format!("failed bnet construction for {pin}")),
        None => Stop::error("RSZ-2001", format!("failed bnet construction for {drvr_pin}")),
    }
}

/// One driver's imported tree for `fullyRebuffer`, or why there is none.
enum FullProbe {
    /// No vertex for the pin.
    Skip,
    /// `importBufferTree` found no tree, or a buffer inside it whose own tree failed: the
    /// reference's error when the driver has fanout (`reportBnetFailure`), else nothing. `inner`
    /// is the first such buffer's input pin.
    NoTree { fanout: bool, inner: Option<String>, fanout_limit: f32, drvr_pin_max_slew: f32 },
    /// The tree with its loads annotated, the timer's slack at the driver (`sta_slack`).
    Ready(Box<rebuffer::Probe>, f32),
}

/// `Rebuffer::importBufferTree`: the driver's buffered net, each load that is the input of a
/// removable logic buffer (not a port buffer, `canRemoveBuffer(inst, true)`) replaced by that
/// buffer and the tree imported behind it. Nodes appended to `nodes`; the root's index.
/// The pin's vertex on that side (a bidirect pin has two), by the graph's own name index.
fn vertex_at(g: &Graph<'_>, pin: &str, driver: bool) -> Option<usize> {
    let &v = g.index().get(pin)?;
    g.vertices_named(v).find(|&u| g.vertices[u].is_driver == driver)
}

#[allow(clippy::too_many_arguments)]
fn import_buffer_tree<'a, 'g>(ctx: &'a Ctx<'_>, g: &'a Graph<'g>, search: Option<&'a Search<'a, 'g>>, design: &dyn Design, removable: &dyn Fn(&str, &str, &str) -> bool, drvr: usize, nodes: &mut Vec<rebuffer::Node>, failed: &mut Option<String>) -> Option<usize> {
    let net = g.vertex_net[drvr]?;
    let net_name = &g.netlist.nets[net].name;
    let bctx = crate::buffered_net::Ctx { graph: g, libs: ctx.libs, sdc: ctx.env, limits: ctx.limits, dbu: ctx.dbu, rc: ctx.wire_rc, search, pin_clocks: None };
    let (bn, root) = design.net_shape(net_name, &g.vname(drvr)).and_then(|shape| crate::buffered_net::make_buffered_net(&bctx, &shape).ok().flatten())?;
    let base = nodes.len();
    for n in &bn.nodes {
        let kind = match n.kind {
            crate::buffered_net::Kind::Load { pin } => rebuffer::Kind::Load { pin: g.vname(pin) },
            crate::buffered_net::Kind::Junction { r, r2 } => rebuffer::Kind::Junction { r: r + base, r2: r2 + base },
            crate::buffered_net::Kind::Wire { r } => rebuffer::Kind::Wire { r: r + base },
            crate::buffered_net::Kind::Via { r, ref_layer } => rebuffer::Kind::Via { r: r + base, ref_layer },
        };
        nodes.push(rebuffer::Node { kind, x: n.x, y: n.y, layer: n.layer, cap: n.cap, fanout: n.fanout, max_load_slew: n.max_load_slew, area: 0.0, slack_rf: None, slack: rebuffer::FixedDelay::ZERO, delay: rebuffer::FixedDelay::ZERO, arrival: rebuffer::FixedDelay::ZERO });
    }
    for k in base..base + bn.nodes.len() {
        let rebuffer::Kind::Load { pin } = nodes[k].kind.clone() else { continue };
        let Some(v) = vertex_at(g, &pin, false) else { continue };
        let lv = &g.vertices[v];
        let (Some(cell_name), Some(port)) = (lv.cell.as_deref(), lv.port()) else { continue };
        // `!cell->isBuffer()`: an inverter has buffer ports too, and stays a load
        let Some(cell) = ctx.libs.link_cell(cell_name).filter(|c| c.is_buffer()) else { continue };
        let Some((in_port, out_port)) = cell.buffer_ports() else { continue };
        if in_port.name != port {
            continue;
        }
        let Some((inst, _)) = pin.rsplit_once('/') else { continue };
        let vyges_sta::netlist::Conn::Inst(inst_index, _) = lv.conn.clone() else { continue };
        // the buffer's own nets: its input's and its output's (a buffer has no other signal pin)
        let out = vertex_at(g, &format!("{inst}/{}", out_port.name), true);
        let own = [g.vertex_net[v], out.and_then(|o| g.vertex_net[o])];
        if !ctx.sizing.masters.get(cell_name).is_some_and(|m| m.logic_std) || is_port_buffer_on(&g.netlist, inst_index, own.iter().flatten().copied()) || !removable(inst, &in_port.name, &out_port.name) {
            continue;
        }
        let Some(bd) = out else { continue };
        match import_buffer_tree(ctx, g, search, design, removable, bd, nodes, failed) {
            Some(inner) => {
                let nd = &mut nodes[k];
                nd.kind = rebuffer::Kind::Buffer { cell: cell_name.to_string(), r: inner };
            }
            None => {
                let fanout = g.out_edges[bd].iter().any(|&e| matches!(g.edges[e].kind, EdgeKind::Wire));
                if fanout && failed.is_none() {
                    *failed = Some(pin.to_string());
                }
            }
        }
    }
    Some(root + base)
}

/// The imported tree's areas, bottom-up as the constructors make them: a buffer its cell's area
/// over its subtree's, a wire or via its subtree's, a junction the sum.
fn import_areas(ctx: &Ctx<'_>, nodes: &mut [rebuffer::Node], n: usize) -> f32 {
    let a = match nodes[n].kind.clone() {
        rebuffer::Kind::Load { .. } => 0.0,
        rebuffer::Kind::Buffer { cell, r } => import_areas(ctx, nodes, r) + ctx.libs.link_cell(&cell).map_or(0.0, |c| c.area),
        rebuffer::Kind::Wire { r } | rebuffer::Kind::Via { r, .. } => import_areas(ctx, nodes, r),
        rebuffer::Kind::Junction { r, r2 } => import_areas(ctx, nodes, r) + import_areas(ctx, nodes, r2),
    };
    nodes[n].area = a;
    a
}

/// `isPortBuffer` (Rebuffer.cc): a buffer one of whose OWN terminals is on a net with exactly one
/// instance pin and a port. The instance is the netlist's index (from the caller's vertex): the
/// check compares indices, not pin names — by name it formatted every pin of the design per call,
/// and a name prefix also took in a hierarchical child (`u1/x/A` for `u1`), which upstream's
/// `dbInst::getITerms` never does. Here over the given nets: the buffer's own, from the caller's
/// graph (one walk of a whole netlist per call was O(design) per rebuffered load).
fn is_port_buffer_on(nl: &vyges_sta::netlist::Netlist, inst: usize, nets: impl Iterator<Item = usize>) -> bool {
    use vyges_sta::netlist::Conn;
    nets.into_iter().any(|k| {
        let (mut insts, mut on, mut ports) = (0, false, false);
        for c in &nl.nets[k].pins {
            match c {
                Conn::Inst(i, _) => {
                    insts += 1;
                    on |= *i == inst;
                }
                Conn::Port(_) => ports = true,
            }
        }
        on && insts == 1 && ports
    })
}

/// [`is_port_buffer_on`] over every net of the netlist: the oracle the tests hold the fast forms to.
#[cfg(test)]
fn is_port_buffer_in(nl: &vyges_sta::netlist::Netlist, inst: usize) -> bool {
    use vyges_sta::netlist::Conn;
    nl.nets.iter().any(|n| {
        let (mut insts, mut on, mut ports) = (0, false, false);
        for c in &n.pins {
            match c {
                Conn::Inst(i, _) => {
                    insts += 1;
                    on |= *i == inst;
                }
                Conn::Port(_) => ports = true,
            }
        }
        on && insts == 1 && ports
    })
}

/// [`is_port_buffer_in`] for every instance at once, in one walk of the nets: an instance is a
/// port buffer when it is the ONLY instance pin on a net that has a port.
fn port_buffers(nl: &vyges_sta::netlist::Netlist) -> Vec<bool> {
    use vyges_sta::netlist::Conn;
    let mut out = vec![false; nl.insts.len()];
    for n in &nl.nets {
        let (mut only, mut insts, mut ports) = (None, 0, false);
        for c in &n.pins {
            match c {
                Conn::Inst(i, _) => {
                    insts += 1;
                    only = Some(*i);
                }
                Conn::Port(_) => ports = true,
            }
        }
        if let (Some(i), 1, true) = (only, insts, ports) {
            out[i] = true;
        }
    }
    out
}

/// `annotateLoadSlacks` over an imported tree's loads (below its buffers too), each walked back
/// to the root driver.
#[allow(clippy::too_many_arguments)]
fn annotate_import_slacks(gs: &[Graph<'_>], ss: &[Search<'_, '_>], nodes: &mut [rebuffer::Node], n: usize, drvr: &str, arrival_paths: &mut [Option<(usize, vyges_sta::search::Path)>; 2], warnings: &mut Vec<String>) {
    match nodes[n].kind.clone() {
        rebuffer::Kind::Wire { r } | rebuffer::Kind::Via { r, .. } | rebuffer::Kind::Buffer { r, .. } => annotate_import_slacks(gs, ss, nodes, r, drvr, arrival_paths, warnings),
        rebuffer::Kind::Junction { r, r2 } => {
            annotate_import_slacks(gs, ss, nodes, r, drvr, arrival_paths, warnings);
            annotate_import_slacks(gs, ss, nodes, r2, drvr, arrival_paths, warnings);
        }
        rebuffer::Kind::Load { pin } => {
            let mut req: Option<(usize, usize, vyges_sta::search::Path)> = None;
            let mut min_slack = INF;
            for (k, (g, search)) in gs.iter().zip(ss).enumerate() {
                let Some(v) = vertex_at(g, &pin, false) else { continue };
                for p in search.paths[v].iter().filter(|p| p.tag.mm == MAX) {
                    let s = p.required - p.arrival;
                    if fuzzy::less(s, min_slack) {
                        min_slack = s;
                        req = Some((k, v, *p));
                    }
                }
            }
            let mut arrival = req.map(|(_, _, p)| p);
            if let Some((k, v, _)) = req {
                let (g, search) = (&gs[k], &ss[k]);
                let mut at = v;
                while let Some(a) = arrival {
                    if g.vname(at) == drvr && g.vertices[at].is_driver {
                        break;
                    }
                    arrival = a.prev.and_then(|pv| {
                        at = pv.vertex;
                        search.paths[pv.vertex].iter().find(|q| q.tag == pv.tag).copied()
                    });
                    if arrival.is_none() {
                        warnings.push(format!("[WARNING RSZ-2006] failed to trace timing path for load {pin} when buffering {drvr}"));
                    }
                }
            }
            match (req, arrival) {
                (Some((k, _, r)), Some(a)) => {
                    nodes[n].slack_rf = Some(rebuffer::Rfs::of(r.tag.rf));
                    nodes[n].slack = rebuffer::FixedDelay::from_secs(r.required - a.arrival);
                    if arrival_paths[r.tag.rf].is_none() {
                        arrival_paths[r.tag.rf] = Some((k, a));
                    }
                }
                _ => {
                    nodes[n].slack_rf = None;
                    nodes[n].slack = rebuffer::FixedDelay::inf();
                }
            }
        }
    }
}

/// `fullyRebuffer`'s per-driver read of the timer: `setPin`'s limits, `importBufferTree`,
/// `annotateLoadSlacks` (the original tree), the driver arcs, and the timer's own slack at the
/// driver (`vertexWorstSlackPath(drvr, max)`: required less arrival, INF without one).
#[allow(clippy::too_many_arguments)]
fn full_probe(ctx: &Ctx<'_>, gs: &[Graph<'_>], ss: &[Search<'_, '_>], _cs: &[BTreeSet<usize>], design: &dyn Design, removable: &dyn Fn(&str, &str, &str) -> bool, drvr_name: &str) -> FullProbe {
    let g = &gs[0];
    let Some(drvr) = vertex_at(g, drvr_name, true) else { return FullProbe::Skip };
    let vx = &g.vertices[drvr];
    let (Some(cell_name), Some(port)) = (vx.cell.as_deref(), vx.port()) else { return FullProbe::Skip };
    let Some(cell) = vx.lib.and_then(|l| g.libs[l].cells.get(cell_name)) else { return FullProbe::Skip };
    let link = ctx.libs.link_cell(cell_name).unwrap_or(cell);
    let (_, max_fanout, _) = crate::timing::check_fanout(g, design.net_info(), drvr, ctx.limits, &g.ideal_clock);
    let fanout_limit = if max_fanout > 0.0 { max_fanout } else { INF };
    let lib = ctx.libs.scene_library(0, cell_name).unwrap_or(&g.libs[vx.lib.expect("an instance pin")]);
    let p = ctx.libs.scene_cell(0, cell_name).unwrap_or(link).port(port);
    let (max_slew, exists) = crate::timing::find_slew_limit(lib, p.map_or(vyges_sta::liberty::Direction::Output, |p| p.direction), p.and_then(|p| p.max_transition), ctx.limits);
    let drvr_pin_max_slew = if exists { (f64::from(max_slew) * (1.0 - 20.0 / 100.0)) as f32 } else { INF };
    let mut nodes = Vec::new();
    let mut failed = None;
    let Some(root) = import_buffer_tree(ctx, g, ss.first(), design, removable, drvr, &mut nodes, &mut failed) else {
        let fanout = g.out_edges[drvr].iter().any(|&e| matches!(g.edges[e].kind, EdgeKind::Wire));
        return FullProbe::NoTree { fanout, inner: None, fanout_limit, drvr_pin_max_slew };
    };
    if failed.is_some() {
        return FullProbe::NoTree { fanout: true, inner: failed, fanout_limit, drvr_pin_max_slew };
    }
    import_areas(ctx, &mut nodes, root);
    let mut arrival_paths: [Option<(usize, vyges_sta::search::Path)>; 2] = [None, None];
    let mut warnings = Vec::new();
    annotate_import_slacks(gs, ss, &mut nodes, root, &g.vname(drvr), &mut arrival_paths, &mut warnings);
    let mut arcs: [Option<Option<rebuffer::DriverArc>>; 2] = [None, None];
    let mut arc_scenes = [0usize; 2];
    for rf in 0..2 {
        let Some((k, ap)) = arrival_paths[rf] else { continue };
        arc_scenes[rf] = k;
        let (gk, sk) = (&gs[k], &ss[k]);
        arcs[rf] = Some(ap.prev.and_then(|prev| {
            let dp = sk.paths[prev.vertex].iter().find(|q| q.tag == prev.tag)?;
            let set = edge_arc_set(gk, prev.edge)?;
            let arc = &set.arcs[prev.arc];
            let ideal_clk = set.role == Role::RegClkToQ && gk.ideal_clock.contains(&prev.vertex);
            let from_slew = if ideal_clk { crate::timing::ideal_clk_slew(gk, prev.vertex, arc.from_rf, MAX) } else { gk.slew[prev.vertex][arc.from_rf][MAX] };
            let prev_arrival = match dp.tag.clk_edge.and_then(|e| ctx.ssdc.clocks.get(e / 2).map(|c| (e, c))) {
                Some((e, c)) if dp.tag.is_clock && !c.propagated => c.edge_time(e % 2) + f32::from_bits(dp.tag.latency),
                _ => dp.arrival,
            };
            Some(rebuffer::DriverArc { model: arc.model.clone(), from_slew, prev_arrival, arrival: ap.arrival })
        }));
    }
    // the timer's slack at the driver: its worst max path over every scene
    let mut sta_slack = INF;
    for (gk, sk) in gs.iter().zip(ss) {
        let Some(u) = vertex_at(gk, drvr_name, true) else { continue };
        for q in sk.paths[u].iter().filter(|q| q.tag.mm == MAX) {
            let x = q.required - q.arrival;
            if fuzzy::less(x, sta_slack) {
                sta_slack = x;
            }
        }
    }
    FullProbe::Ready(
        Box::new(rebuffer::Probe { nodes, root, arcs, arc_scenes, drvr_port_cap: port_capacitance(link, port).unwrap_or(0.0), drvr_resistance: drvr_pin_resistance(g, &ctx.libs.libs, drvr, link, port), fanout_limit, drvr_pin_max_slew, pin: g.vname(drvr), warnings }),
        sta_slack,
    )
}

/// `Resizer::fullyRebuffer` (`rsz::fully_rebuffer`, and global placement's timing-driven
/// iterations after repair_design): every eligible driver, outputs first — or one pin — its net
/// re-buffered from scratch (the buffers it had stripped, the tree re-steinered, the timing and
/// area passes), the new tree exported as `place` instances and the old buffers removed; the
/// progress table.
pub fn fully_rebuffer(ctx: &Ctx<'_>, design: &mut dyn SetupDesign, args: &Args, user_pin: Option<&str>) -> Result<Outcome, Stop> {
    Ok(Repair::held(ctx, design, args, |r| r.fully_rebuffer(user_pin))?.0)
}

/// Each net's slack, and the timer's levels the call left (see [`Args::sta_levels`]).
pub type SlacksAndLevels = (BTreeMap<String, f32>, BTreeMap<String, i32>);

/// `Resizer::findResizeSlacks1`: per levelized driver, from the last, its net's slack at the
/// driver (`Sta::slack(drvr, max)`: the fuzzily least over every scene's max paths, INF without
/// one) — not a constant pin, a special net or a clock pin. By net; a later (lower) driver of a
/// net overwrites.
pub fn resize_slacks(ctx: &Ctx<'_>, design: &mut dyn SetupDesign, args: &Args) -> Result<SlacksAndLevels, Stop> {
    let (out, slacks) = Repair::held(ctx, design, args, resize_slacks_on)?;
    Ok((slacks, out.levels))
}

/// [`fully_rebuffer`], then [`resize_slacks`] on the SAME timer — `Resizer::findResizeSlacks`:
/// `findResizeSlacks1` reads `Sta::slack` on the timer the rebuffering left (its incremental
/// state, not a fresh timing: the two can differ in the last bit).
pub fn fully_rebuffer_with_slacks(ctx: &Ctx<'_>, design: &mut dyn SetupDesign, args: &Args, user_pin: Option<&str>) -> Result<(Outcome, BTreeMap<String, f32>), Stop> {
    Repair::held(ctx, design, args, |r| {
        r.fully_rebuffer(user_pin)?;
        crate::stage("rt:fully_rebuffer");
        let slacks = resize_slacks_on(r);
        crate::stage("rt:slacks");
        slacks
    })
}

/// `findResizeSlacks1` on the repair's timer: each `Sta::slack(drvr)` brings the delays and the
/// arrivals up to date and the requireds down to the driver; from the last driver down, that is
/// one whole update.
fn resize_slacks_on(r: &mut Repair<'_, '_>) -> Result<BTreeMap<String, f32>, Stop> {
    let ctx = r.ctx;
    let special: BTreeSet<String> = r.design.as_design().netlist().nets.iter().map(|n| n.name.clone()).filter(|n| !n.is_empty() && r.design.net_is_special(n)).collect();
    let edits = r.design.take_timer_edits();
    timed_all(ctx, r.design.as_design(), &mut r.timer, edits, |_, _, _| Ok(()))?;
    let levels = r.timer.inc[0].levels.clone();
    let slacks = timed_all(ctx, r.design.as_design(), &mut r.timer, no_edits(), |gs, ss, cs| {
        let g = &gs[0];
        // `levelizedDrvrVertices`: on the timer's (incremental) levels
        let level: Vec<i32> = (0..g.vertices.len()).map(|v| g.with_vname(v, |n| levels.get(n).copied()).unwrap_or(0)).collect();
        let drvrs = crate::timing::levelized_drvr_vertices(g, &level);
        let mut out = BTreeMap::new();
        for &d in drvrs.iter().rev() {
            let Some(net) = g.vertex_net[d].map(|k| g.netlist.nets[k].name.clone()) else { continue };
            if ctx.env.constants.contains_key(&g.vname(d)) || special.contains(&net) || cs[0].contains(&d) {
                continue;
            }
            let mut slack = INF;
            for (gk, sk) in gs.iter().zip(ss) {
                let Some(u) = same_vertex(g, gk, d) else { continue };
                for q in sk.paths[u].iter().filter(|q| q.tag.mm == MAX) {
                    let x = q.required - q.arrival;
                    if fuzzy::less(x, slack) {
                        slack = x;
                    }
                }
            }
            out.insert(net, slack);
        }
        Ok(out)
    })?;
    Ok(slacks)
}

/// fmt's `{}` for a float: the shortest form, an exponent from 1e16 or below 1e-4.
fn fmt_float(v: f32) -> String {
    let a = v.abs();
    if v != 0.0 && !(1e-4..1e16).contains(&a) {
        let s = format!("{v:e}");
        let (m, e) = s.split_once('e').unwrap_or((&s, "0"));
        let e: i32 = e.parse().unwrap_or(0);
        return format!("{m}e{}{:02}", if e < 0 { '-' } else { '+' }, e.abs());
    }
    format!("{v}")
}

impl Repair<'_, '_> {
    /// `fullyRebuffer`'s driver filter, over the levelized drivers: a flat net that is not
    /// dont_touch, not connected by abutment, SIGNAL and not special; the pin not a clock pin, a
    /// clock source, a constant or a tristate driver; an instance with a liberty cell that is not
    /// a buffer — or not a logic cell, or a port buffer.
    fn fully_rebuffer_drivers(&mut self) -> Result<Vec<String>, Stop> {
        let plain: BTreeSet<String> = self.design.as_design().netlist().nets.iter().map(|n| n.name.clone()).filter(|n| self.design.net_is_plain_signal(n)).collect();
        let info = self.design.net_info().clone();
        let edits = self.design.take_timer_edits();
        let ctx = self.ctx;
        // `ensureLevelized()` then `levelizedDrvrVertices()`: the drivers are listed on the levels
        // alone, no timing pass.
        let no_pass = Levels { delays: Upto::Skip, arrivals: Upto::Skip, requireds: Upto::Skip };
        timed_levels(ctx, self.design.as_design(), &mut self.timer, edits, &no_pass, |_, _, _| Ok(()))?;
        let levels = self.timer.inc[0].levels.clone();
        timed_levels(ctx, self.design.as_design(), &mut self.timer, no_edits(), &no_pass, |gs, _, cs| {
            let g = &gs[0];
            let level: Vec<i32> = (0..g.vertices.len()).map(|v| g.with_vname(v, |n| levels.get(n).copied()).unwrap_or(0)).collect();
            let port_buffer = port_buffers(&g.netlist);
            let mut out = Vec::new();
            for d in crate::timing::levelized_drvr_vertices(g, &level) {
                let vx = &g.vertices[d];
                let Some(net) = g.vertex_net[d].map(|k| g.netlist.nets[k].name.clone()) else { continue };
                if info.dont_touch.contains(&net) || info.abutment.contains(&net) || !plain.contains(&net) {
                    continue;
                }
                if cs[0].contains(&d) || ctx.clock_sources.contains(&g.vname(d)) || ctx.env.constants.contains_key(&g.vname(d)) {
                    continue;
                }
                let (Some(cell_name), Some(port)) = (vx.cell.as_deref(), vx.port()) else { continue };
                let Some(cell) = ctx.libs.link_cell(cell_name) else { continue };
                if cell.port(port).is_some_and(|p| p.is_any_tristate()) {
                    continue;
                }
                let vyges_sta::netlist::Conn::Inst(inst_index, _) = vx.conn.clone() else { continue };
                let logic = ctx.sizing.masters.get(cell_name).is_some_and(|m| m.logic_std);
                if !cell.is_buffer() || !logic || port_buffer[inst_index] {
                    out.push(g.vname(d));
                }
            }
            Ok(out)
        })
    }

    /// `printProgress`: the header at the start, a row every interval (or forced, or at the end
    /// as `final`), the closing rule at the end.
    #[allow(clippy::too_many_arguments)]
    fn fr_progress(&mut self, iteration: i64, force: bool, end: bool, remaining: i64, interval: i64, initial_area: f64, removed: i64, inserted: i64) {
        if iteration == 0 && !end {
            self.report("   Iter   |    Area   | Removed | Inserted |   Pins".into());
            self.report("          |           | Buffers | Buffers  | Remaining".into());
            self.report("-------------------------------------------------------".into());
        }
        if iteration % interval == 0 || force || end {
            let area = self.design.design_area();
            let pct = if initial_area.abs() > 0.0 { (area - initial_area) / initial_area * 100.0 } else { f64::INFINITY };
            let label = if end { "final".to_string() } else { iteration.to_string() };
            self.report(format!("{label:>9} | {pct:>+8.1}% | {removed:>7} | {inserted:>8} | {remaining:>9}"));
        }
        if end {
            self.report("-------------------------------------------------------".into());
        }
    }

    /// `fullyRebuffer`'s `propagate_edits` up to its timer passes: nothing without edited loads;
    /// else `updateParasitics` and the limit of `findDelays(max_level)` / `findArrivals(max_level)`
    /// — the deepest of the loads, read after the batch is levelized. (With route slacks wanted the
    /// edits are retimed whole here.) The loads are taken.
    fn fr_propagate_limit(&mut self, edited_loads: &mut Vec<String>) -> Result<Upto, Stop> {
        if edited_loads.is_empty() {
            return Ok(Upto::Skip);
        }
        let loads = std::mem::take(edited_loads);
        if self.design.route_slacks_wanted() {
            self.retime(&[])?;
            return Ok(Upto::Skip);
        }
        self.design.update_parasitics().map_err(timer_stop)?;
        self.timer.trace_at = self.out.trace.len();
        Ok(Upto::MaxOfPins(loads))
    }

    fn fully_rebuffer(&mut self, user_pin: Option<&str>) -> Result<(), Stop> {
        let rctx = self.ctx.rebuffer.ok_or_else(|| Stop::refused("RSZ-ABSENT", "fully_rebuffer without characterized buffers".into()))?;
        let mut pins = self.fully_rebuffer_drivers()?;
        pins.reverse();
        if let Some(p) = user_pin {
            pins = vec![p.to_string()];
        }
        let initial_area = self.design.design_area();
        let n = pins.len() as i64;
        let mut interval = (n / 10).max(1);
        if interval >= 1000 {
            interval = interval / 100 * 100;
        } else if interval >= 100 {
            interval = interval / 10 * 10;
        }
        let (mut removed, mut inserted) = (0i64, 0i64);
        // `sta_->findRequireds()`: the whole timer, once, before the drivers
        let edits = self.design.take_timer_edits();
        // `sta_->worstSlack(max_)` after it: the pass-start worst slack the critical band is
        // measured from (OpenROAD #12460)
        let ctx = self.ctx;
        let wns = timed_all(ctx, self.design.as_design(), &mut self.timer, edits, |gs, ss, cs| Ok(worst_slack(&setup_ends(ctx, gs, ss, cs)?).0))?;
        let critical_limit = rebuffer::critical_limit(wns);
        // OpenROAD #12128: drivers on one level are not in each other's fanin or fanout, so the
        // edits are propagated to timing once per level (`timing_level`), from the loads of the
        // edited trees (`edited_loads`), not after every driver. (The resized-instance refresh is
        // for `-rebuffer_size_driver`, refused here.)
        let mut timing_level: Option<i32> = None;
        let mut edited_loads: Vec<String> = Vec::new();
        for iter in 0..n {
            self.fr_progress(iter, false, false, n - iter, interval, initial_area, removed, inserted);
            let pin = pins[iter as usize].clone();
            // `if (drvr->level() != timing_level) refresh_timing(drvr)`: the pending edits
            // propagated (`propagate_edits`), then `search_->findRequireds(drvr->level())` — the
            // requireds only, down to the driver; on the same level, no timing at all. Its slacks
            // are read off the paths as they stand (`vertexWorstSlackPath`: no preamble).
            let level = self.timer.inc[0].levels.get(pin.as_str()).copied().unwrap_or(0);
            let head = if timing_level != Some(level) {
                timing_level = Some(level);
                let upto = self.fr_propagate_limit(&mut edited_loads)?;
                Levels { delays: upto.clone(), arrivals: upto, requireds: Upto::DownToPin(pin.clone()) }
            } else {
                Levels { delays: Upto::Skip, arrivals: Upto::Skip, requireds: Upto::Skip }
            };
            let edits = self.design.take_timer_edits();
            let ctx = self.ctx;
            let design = &*self.design;
            let removable = |i: &str, a: &str, b: &str| design.can_remove_buffer(i, a, b);
            let probe = timed_levels(ctx, design.as_design(), &mut self.timer, edits, &head, |gs, ss, cs| Ok(full_probe(ctx, gs, ss, cs, design.as_design(), &removable, &pin)))?;
            let (limit, max_slew) = match &probe {
                FullProbe::Skip => continue,
                FullProbe::NoTree { fanout_limit, drvr_pin_max_slew, .. } => (*fanout_limit, *drvr_pin_max_slew),
                FullProbe::Ready(p, _) => (p.fanout_limit, p.drvr_pin_max_slew),
            };
            let line = format!("[iter {iter}] buffering pin {pin} max_fanout={} max_slew={}", fmt_float(limit), self.ds(max_slew, 3));
            self.debug("rebuffer", 1, line);
            let (probe, sta_slack) = match probe {
                FullProbe::Skip => continue,
                FullProbe::NoTree { fanout: true, inner, .. } => return Err(report_bnet_failure(&pin, inner.as_deref())),
                FullProbe::NoTree { .. } => continue,
                FullProbe::Ready(p, s) => (p, s),
            };
            for w in &probe.warnings {
                self.report(w.clone());
            }
            let mut rb = rebuffer::Rebuf::new(rctx, &probe, self.debug_level("rebuffer"));
            let design = &*self.design;
            let res = rb.fully_rebuffer_tree(sta_slack, critical_limit, &|root, sinks| design.steiner_points(root, sinks));
            for (level, line) in std::mem::take(&mut rb.trace) {
                match level {
                    Some(l) => self.debug("rebuffer", l, line),
                    None => self.report(line),
                }
            }
            if let Some(r) = rb.refused.take() {
                return Err(Stop::refused("RSZ-ORDER", r));
            }
            let (area_tree, unbuffered) = match res {
                Ok(Some(t)) => t,
                Ok(None) => continue,
                Err(e) if e.starts_with("RSZ-2004") => {
                    self.fr_progress(iter, true, false, n - iter - 1, interval, initial_area, removed, inserted);
                    return Err(Stop::error("RSZ-2004", "failed area recovery".into()));
                }
                Err(e) => return Err(Stop::error("RSZ-REBUFFER", e)),
            };
            // `collectImportedTreeBufferInstances`: from the driver's net, every buffer whose input
            // is not a load of the unbuffered tree, and the nets behind it (a stack).
            let mut tree_loads = BTreeSet::new();
            let mut stack = vec![unbuffered];
            while let Some(k) = stack.pop() {
                match &rb.nodes[k].kind {
                    rebuffer::Kind::Wire { r } | rebuffer::Kind::Buffer { r, .. } | rebuffer::Kind::Via { r, .. } => stack.push(*r),
                    rebuffer::Kind::Junction { r, r2 } => {
                        stack.push(*r);
                        stack.push(*r2);
                    }
                    rebuffer::Kind::Load { pin } => {
                        tree_loads.insert(pin.clone());
                    }
                }
            }
            let design = self.design.as_design();
            let old = imported_tree_buffers(design.netlist(), &|c| self.ctx.libs.link_cell(c), &design.net_info().pin_id, &|p| listed_net_of(design, p), &pin, &tree_loads);
            let net = listed_net_name(design, &pin).ok_or_else(|| Stop::error("RSZ-REBUFFER", format!("{pin}: no net")))?;
            let mut count = 0i64;
            let mut inputs: HashMap<usize, String> = HashMap::new();
            let mut loads = Vec::new();
            let mut net = net;
            self.export_buffer_tree(&rb.nodes, area_tree, &mut net, &mut loads, &mut count, &mut inputs, "place", &mut Vec::new())?;
            inserted += count;
            for (inst, ip, op) in &old {
                self.design.remove_buffer(inst, ip, op).map_err(|e| Stop::error("RSZ-0168", e))?;
                removed += 1;
            }
            // `record_loads(unbuffered_tree)` when the tree changed anything: its loads wait for
            // the next level's (or the end's) propagation.
            if count > 0 || !old.is_empty() {
                edited_loads.extend(tree_loads.iter().cloned());
            }
            self.debug("rebuffer", 2, "-------------------------------".into());
        }
        // `propagate_edits()` after the last driver.
        let upto = self.fr_propagate_limit(&mut edited_loads)?;
        if !matches!(upto, Upto::Skip) {
            let edits = self.design.take_timer_edits();
            let after = Levels { delays: upto.clone(), arrivals: upto, requireds: Upto::Skip };
            timed_levels(self.ctx, self.design.as_design(), &mut self.timer, edits, &after, |_, _, _| Ok(()))?;
        }
        self.fr_progress(n, false, true, 0, interval, initial_area, removed, inserted);
        self.debug("rebuffer", 1, "Time spent".into());
        self.debug("rebuffer", 1, "----------".into());
        self.out.inserted = inserted;
        self.out.removed = removed;
        Ok(())
    }
}

/// The slot of the net a pin is on, where the netlist lists it: by the design's own lookups, or by a
/// pass over the nets for a design that has none.
fn listed_net_of(design: &dyn Design, pin: &str) -> Option<usize> {
    let nl = design.netlist();
    match design.pin_net(pin) {
        Some((net, _)) => design.net_slot(&net),
        None => nl.nets.iter().position(|n| n.pins.iter().any(|c| nl.pin_name_is(c, pin))),
    }
}

/// [`listed_net_of`]'s name (`network->net(pin)`: read off the pin, per pin and not per design).
fn listed_net_name(design: &dyn Design, pin: &str) -> Option<String> {
    listed_net_of(design, pin).map(|k| design.netlist().nets[k].name.clone())
}

/// `collectImportedTreeBufferInstances`: from the driver's net, every buffer whose input is not a
/// load of the unbuffered tree, then the nets behind it (a stack); `(instance, input, output)`.
fn imported_tree_buffers<'a>(nl: &vyges_sta::netlist::Netlist, link: &dyn Fn(&str) -> Option<&'a vyges_sta::liberty::Cell>, pin_id: &HashMap<String, u64>, net_of: &dyn Fn(&str) -> Option<usize>, drvr_pin: &str, tree_loads: &BTreeSet<String>) -> Vec<(String, String, String)> {
    let mut insts: Vec<(String, String, String)> = Vec::new();
    let mut queue: Vec<usize> = net_of(drvr_pin).into_iter().collect();
    while let Some(net) = queue.pop() {
        let nn = &nl.nets[net];
        // `connectedPinIterator(net)`: a PinSet, in pin id order (ITerm id × 2, BTerm id × 2 + 1)
        // — not the net's terminal list (odb reuses freed slots: neither creation nor name order)
        let mut pins: Vec<&vyges_sta::netlist::Conn> = nn.pins.iter().collect();
        pins.sort_by_key(|c| pin_id.get(&nl.pin_name(c)).copied().unwrap_or(u64::MAX));
        for c in pins {
            let name = nl.pin_name(c);
            let vyges_sta::netlist::Conn::Inst(i, _) = c else { continue };
            // `isBuffer()`: an inverter has buffer ports too, and is not collected
            let Some(cell) = link(&nl.insts[*i].1).filter(|c| c.is_buffer()) else { continue };
            let Some((ip, op)) = cell.buffer_ports() else { continue };
            let Some((inst, port)) = name.rsplit_once('/') else { continue };
            if port == ip.name && !tree_loads.contains(&name) {
                insts.push((inst.to_string(), ip.name.clone(), op.name.clone()));
                if let Some(on) = net_of(&format!("{inst}/{}", op.name)) {
                    queue.push(on);
                }
            }
        }
    }
    insts
}

/// `collectFanoutSlacks` (CloneMove) / `collectRankedFanoutSlacks` (SplitLoadMove, `split`): at
/// the path's transition, each out-edge's vertex's slack (`Sta::slack(vertex, rf, max)`: over
/// EVERY scene) less the driver's — at that transition for a clone, over both for a split, which
/// also skips a non-wire edge — in the reference's order. `drvr` is the path scene's vertex.
fn fanout_slacks(gs: &[Graph<'_>], scene: usize, drvr: usize, rf: usize, split: bool, ss: &[Search<'_, '_>]) -> Vec<clone::FanoutSlack> {
    let g = &gs[scene];
    // `Sta::slack(vertex, rf, scenes_, max)`: over the vertex's paths of every scene, the fuzzily
    // least (`delayLess`); a scene's paths after the earlier scene's, so a tie keeps the earlier.
    let slack_at = |v: usize, rf: Option<usize>| {
        let (vx, name) = (&g.vertices[v], g.vname(v));
        let mut s = INF;
        for (gk, sk) in gs.iter().zip(ss) {
            // by the name index: a pass over every vertex per fan-out was most of a long repair's time
            let Some(u) = crate::timing::vertex_named(gk, &name, vx.is_driver) else { continue };
            for p in sk.paths[u].iter().filter(|p| p.tag.mm == MAX && rf.is_none_or(|r| p.tag.rf == r)) {
                let x = p.required - p.arrival;
                if fuzzy::less(x, s) {
                    s = x;
                }
            }
        }
        s
    };
    let drvr_slack = slack_at(drvr, if split { None } else { Some(rf) });
    let fanouts = g.out_edges[drvr]
        .iter()
        .filter(|&&e| !split || matches!(g.edges[e].kind, EdgeKind::Wire))
        .map(|&e| {
            let to = g.edges[e].to;
            clone::FanoutSlack { pin: g.vname(to), slack: slack_at(to, Some(rf)) - drvr_slack, top_port: g.vertices[to].lib.is_none() }
        })
        .collect();
    clone::collect_fanout_slacks(fanouts)
}

/// `annotateLoadSlacks` over the buffered net: per load, `vertexWorstSlackPath(max)` — the
/// fuzzily least slack over every scene's paths, the earlier scene on a tie — walked back along
/// its previous paths (in its scene) to the driver; its slack `required − arrival(at the driver)`
/// and transition, or INF with none when the walk does not reach the driver.
#[allow(clippy::too_many_arguments)]
fn annotate_load_slacks(gs: &[Graph<'_>], ss: &[Search<'_, '_>], bn: &crate::buffered_net::BufferedNet, n: usize, drvr: &str, nodes: &mut [rebuffer::Node], arrival_paths: &mut [Option<(usize, vyges_sta::search::Path)>; 2], warnings: &mut Vec<String>) {
    match bn.nodes[n].kind {
        crate::buffered_net::Kind::Wire { r } | crate::buffered_net::Kind::Via { r, .. } => annotate_load_slacks(gs, ss, bn, r, drvr, nodes, arrival_paths, warnings),
        crate::buffered_net::Kind::Junction { r, r2 } => {
            annotate_load_slacks(gs, ss, bn, r, drvr, nodes, arrival_paths, warnings);
            annotate_load_slacks(gs, ss, bn, r2, drvr, nodes, arrival_paths, warnings);
        }
        crate::buffered_net::Kind::Load { pin } => {
            let name = gs[0].vname(pin);
            let name = name.as_str();
            let mut req: Option<(usize, usize, vyges_sta::search::Path)> = None;
            let mut min_slack = INF;
            for (k, (g, search)) in gs.iter().zip(ss).enumerate() {
                let Some(v) = vertex_at(g, name, false) else { continue };
                for p in search.paths[v].iter().filter(|p| p.tag.mm == MAX) {
                    let s = p.required - p.arrival;
                    if fuzzy::less(s, min_slack) {
                        min_slack = s;
                        req = Some((k, v, *p));
                    }
                }
            }
            let mut arrival = req.map(|(_, _, p)| p);
            if let Some((k, v, _)) = req {
                let (g, search) = (&gs[k], &ss[k]);
                let mut at = v;
                while let Some(a) = arrival {
                    if g.vname(at) == drvr && g.vertices[at].is_driver {
                        break;
                    }
                    arrival = a.prev.and_then(|pv| {
                        at = pv.vertex;
                        search.paths[pv.vertex].iter().find(|q| q.tag == pv.tag).copied()
                    });
                    if arrival.is_none() {
                        warnings.push(format!("[WARNING RSZ-2006] failed to trace timing path for load {} when buffering {}", name, drvr));
                    }
                }
            }
            match (req, arrival) {
                (Some((k, _, r)), Some(a)) => {
                    nodes[n].slack_rf = Some(rebuffer::Rfs::of(r.tag.rf));
                    nodes[n].slack = rebuffer::FixedDelay::from_secs(r.required - a.arrival);
                    if arrival_paths[r.tag.rf].is_none() {
                        arrival_paths[r.tag.rf] = Some((k, a));
                    }
                }
                _ => {
                    nodes[n].slack_rf = None;
                    nodes[n].slack = rebuffer::FixedDelay::inf();
                }
            }
        }
    }
}

/// UnbufferMove's timer verdict on each driver of the path that may be ranked
/// ([`unbuffer::probe`]), taken while the timer is at hand.
#[allow(clippy::too_many_arguments)]
fn probe_unbuffer(ctx: &Ctx<'_>, gs: &[Graph<'_>], ss: &[Search<'_, '_>], _cs: &[BTreeSet<usize>], design: &dyn Design, scene: usize, ideal: &BTreeSet<usize>, chain: &[(usize, vyges_sta::search::Path)], stages: &mut [Stage]) {
    let verdicts: Vec<Option<unbuffer::Verdict>> = with_unbuffer_timer(ctx, gs, ss, design, scene, ideal, |uctx, t| {
        let path: Vec<unbuffer::PathStage<'_>> = chain
            .iter()
            .zip(stages.iter())
            .map(|((v, _), st)| unbuffer::PathStage { vertex: *v, rf: st.rf, inst: st.inst.as_deref(), cell: st.cell.as_deref(), in_port: st.in_port.as_deref() })
            .collect();
        (0..stages.len())
            .map(|i| {
                let st = &stages[i];
                (i > 0 && st.is_driver && !st.top_port).then(|| unbuffer::probe(uctx, t, &path, i, st.fanout, None)).flatten()
            })
            .collect()
    });
    for (st, v) in stages.iter_mut().zip(verdicts) {
        st.unbuffer = v;
    }
}

/// The unbuffer probe's context and its timer at `scene` (every scene's too, with several).
fn with_unbuffer_timer<R>(ctx: &Ctx<'_>, gs: &[Graph<'_>], ss: &[Search<'_, '_>], design: &dyn Design, scene: usize, ideal: &BTreeSet<usize>, read: impl FnOnce(&unbuffer::Ctx<'_>, &unbuffer::Timer<'_, '_>) -> R) -> R {
    let (g, search) = (&gs[scene], &ss[scene]);
    let index: HashMap<String, usize> = (0..g.vertices.len()).map(|i| (g.vname(i), i)).collect();
    let steiner = |net: &str, drvr: &str| design.net_shape(net, drvr);
    // Several corners: every scene's timer, for the reads made over all of them.
    let several = gs.len() > 1;
    let all_parasitics: Vec<HashMap<String, vyges_sta::graph::NetParasitics>> =
        if several { (0..gs.len()).map(|k| design.parasitics(k).clone()).collect() } else { Vec::new() };
    let ideals: Vec<BTreeSet<usize>> =
        if several { gs.iter().map(|gk| gk.ideal_clock.iter().copied().collect()).collect() } else { Vec::new() };
    let indices: Vec<HashMap<String, usize>> = if several {
        gs.iter().map(|gk| (0..gk.vertices.len()).map(|i| (gk.vname(i), i)).collect()).collect()
    } else {
        Vec::new()
    };
    let multi = unbuffer::Multi { graphs: gs, searches: ss, parasitics: &all_parasitics, ideals: &ideals, indices: &indices };
    let t = unbuffer::Timer { g, search, parasitics: design.parasitics(scene), ideal, info: design.net_info(), index: &index, steiner: &steiner, multi: several.then_some(&multi), limits: ctx.limits };
    let uctx = unbuffer::Ctx {
        libs: ctx.libs,
        limits: ctx.limits,
        sdc: ctx.env,
        dbu: ctx.dbu,
        wire_rc: ctx.wire_rc,
        slew_shape_factor: ctx.slew_shape_factor,
        tgt_slews: ctx.sizing.tgt_slews,
        margin: ctx.margin,
        master_pins: ctx.master_pins,
        pin_addr: ctx.pin_addr,
        hierarchy: ctx.hierarchy,
    };
    read(&uctx, &t)
}

/// `SetupLegacyBase::rankPathDrivers`: from the start index, every driver that is not a top-level
/// port, with its load-dependent delay; by delay, larger first, a tie by the LATER index first.
fn rank_path_drivers(view: &PathView) -> Vec<(usize, f32)> {
    let mut load_delays = Vec::new();
    for (i, st) in view.stages.iter().enumerate().skip(view.start) {
        if i > 0 && st.is_driver && !st.top_port {
            // A diagnostic: the key's raw bits (`VYG_RANK`), as the instrumented reference
            // prints them (`VYGC|rankld`).
            if std::env::var_os("VYG_RANK").is_some() {
                eprintln!("VYGR|rankld|{}|{:08x}", st.pin, st.load_delay.unwrap_or(0.0).to_bits());
            }
            load_delays.push((i, st.load_delay.unwrap_or(0.0)));
        }
    }
    load_delays.sort_by(|a, b| b.1.partial_cmp(&a.1).unwrap_or(std::cmp::Ordering::Equal).then(b.0.cmp(&a.0)));
    load_delays
}

/// `LibertyPort::capacitance()`: the largest of its rise/fall, min/max values.
fn port_capacitance(cell: &Cell, port: &str) -> Option<f32> {
    let p = cell.port(port)?;
    Some(p.capacitance.iter().flatten().fold(f32::MIN, |a, &b| a.max(b)))
}

/// `inputPinCapacitance(pin, cell, max)`: the larger of the port's rise and fall max values, 0
/// when the cell has no such port.
fn input_pin_capacitance(cell: &Cell, port: &str) -> f32 {
    cell.port(port).map_or(0.0, |p| p.capacitance[0][MAX].max(p.capacitance[1][MAX]).max(0.0))
}

/// `LibertyPort::intrinsicDelay`: over the non-check arcs into the port, the largest intrinsic
/// delay fuzzily above 0; 0 when none is.
fn port_intrinsic_delay(cell: &Cell, port: &str) -> f32 {
    let mut max_delay = -INF;
    let mut found = false;
    for set in cell.arc_sets.iter().filter(|s| s.to == port && !s.role.is_timing_check()) {
        for arc in &set.arcs {
            let d = arc_intrinsic(&arc.model);
            if fuzzy::greater(d, 0.0) {
                if fuzzy::greater(d, max_delay) {
                    max_delay = d;
                }
                found = true;
            }
        }
    }
    if found { max_delay } else { 0.0 }
}

/// `Resizer::gateDelay(drvr_port, load_cap)`: over the non-check arcs into the port, each at the
/// target slew of its input transition and the lumped load, the larger delay per output
/// transition (from −INF); then the larger of rise and fall.
fn gate_delay(sizing: &Sizing<'_>, cell: &Cell, port: &str, load_cap: f32) -> f32 {
    let delays = gate_delays(sizing, cell, port, load_cap);
    crate::rebuffer::std_max(delays[0], delays[1])
}

/// `Resizer::gateDelay(drvr_port, rf, load_cap)`: [`gate_delay`]'s delay of one output transition.
fn gate_delay_rf(sizing: &Sizing<'_>, cell: &Cell, port: &str, rf: usize, load_cap: f32) -> f32 {
    gate_delays(sizing, cell, port, load_cap)[rf]
}

/// `Resizer::gateDelays`: per output transition, the larger arc delay (from −INF).
fn gate_delays(sizing: &Sizing<'_>, cell: &Cell, port: &str, load_cap: f32) -> [f32; 2] {
    let mut delays = [-INF; 2];
    for set in cell.arc_sets.iter().filter(|s| s.to == port && !s.role.is_timing_check()) {
        for arc in &set.arcs {
            if let Model::Gate(m) = &arc.model {
                let (delay, _) = m.gate_delay(sizing.tgt_slews[arc.from_rf], load_cap);
                delays[arc.to_rf] = crate::rebuffer::std_max(delays[arc.to_rf], delay);
            }
        }
    }
    delays
}

/// `LibertyPort::driveResistance(rf, max)`: over the non-check arcs into the port whose output
/// transition is `rf`, the largest positive arc drive resistance; 0 when none.
fn drive_resistance_rf(cell: &Cell, port: &str, rf: usize) -> f32 {
    let mut max_drive = -INF;
    let mut found = false;
    for set in cell.arc_sets.iter().filter(|s| s.to == port && !s.role.is_timing_check()) {
        for arc in set.arcs.iter().filter(|a| a.to_rf == rf) {
            if let Model::Gate(m) = &arc.model {
                let drive = m.drive_resistance();
                if drive > 0.0 {
                    if drive > max_drive {
                        max_drive = drive;
                    }
                    found = true;
                }
            }
        }
    }
    if found { max_drive } else { 0.0 }
}

/// `Resizer::selectBetterRfDriveVtCell`: walking the VT-equivalent cells (ascending leakage) past
/// the cell itself, the running best becomes each candidate that weakens no drive — at every
/// scene's max cell, each output of the running best has a same-named port on the candidate whose
/// rise and fall drive resistances are no larger. None when the running best stays the cell, or the
/// cell is not among its equivalents (upstream e8a60441a3; before it, the last equivalent).
///
/// A scene cell is never missing here: `Libs::scene_cell` falls back to the link cell.
fn select_better_rf_drive_vt_cell(ctx: &Ctx<'_>, cell: &str) -> Option<String> {
    let equiv = ctx.sizing.vt_equiv_cells(cell, ctx.vt_category_count);
    better_rf_drive_walk(&equiv, cell, |best, cand| weakens_drive(ctx.libs, best, cand))
}

/// `Resizer::maxCapIncrease`: the load a driver still accepts — 0 when it already violates its
/// limit, `max_cap − cap` within it, infinity with no limit (`max_cap > 0` at a scene). Upstream
/// 6c1ea36e45: `checkMaxCapOK` is `cap_delta <= maxCapIncrease`, where it was `cap + cap_delta <=
/// max_cap` (or `<= cap` when violating) — the two differ at the float boundary.
pub(crate) fn max_cap_increase(cap: f32, max_cap: f32, cap_slack: f32, limited: bool) -> f32 {
    if max_cap > 0.0 && limited {
        if cap_slack < 0.0 {
            return 0.0;
        }
        return max_cap - cap;
    }
    f32::INFINITY
}

/// `terminateProgress`'s skip: with a setup margin, once the initial or the current TNS is 0 the
/// remaining work targets the margin, which the fix rate cannot measure — no exit, the TNS kept
/// (upstream 3df123c405, 1d391a6b85, 910a49987c, d1c3ab4a914: only with a margin; before them
/// the rate was always taken, dividing by a zero initial TNS).
fn fix_rate_unmeasurable(setup_margin: f32, initial_tns: f32, curr_tns: f32) -> bool {
    setup_margin > 0.0 && (initial_tns >= 0.0 || curr_tns >= 0.0)
}

/// `selectBetterRfDriveVtCell`'s walk over the equivalents after the cell.
fn better_rf_drive_walk(equiv: &[String], cell: &str, weakens: impl Fn(&str, &str) -> bool) -> Option<String> {
    let at = equiv.iter().position(|c| c == cell)?;
    let mut running_best = cell;
    for cand in &equiv[at + 1..] {
        if !weakens(running_best, cand) {
            running_best = cand;
        }
    }
    (running_best != cell).then(|| running_best.to_string())
}

/// `collectStartpointFanoutViolators`' startpoint (upstream f31077f4ab): collected when it
/// violates, unless it is a top-level port (no liberty driver to repair; only its fanout counts).
fn collects_startpoint(is_top_port: bool, rise_slack: f32, threshold: f32) -> bool {
    !is_top_port && rise_slack < threshold
}

/// `selectBetterRfDriveVtCell`'s test of a candidate against the running best, scene by scene.
fn weakens_drive(libs: &Libs, best: &str, cand: &str) -> bool {
    use vyges_sta::liberty::Direction;
    for k in 0..libs.scene_count() {
        let Some(best_corner) = libs.scene_cell(k, best) else { continue };
        let Some(cand_corner) = libs.scene_cell(k, cand) else { return true };
        for best_port in best_corner.ports.iter().filter(|p| matches!(p.direction, Direction::Output | Direction::Tristate | Direction::Bidirect)) {
            if cand_corner.port(&best_port.name).is_none() {
                return true;
            }
            for rf in 0..2 {
                if drive_resistance_rf(cand_corner, &best_port.name, rf) > drive_resistance_rf(best_corner, &best_port.name, rf) {
                    return true;
                }
            }
        }
    }
    false
}

/// `LibertyPort::capacitance(rf, max)`.
fn port_capacitance_rf(cell: &Cell, port: &str, rf: usize) -> Option<f32> {
    Some(cell.port(port)?.capacitance[rf][MAX])
}

/// `upsizeCell`'s cost of a nominal cell: its leakage when positive, else its LEF area when
/// positive, else its liberty area when positive — one entry per metric, `None` where unavailable.
pub(super) fn upsize_costs(sizing: &Sizing<'_>, name: &str) -> [Option<f32>; 3] {
    let cell = sizing.libs.link_cell(name);
    let leakage = cell.and_then(crate::sizing::cell_leakage).filter(|&l| l > 0.0);
    let lef_area = sizing.masters.get(name).filter(|m| m.area > 0).map(|m| m.area as f32);
    let lib_area = cell.map(|c| c.area).filter(|&a| a > 0.0);
    [leakage, lef_area, lib_area]
}

/// `SizeUpGenerator::upsizeCell` (upstream e8a60441a37, 52952d39cca): over the swappable cells in
/// their class order, the source skipped, those that drive no weaker on EITHER edge
/// (`driveResistance(rise|fall, max)` at the scene) and whose stage delay — `gateDelay` on the
/// path's output edge at the load, plus the previous driver's resistance times the input
/// capacitance of the path's input edge — is smaller; of those, the best delay gain per unit cost
/// (`(delay − new) / max(1, new/old cost)` on the first metric both cells have: leakage, LEF area,
/// liberty area), the first on a tie; none when no cell gains.
#[allow(clippy::too_many_arguments)]
fn upsize_cell(sizing: &Sizing<'_>, scene: usize, in_port: &str, in_rf: usize, cell: &str, drvr_port: &str, drvr_rf: usize, load_cap: f32, prev_drive: f32) -> Result<Option<String>, Stop> {
    let libs = sizing.libs;
    let swappable = sizing.swappable_cells(cell)?;
    if swappable.is_empty() {
        return Ok(None);
    }
    let cell_costs = upsize_costs(sizing, cell);
    // new/old on the first metric both support (never mixing units).
    let cost_ratio = |name: &str| -> Option<f32> {
        let new_costs = upsize_costs(sizing, name);
        cell_costs.iter().zip(new_costs).find_map(|(old, new)| Some(new? / (*old)?))
    };
    // The current cell's ports at the scene (`scenePort`).
    let Some(c) = libs.scene_cell(scene, cell) else { return Ok(None) };
    let (Some(_), Some(in_cap)) = (c.port(drvr_port), port_capacitance_rf(c, in_port, in_rf)) else { return Ok(None) };
    let drive_r = [drive_resistance_rf(c, drvr_port, 0), drive_resistance_rf(c, drvr_port, 1)];
    let delay = gate_delay_rf(sizing, c, drvr_port, drvr_rf, load_cap) + prev_drive * in_cap;
    let mut best: Option<String> = None;
    let mut best_score = 0.0f32;
    for name in swappable {
        if name == cell {
            continue;
        }
        let Some(s) = libs.scene_cell(scene, &name) else { continue };
        let (Some(_), Some(s_in_cap)) = (s.port(drvr_port), port_capacitance_rf(s, in_port, in_rf)) else { continue };
        let s_drive_r = [drive_resistance_rf(s, drvr_port, 0), drive_resistance_rf(s, drvr_port, 1)];
        let s_delay = gate_delay_rf(sizing, s, drvr_port, drvr_rf, load_cap) + prev_drive * s_in_cap;
        if s_drive_r[0] > drive_r[0] || s_drive_r[1] > drive_r[1] || s_delay >= delay {
            continue;
        }
        let Some(ratio) = cost_ratio(&name) else { continue };
        let score = (delay - s_delay) / 1.0f32.max(ratio);
        if score > best_score {
            best = Some(name);
            best_score = score;
        }
    }
    Ok(best)
}

/// `Rebuffer::loadSlewSatisfactory` for the net's own driver port at the f11b4276 pin (OpenROAD
/// #12109): `resizer_->driveResistance(pin_)` — the largest arc drive over the driver's searched
/// fanin edges, else the port's.
fn drvr_pin_resistance(g: &Graph<'_>, libs: &[vyges_sta::liberty::Library], drvr: usize, link: &vyges_sta::liberty::Cell, port: &str) -> f32 {
    vyges_sta::search::eval_drive_resistance(g, libs, drvr).unwrap_or_else(|| link.drive_resistance(port))
}

/// `Resizer::replacementPreservesMaxCap`'s register-clock skip (upstream 21e78aafd40): a register
/// clock pin's fanin net is not checked only when the target has a mode (`Target::mode`: its
/// scene, else its endpoint path's) and the pin's clock is ideal there. `mode_ideal` is `None` for
/// a target with neither (a `CRIT_VT_SWAP` instance), whose clock pins are always checked.
fn max_cap_skips_pin(is_reg_clk: bool, mode_ideal: Option<bool>) -> bool {
    is_reg_clk && mode_ideal == Some(true)
}

/// `replacementPreservesMaxCap`'s scan skip (`dbNetwork::isScanEnable` / `isScanIn`): the pin is
/// the cell's (its `test_cell`'s) FIRST port, in declaration order, whose `signal_type` is
/// `test_scan_enable[_inverted]` — or the first that is `test_scan_in[_inverted]`. Its fanin net
/// is never checked (at 4155ac3 unconditionally: 21e78aafd40's high-fanout condition was dropped).
pub(crate) fn is_scan_pin(cell: &Cell, port: &str) -> bool {
    use vyges_sta::liberty::ScanSignalType as T;
    let Some(test) = cell.test_cell.as_deref() else { return false };
    let first = |types: &[T]| test.ports.iter().find(|p| types.contains(&p.scan_signal_type)).map(|p| p.name.as_str());
    first(&[T::Enable, T::EnableInverted]) == Some(port) || first(&[T::Input, T::InputInverted]) == Some(port)
}

/// `Resizer::replacementPreservesMaxCap`: each input pin whose capacitance grows must leave every
/// driver of its net within its limit (`checkMaxCapOK`: a driver already over it may not grow).
fn replacement_preserves_max_cap(libs: &Libs, cell: &str, replacement: &str, fanin_caps: &[(String, Vec<CapCheck>)]) -> bool {
    let (Some(cur), Some(rep)) = (libs.link_cell(cell), libs.link_cell(replacement)) else { return true };
    for (port, checks) in fanin_caps {
        let cap_delta = input_pin_capacitance(rep, port) - input_pin_capacitance(cur, port);
        if cap_delta <= 0.0 {
            continue;
        }
        for c in checks {
            // `checkMaxCapOK`: the delta against the driver's headroom.
            if cap_delta > max_cap_increase(c.cap, c.max_cap, c.slack, c.limited) {
                return false;
            }
        }
    }
    true
}

/// `RepairHold::findClockTreePins` (upstream 022bcd85d2b): from every clock sink in the clock
/// network — a register or latch clock pin (`isRegClkPin`: its port is the from of a clock-to-Q or
/// enable-to-Q arc set), a check's clock pin (`isCheckClk`: the from of a timing-check arc set),
/// or a top-level output port — backward through each non-check fanin edge whose from pin is in
/// the clock network. Pins that only feed data (a clock used as data) are not reached. By pin name.
fn clock_tree_pins(g: &Graph<'_>, clocks: &BTreeSet<usize>) -> BTreeSet<String> {
    let port_role = |v: usize, test: &dyn Fn(Role) -> bool| -> bool {
        let vx = &g.vertices[v];
        let (Some(cell), Some(port)) = (vx.lib.and_then(|l| g.libs.get(l)).and_then(|l| l.cells.get(vx.cell.as_deref()?)), vx.port()) else { return false };
        cell.arc_sets.iter().any(|a| a.from == port && test(a.role))
    };
    let is_sink = |v: usize| {
        let vx = &g.vertices[v];
        port_role(v, &|r| matches!(r, Role::RegClkToQ | Role::LatchEnToQ)) || port_role(v, &|r| r.is_timing_check()) || (g.is_port(v) && !vx.is_driver)
    };
    let clock_pins: BTreeSet<String> = clocks.iter().map(|&v| g.vname(v)).collect();
    let mut tree: BTreeSet<String> = BTreeSet::new();
    let mut queue: Vec<String> = Vec::new();
    for &v in clocks {
        if is_sink(v) && tree.insert(g.vname(v)) {
            queue.push(g.vname(v));
        }
    }
    // `pinVertices`: a pin's vertex and, for a bidirect, its driver vertex.
    let mut vertices: HashMap<String, Vec<usize>> = HashMap::new();
    for (u, _) in g.vertices.iter().enumerate() {
        vertices.entry(g.vname(u)).or_default().push(u);
    }
    let is_check = |e: usize| matches!(g.edges[e].kind, EdgeKind::Gate { set } if g.arc_set(e, set).role.is_timing_check());
    while let Some(pin) = queue.pop() {
        for &to in vertices.get(pin.as_str()).map_or(&[][..], |v| v.as_slice()) {
            for &e in &g.in_edges[to] {
                if is_check(e) {
                    continue;
                }
                let from = &g.vname(g.edges[e].from);
                if clock_pins.contains(from.as_str()) && tree.insert(from.clone()) {
                    queue.push(from.clone());
                }
            }
        }
    }
    tree
}

/// `repairEndpoint`'s post-loop finish of an open journal: restored when worsening passes are
/// pending since the last improved checkpoint, accepted otherwise (upstream 2494eb313a8).
fn restores_open_journal(decreasing_slack_passes: i64) -> bool {
    decreasing_slack_passes > 0
}

/// `BufferGenerator::isApplicable`'s fanout: 1 up to `kRebufferMaxFanout` exclusive — a
/// point-to-point net is a target since upstream 6fe943b1c8f (it took 2 or more before).
fn buffer_fanout_applicable(fanout: usize) -> bool {
    (1..rebuffer::REBUFFER_MAX_FANOUT).contains(&fanout)
}

/// `repairBudget` / `repairsPerPass` past their max check: 1 plus `max − 1` scaled by where the
/// slack's violation sits between `min_viol` and `max_viol` — `std::round` of the float expression
/// added to an int — clamped to `[1, max]` (upstream 92dc2f20db2: a violation below `min_viol` used
/// to give 0 or fewer, and `repairPath` then changed nothing). 1 when the span is 0. The callers
/// have returned 0 for a max below 1 first.
fn interpolated_repairs(max_repairs_per_pass: i64, path_slack: f32, min_viol: f32, max_viol: f32) -> i64 {
    let mut repairs = 1i64;
    if max_viol - min_viol != 0.0 {
        repairs += ((max_repairs_per_pass - 1) as f32 * (-path_slack - min_viol) / (max_viol - min_viol)).round() as i64;
        repairs = repairs.clamp(1, max_repairs_per_pass);
    }
    repairs
}

/// `SetupLegacyBase::repairBudget`: 0 for a max of 0 or less; else 1 when forced, else
/// [`interpolated_repairs`].
fn repair_budget(max_repairs_per_pass: i64, path_slack: f32, min_viol: f32, max_viol: f32, force_single_repair: bool) -> i64 {
    if max_repairs_per_pass <= 0 {
        return 0;
    }
    let repairs = interpolated_repairs(max_repairs_per_pass, path_slack, min_viol, max_viol);
    if force_single_repair { 1 } else { repairs }
}

/// `RepairHold::mergeInit`: every slack, min and max side, at INF (upstream 2045c6ccbc4; the
/// max side was -INF before).
fn merge_init() -> [[f32; 2]; 2] {
    [[INF, INF], [INF, INF]]
}

/// `RepairHold::mergeInto(from, result)`: per transition, `std::min` of the min slacks and (since
/// upstream 2045c6ccbc4) `std::min` of the max slacks.
fn merge_into(from: &[[f32; 2]; 2], result: &mut [[f32; 2]; 2]) {
    for (merged, from) in result.iter_mut().zip(from) {
        merged[MIN] = crate::rebuffer::std_min(merged[MIN], from[MIN]);
        merged[MAX] = crate::rebuffer::std_min(merged[MAX], from[MAX]);
    }
}

/// A size-up the generator proposes: the instance, its cell now, the replacement.
struct SizeUp {
    inst: String,
    from: String,
    to: String,
}

/// `SizeUpGenerator::generate` on the path's driver at `index`: `resolveDriverContext` (an
/// instance pin, not dont_touch, not fixed, a logic standard cell), `loadStageContext` (the driver's load,
/// the input port the path entered by, the previous driver's drive resistance), `upsizeCell`, and
/// the max-capacitance guard.
fn size_up(ctx: &Ctx<'_>, design: &dyn Design, view: &PathView, index: usize) -> Result<Option<SizeUp>, Stop> {
    let st = &view.stages[index];
    let (Some(inst), Some(cell), Some(port)) = (&st.inst, &st.cell, &st.port) else { return Ok(None) };
    if design.net_info().dont_touch_insts.contains(inst) || design.net_info().fixed_insts.contains(inst) || !ctx.sizing.masters.get(cell).is_some_and(|m| m.logic_std) {
        return Ok(None);
    }
    let Some(in_port) = &st.in_port else { return Ok(None) };
    // The driver path's prev path's prev path: the previous driver (a top-level port has no
    // liberty port, so no drive).
    // The arc into the driver: its from edge (the input pin's transition) and to edge (the
    // driver's).
    let Some(in_rf) = index.checked_sub(1).map(|k| view.stages[k].rf) else { return Ok(None) };
    let drvr_rf = st.rf;
    // The previous driver's resistance on the input edge, at the scene (`scenePort`, else its own).
    let prev_drive = match index.checked_sub(2).map(|k| &view.stages[k]) {
        Some(Stage { cell: Some(c), port: Some(p), .. }) => ctx.libs.scene_cell(view.scene, c).map_or(0.0, |c| drive_resistance_rf(c, p, in_rf)),
        _ => 0.0,
    };
    let Some(to) = upsize_cell(ctx.sizing, view.scene, in_port, in_rf, cell, port, drvr_rf, st.load_cap, prev_drive)? else { return Ok(None) };
    if !replacement_preserves_max_cap(ctx.libs, cell, &to, &st.fanin_caps) {
        return Ok(None);
    }
    Ok(Some(SizeUp { inst: inst.clone(), from: cell.clone(), to }))
}

/// `MoveResult`: an accepted move's type, count and the instances it touched.
#[derive(Debug, Clone)]
struct MoveResult {
    kind: Move,
    count: i64,
    insts: Vec<String>,
}

/// `MoveCommitter`'s accounting per move type, and its journal: per open level, the results
/// accepted in it (the design keeps the edits' own journal). An instance is remembered by its odb
/// id: the reference keys its sets by `Instance*` — the odb object's address — and odb reuses a
/// destroyed object's slot, so an instance made after an undo inherits whatever its slot's
/// previous owner had been through.
#[derive(Default)]
struct Committer {
    committed: HashMap<Move, i64>,
    pending: HashMap<Move, i64>,
    /// The instances each type touched in committed levels. A restored level's touches are
    /// unwound with it (OpenROAD #12575): only an accepted level's pending touches reach this set.
    committed_insts: HashMap<Move, BTreeSet<u32>>,
    pending_insts: HashMap<Move, Vec<u32>>,
    levels: Vec<Vec<(MoveResult, Vec<u32>)>>,
}

impl Committer {
    /// `totalMoves(type)`: committed and pending.
    fn total(&self, m: Move) -> i64 {
        self.committed.get(&m).copied().unwrap_or(0) + self.pending.get(&m).copied().unwrap_or(0)
    }

    fn committed(&self, m: Move) -> i64 {
        self.committed.get(&m).copied().unwrap_or(0)
    }

    /// `recordAcceptedResult` (the touched instances by odb id).
    fn record(&mut self, r: &MoveResult, ids: &[u32]) {
        *self.pending.entry(r.kind).or_default() += r.count;
        for &i in ids {
            self.pending_insts.entry(r.kind).or_default().push(i);
        }
    }

    /// `unrecordAcceptedResult`: one instance entry removed per touch.
    fn unrecord(&mut self, r: &MoveResult, ids: &[u32]) {
        *self.pending.entry(r.kind).or_default() -= r.count;
        let list = self.pending_insts.entry(r.kind).or_default();
        for i in ids {
            if let Some(k) = list.iter().position(|x| x == i) {
                list.remove(k);
            }
        }
    }

    /// `acceptPendingMoves`.
    fn accept_pending(&mut self) {
        for (m, n) in self.pending.drain() {
            *self.committed.entry(m).or_default() += n;
        }
        for (m, insts) in self.pending_insts.drain() {
            self.committed_insts.entry(m).or_default().extend(insts);
        }
    }

    /// `hasMoves(type, inst)`.
    fn has_moves(&self, m: Move, inst: u32) -> bool {
        self.committed_insts.get(&m).is_some_and(|s| s.contains(&inst)) || self.pending_insts.get(&m).is_some_and(|l| l.contains(&inst))
    }

    /// `hasBlockingBufferRemovalMove`: the first reason, in the reference's order.
    fn blocking_buffer_removal(&self, inst: u32) -> Option<&'static str> {
        [
            (Move::SwapPins, "its pins have been swapped"),
            (Move::Clone, "it has been cloned"),
            (Move::SplitLoad, "it was from split load buffering"),
            (Move::Buffer, "it was from rebuffering"),
            (Move::SizeUp, "it has been resized"),
        ]
        .into_iter()
        .find(|(m, _)| self.has_moves(*m, inst))
        .map(|(_, why)| why)
    }
}

/// `SetupLegacyBase::EndpointRepairState`.
struct EndpointState {
    end: String,
    end_slack: f32,
    worst_slack: f32,
    worst_vertex: Option<String>,
    prev_end_slack: f32,
    prev_worst_slack: f32,
    pass: i64,
    decreasing_slack_passes: i64,
    force_single_repair: bool,
    journal_open: bool,
}

/// What the repair printed: the report lines (the table and the summary), and every line in order
/// with the debug lines `set_debug_level` asked for between them.
#[derive(Debug, Clone, Default)]
pub struct Outcome {
    pub lines: Vec<String>,
    pub trace: Vec<String>,
    /// Lines the reference prints in the preamble, right after RSZ-0099 (the move tracker's
    /// capture): the caller splices them there.
    pub preamble: Vec<String>,
    /// SizeUp moves kept.
    pub resized: i64,
    /// Buffers removed (UnbufferMove).
    pub removed: i64,
    /// Buffers inserted (BufferMove).
    pub inserted: i64,
    /// The timer's levels when the call ended (see [`crate::repair_timing::Args::sta_levels`]).
    pub levels: BTreeMap<String, i32>,
    /// The reference's error that ended the call (`RSZ-0217`: an unknown phase reached), when one did.
    pub error: Option<String>,
}

struct Repair<'c, 'd> {
    ctx: &'c Ctx<'c>,
    args: &'c Args,
    design: &'d mut dyn SetupDesign,
    timing: Snapshot,
    /// The phase's label with its marker (`LEGACY*`, `LAST_GASP+`) and its move sequence.
    phase: String,
    sequence: Vec<Move>,
    /// The timer's state across the repair ([`snapshot`]).
    timer: Timer<'c>,
    committer: Committer,
    out: Outcome,
    initial_design_area: f64,
    /// `max_area_` (`setMaxUtilization`: the core area times `-max_utilization`): 0 for no limit.
    max_area: f64,
    // MainRepairState
    opto_iteration: i64,
    initial_tns: f32,
    prev_tns: f32,
    num_viols: i64,
    max_end_count: i64,
    end_index: i64,
    fix_rate_threshold: f32,
    prev_termination: bool,
    two_cons_terminations: bool,
    // RepairSetupContext
    min_viol: f32,
    max_viol: f32,
    /// The collector's violating endpoint count as its last `init` found it (the Viol column).
    collector_violating: usize,
    /// `MoveTracker`'s capture, with `RSZ move_tracker` at level 1.
    tracker: Option<move_tracker::Initial>,
    /// What the tracker records at level 2 (`None` below it).
    moves: Option<move_tracker::Moves>,
    /// The collector's `wns_visited_endpoints_` (it is shared by every phase): a TNS phase skips
    /// what a WNS phase worked on.
    wns_visited: BTreeSet<String>,
    /// The collector's `violating_endpoints_` (pin, slack) as `collectViolatingEndpoints` last
    /// found them — `repairsPerPass` reads the first and last.
    collector_ends: Vec<(String, f32)>,
    /// The collector's `violating_startpoints_` as a printed row last collected them (StTNS of a
    /// directional pass reads them with their slacks now).
    collector_starts: Vec<String>,
    /// The collector's `current_endpoint_` (`useWorstEndpoint`, `setToEndpoint`).
    current_endpoint: Option<String>,
    /// Rows name the worst startpoint (`printProgress(.., use_startpoint_metrics)`).
    startpoint_rows: bool,
    /// The slack of the target being repaired (`Target::slack`: the path's, or the focus slack).
    target_slack: f32,
    /// Inside the REROUTE phase (`SetupReroutePolicy`): its own `repairPath`.
    reroute_phase: bool,
    /// `RepairSetupContext::progress_header_printed`: a header has been printed (a legacy phase's
    /// row 0 prints it; a policy without one leaves it to the final report).
    progress_header_printed: bool,
    /// The run starts with `SetupLegacyBase::start` (every policy but GLOBAL_SIZING alone).
    legacy_start: bool,
    /// `RepairSetupContext::progress_header_show_startpoint_metrics`: the layout the last header
    /// printed — a phase that shows the other one prints the header again; the final row follows it.
    progress_header_show_starts: bool,
}

/// What `Resizer::swapPins` did.
#[derive(Debug, Clone, PartialEq)]
pub enum PinSwap {
    /// The pins traded nets.
    Swapped,
    /// A pin has no net: nothing to do, and the move still counts.
    NoNet,
    /// A pin's net is dont_touch: rejected (the first such net, pin 1's first).
    DontTouch(String),
}

/// A buffer removed: the nets either side as they were named before, and the survivor's name now.
#[derive(Debug, Clone, PartialEq)]
pub struct RemovedBuffer {
    pub in_net: String,
    pub out_net: String,
    pub survivor: String,
}

/// The design as setup repair edits it: also `computeDesignArea`, the journal, buffer removal.
pub trait SetupDesign: Design {
    /// `Resizer::computeDesignArea`: over the block's instances, each non-filler master's area
    /// (m², core-autoplaceable masters only).
    fn design_area(&self) -> f64;
    /// `Resizer::area(dbMaster)`: `dbuToMeters(width) × dbuToMeters(height)`, 0 for a master that
    /// is not core autoplaceable.
    fn master_area(&self, cell: &str) -> f64;
    /// `Resizer::coreArea`: `dbuToMeters(core dx) × dbuToMeters(core dy)` (0 without a core).
    fn core_area(&self) -> f64;
    /// `Resizer::design_area_`, the area `overMaxArea` reads: counted by `initDesignArea`, then
    /// moved by each edit (`designAreaIncr`). A design that tracks nothing counts it live.
    fn tracked_design_area(&self) -> f64 {
        self.design_area()
    }
    /// `Resizer::initDesignArea`: the tracked area counted afresh.
    fn init_design_area(&mut self) {}
    fn as_design(&self) -> &dyn Design;
    /// `odb::dbDatabase::beginEco`: a nested journal level.
    fn begin_journal(&mut self) -> Result<(), String>;
    /// `commitEco`: the level merged into its parent, permanent at the outermost.
    fn commit_journal(&mut self) -> Result<(), String>;
    /// `undoEco`: the level's edits undone, the estimator's state with them. Returns whether the
    /// level had any edit (`ecoHasPendingChanges` before the undo).
    fn restore_journal(&mut self) -> Result<bool, String>;
    /// `Resizer::canRemoveBuffer(buffer, honor_dont_touch_fixed = true)`'s database half: neither
    /// the buffer nor its nets dont_touch, the buffer not FIXED, and the net that would be removed
    /// mergeable into the survivor (`canMergeNet`).
    fn can_remove_buffer(&self, inst: &str, in_pin: &str, out_pin: &str) -> bool;
    /// `Resizer::removeBuffer`'s edit: the nets merged, the instance destroyed, the estimator's
    /// cache following the odb callbacks. `Err` when the input is undriven (RSZ-0168).
    fn remove_buffer(&mut self, inst: &str, in_pin: &str, out_pin: &str) -> Result<RemovedBuffer, String>;
    /// `Resizer::swapPins(inst, port1, port2)`: the two pins trade nets, unless either has none or
    /// is on a dont_touch net; the estimator's cache follows (both nets invalid).
    fn swap_pins(&mut self, inst: &str, pin1: &str, pin2: &str) -> Result<PinSwap, String>;
    /// `Resizer::okToBufferNet(driver)`: not a tristate driver; its net exists, is not dont_touch,
    /// not connected by abutment, not special.
    fn ok_to_buffer_net(&self, drvr_pin: &str) -> bool;
    /// `Resizer::dontTouch(pin)`: its instance or its net is dont_touch.
    fn pin_dont_touch(&self, pin: &str) -> bool;
    /// The estimator's invalid nets (`parasitics_invalid_`): what the next `updateParasitics`
    /// re-estimates (`pendingNetCount` is their count).
    fn pending_nets(&self) -> BTreeSet<String>;
    /// The instance's odb id (the slot its `Instance*` addresses).
    fn inst_id(&self, inst: &str) -> u32;
    /// `CloneCandidate::applyClone`: `makeInstance(cell, "clone", parent, loc)` in the driver's
    /// module (odb's name scoped to it, TIMING source, placed and clamped to the core), its
    /// inputs on the driver's input nets — flat, and hierarchical where the driver's pin has one —
    /// in pin order, its output on a new net (`makeNet(parent)`: "net", always uniquified), the
    /// moved loads onto it (`moveLoads`: a load in another module through the hierarchy). Returns
    /// the clone's name.
    fn clone_instance(&mut self, drvr_inst: &str, cell: &str, loc: (i32, i32), moved_loads: &[String]) -> Result<String, String>;
    /// `BufferToInvertersCandidate::apply`'s mutation: the buffer's pins disconnected and the
    /// buffer deleted, then two `inv_cell` inverters made in its module (`makeInstance`, IF_NEEDED
    /// names `<buffer>_inv1`/`_inv2`, each placed at its point of `locs` as `makeInstance` places),
    /// the mid net, the chain and the module nets, the three nets' parasitics invalidated. The
    /// inverters' names; `None` when nothing changed.
    #[allow(clippy::too_many_arguments)]
    fn buffer_to_inverters(&mut self, buffer: &str, in_pin: &str, out_pin: &str, inv_cell: &str, inv_in: &str, inv_out: &str, locs: [(i32, i32); 2]) -> Result<Option<(String, String)>, String>;
    /// `Resizer::insertBufferBeforeLoads(net, loads, cell, loc, base, "net", ALWAYS, diff_nets)`.
    #[allow(clippy::too_many_arguments)]
    fn insert_buffer_before_loads(&mut self, net: Option<&str>, loads: &[String], cell: &str, loc: (i32, i32), reason: &str, loads_on_diff_nets: bool, uniquify: &str) -> Result<crate::design::Repeater, String>;
    /// `EstimateParasitics::makeSteinerTree(root, sinks)` (`resteiner`): none by default.
    fn steiner_points(&self, _root: (i32, i32), _sinks: &[(i32, i32)]) -> Option<crate::buffered_net::Tree> {
        None
    }
    /// The net is SIGNAL and not special (fully_rebuffer's driver filter); every net by default.
    fn net_is_plain_signal(&self, _net: &str) -> bool {
        true
    }
    /// The net is special (`dbNet::isSpecial`); none by default.
    fn net_is_special(&self, _net: &str) -> bool {
        false
    }
    /// Global-route parasitics are in force (a global router alive over the repair).
    fn global_routed(&self) -> bool {
        false
    }
}

/// `Resizer::repairHold` → `RepairHold::repairHold`: the hold buffer, then the passes over the
/// endpoints' hold violations, on the incremental timer — every timer read is a full update of
/// it (the reference's lazy reads, measured: one level-limited delay pass per inserted buffer,
/// with no edit before the full pass that follows it).
pub fn repair_hold(ctx: &Ctx<'_>, hctx: &crate::repair_hold::HoldCtx<'_>, design: &mut dyn SetupDesign, ha: &crate::repair_hold::HoldArgs) -> Result<crate::repair_hold::HoldOutcome, Stop> {
    // Every scene timed (`Sta::slack`, `worstSlack`, `vertexWorstSlackPath` read them all).
    let timer = Timer::new(design, ctx.libs.scene_count(), None)?;
    let initial_area = design.design_area();
    // `setMaxUtilization`: the core area times the fraction; 0 (no limit) without one.
    let max_area = ha.max_utilization.map_or(0.0, |u| design.core_area() * u);
    let mut h = HoldRepair { ctx, hctx, ha, design, timer, out: crate::repair_hold::HoldOutcome::default(), inserted: 0, resized: 0, initial_area, max_buffer_count: 0, design_area: initial_area, max_area, clk_tree_pins: None, ends1: None, end_vertices: (0, Vec::new()) };
    // One graph and one search per scene, edited as the design is: each buffer asks the timer some
    // ten times, and making the graph again cost the whole design every time. The design goes back
    // in the database's order on a stop too.
    h.timer.hold(h.design)?;
    let done = h.run();
    let finished = h.timer.finish(h.design);
    done?;
    finished?;
    h.out.inserted = h.inserted;
    h.out.resized = h.resized;
    Ok(h.out)
}

/// `RepairHold`'s state over one call.
struct HoldRepair<'c, 'd> {
    ctx: &'c Ctx<'c>,
    hctx: &'c crate::repair_hold::HoldCtx<'c>,
    ha: &'c crate::repair_hold::HoldArgs,
    design: &'d mut dyn SetupDesign,
    timer: Timer<'c>,
    out: crate::repair_hold::HoldOutcome,
    /// `inserted_buffer_count_`, `resize_count_`.
    inserted: i64,
    resized: i64,
    initial_area: f64,
    max_buffer_count: i64,
    /// `design_area_`: recomputed by `Resizer::init` (the preamble, every `journalRestore`), else
    /// moved by `designAreaIncr(float)` — each master's area narrowed to `float` and added to the
    /// `double`.
    design_area: f64,
    /// `max_area_`.
    max_area: f64,
    /// `clk_tree_pins_` once `findClockTreePins` has run (`clk_tree_pins_valid_`; reset by `init`).
    clk_tree_pins: Option<BTreeSet<String>>,
    /// Under -path_group, `ends1`: the endpoints the call repairs (fixed at its start).
    ends1: Option<BTreeSet<String>>,
    /// The endpoints ([`endpoints_by_scene`]) and the [`Timer::builds`] they were read at: a
    /// hold buffer goes between a driver and its loads, so it neither is an endpoint nor makes or
    /// unmakes one, and neither does its undo or its resize.
    end_vertices: (u64, Vec<Vec<usize>>),
}

/// A fanout of a driver on a hold path, as `repairEndHold` reads it.
struct HoldFanout {
    pin: String,
    hold_slack: f32,
    /// `Sta::slacks`: `[rf][min/max]`, each from `INF`.
    slacks: [[f32; 2]; 2],
    /// An input (or bidirect) pin, or a top-level port.
    input_or_port: bool,
    /// A top-level output port.
    out_port: bool,
    /// Its liberty port's capacitance, 0 for a port.
    cap: f32,
}

/// The worst hold path to an endpoint, as `repairEndHold` copies it out.
struct HoldPath {
    slack: f32,
    /// `PathExpanded::size()`.
    len: usize,
    /// From `startIndex()` to the end: each pin and whether it is a driver.
    vertices: Vec<(String, bool)>,
    /// Per vertex, whether its pin is in a clock network (`Sta::isClock`).
    clock: Vec<bool>,
    /// The clock tree pins ([`clock_tree_pins`]) on this path's timing, when the repair has not
    /// found them yet and the path holds a clock-network pin.
    tree: Option<BTreeSet<String>>,
}

const MIN: usize = 0;

impl HoldRepair<'_, '_> {
    fn debug(&mut self, group: &str, level: i64, line: String) {
        if self.ctx.debug.get(&("RSZ".to_string(), group.to_string())).is_some_and(|&l| l >= level) {
            self.out.trace.push(format!("[DEBUG RSZ-{group}] {line}"));
        }
    }

    fn report(&mut self, line: String) {
        self.out.report(line);
    }

    fn ds(&self, v: f32) -> String {
        delay_as_string(v, 3, self.ctx.time_scale)
    }

    /// A read of the timer over every scene: the edits so far replayed, then a full update
    /// ([`timed_all`]).
    fn query_all<R>(&mut self, read: impl FnOnce(&[Graph<'_>], &[Search<'_, '_>], &[BTreeSet<usize>]) -> Result<R, Stop>) -> Result<R, Stop> {
        let edits = self.design.take_timer_edits();
        self.timer.trace_at = self.out.trace.len();
        timed_all(self.ctx, self.design.as_design(), &mut self.timer, edits, read)
    }

    /// The endpoints in vertex order with their min and max slacks (`findRequireds`, then
    /// `Sta::slack` of each — over every scene).
    fn hold_ends(&mut self) -> Result<Vec<crate::repair_hold::HoldEnd>, Stop> {
        let ctx = self.ctx;
        self.query_all(|gs, ss, cs| {
            let ends = setup_ends(ctx, gs, ss, cs)?;
            let (g, clocks) = (&gs[0], &cs[0]);
            Ok(ends
                .iter()
                .map(|p| {
                    let v = crate::timing::first_vertex_named(g, &p.pin).expect("an endpoint vertex");
                    // `isClock(pin) && !vertex->hasChecks()` (upstream 28e3110e528): a clock-network
                    // pin that is no timing check's data pin; a register D pin sampling a clock used
                    // as data is a real hold endpoint.
                    let has_checks = g.in_edges[v].iter().any(|&e| matches!(g.edges[e].kind, EdgeKind::Gate { set } if g.arc_set(e, set).role.is_timing_check()));
                    crate::repair_hold::HoldEnd { pin: p.pin.clone(), hold_slack: slack_over_scenes(gs, ss, v, MIN, None), setup_slack: p.slack, clock_tree_end: crate::repair_hold::clock_tree_end(clocks.contains(&v), has_checks) }
                })
                .collect())
        })
    }

    /// `PathGroupFilter::groupEndpointSlacks(min, slack_max)`: the group's hold path ends, one
    /// per endpoint, in the group's order (slack, then pin), each with the group's slack.
    fn group_hold_slacks(&mut self, name: &str, slack_max: f32) -> Result<Vec<(String, f32)>, Stop> {
        let name = crate::path_group::sta_group_name(name).to_string();
        self.query_all(move |gs, ss, _| Ok(ss[0].group_path_ends(&name, MIN, usize::MAX, -INF, slack_max).iter().map(|e| (gs[0].vname(e.vertex), e.slack)).collect()))
    }

    /// `holdSlack(end)` of each endpoint: `Sta::slack(end, min)`, or under -path_group the
    /// group's slack there (`groupSlack`), INF where the group has no path: another group's worse
    /// hold path at the same endpoint is not this repair's to fix.
    fn hold_ends_by_group(&mut self) -> Result<Vec<crate::repair_hold::HoldEnd>, Stop> {
        let mut ends = self.hold_ends()?;
        if let Some(name) = self.ctx.path_group {
            let group: HashMap<String, f32> = self.group_hold_slacks(name, INF)?.into_iter().collect();
            for e in &mut ends {
                e.hold_slack = group.get(&e.pin).copied().unwrap_or(INF);
            }
        }
        Ok(ends)
    }

    /// The endpoints the call repairs (`ends1`) with their `holdSlack`s, in vertex order.
    fn ends1_slacks(&mut self) -> Result<Vec<crate::repair_hold::HoldEnd>, Stop> {
        let mut ends = self.hold_ends_by_group()?;
        if let Some(keep) = &self.ends1 {
            ends.retain(|e| keep.contains(&e.pin));
        }
        Ok(ends)
    }

    /// `Sta::worstSlack(max)` (over every scene).
    fn setup_wns(&mut self) -> Result<f32, Stop> {
        self.worst_setup(|_| Ok(())).map(|(wns, ())| wns)
    }

    /// `Sta::worstSlack(max)` and `Sta::slew(pin, riseFall, scenes, max)` (the largest max slew
    /// over every scene) together.
    fn setup_wns_and_slew(&mut self, pin: &str) -> Result<(f32, f32), Stop> {
        self.worst_setup(|gs| {
            let mut slew = -INF;
            for g in gs {
                let v = crate::timing::first_vertex_named(g, pin).ok_or_else(|| timer_stop(format!("{pin}: not in the timing graph")))?;
                slew = crate::rebuffer::std_max(slew, crate::rebuffer::std_max(g.slew[v][0][MAX], g.slew[v][1][MAX]));
            }
            Ok(slew)
        })
    }

    /// `Sta::worstSlack(max)` ([`worst_slack`] of [`setup_ends`]), and `read` of the same graphs.
    /// The endpoints are kept between reads and no name is made: it is asked three times a buffer,
    /// and the list was a pass over every vertex of every scene each time.
    fn worst_setup<R>(&mut self, read: impl FnOnce(&[Graph<'_>]) -> Result<R, Stop>) -> Result<(f32, R), Stop> {
        let ctx = self.ctx;
        let builds = self.timer.builds.clone();
        let check = self.timer.held_check();
        let (mut at, mut ends) = std::mem::take(&mut self.end_vertices);
        let (wns, r) = self.query_all(|gs, ss, cs| {
            let now = builds.load(std::sync::atomic::Ordering::Relaxed);
            if at != now {
                (at, ends) = (now, endpoints_by_scene(gs, ss)?);
            } else if check && ends != endpoints_by_scene(gs, ss)? {
                return Err(Stop::refused("RSZ-EDIT", "a hold buffer moved an endpoint".into()));
            }
            let wns = crate::repair_timing::worst_of((0..ends[0].len()).map(|i| {
                // the least over the scenes, the earlier scene kept on a tie (`least_over_scenes`)
                let mut slacks = ends.iter().zip(ss).map(|(e, s)| s.wns_slack(e[i], true));
                let first = slacks.next().expect("a scene");
                slacks.fold(first, |w, x| if fuzzy::less(x, w) { x } else { w })
            }));
            if check && wns.to_bits() != worst_slack(&setup_ends(ctx, gs, ss, cs)?).0.to_bits() {
                return Err(Stop::refused("RSZ-EDIT", "the worst slack of the kept endpoints is not the design's".into()));
            }
            Ok((wns, read(gs)?))
        })?;
        self.end_vertices = (at, ends);
        Ok((wns, r))
    }

    /// `printProgress(iteration, force, end)`; the timer is read only when a row prints.
    fn progress(&mut self, iteration: i64, force: bool, end: bool) -> Result<(), Stop> {
        let prints = iteration == 0 || iteration % 10 == 0 || force || end;
        let ends = if prints { self.hold_ends()? } else { Vec::new() };
        // Under -path_group the row reports the group (`groupWorst(min)`: its first end, INF and
        // none without one; the TNS the float sum of `groupEndpointSlacks(min, 0.0)`).
        let group_row = match self.ctx.path_group {
            Some(name) if prints => {
                let all = self.group_hold_slacks(name, INF)?;
                let tns = self.group_hold_slacks(name, 0.0)?.iter().fold(0.0f32, |t, (_, s)| t + s);
                let (wns, at) = all.first().map_or((INF, String::new()), |(p, s)| (*s, p.clone()));
                Some((wns, at, tns))
            }
            _ => None,
        };
        let p = crate::repair_hold::Progress { resized: self.resized, inserted: self.inserted, cloned: 0, initial_area: self.initial_area, design_area: if prints { self.design.design_area() } else { self.initial_area }, group_row };
        crate::repair_hold::print_progress(self.hctx, &ends, &p, iteration, force, end, &mut self.out);
        Ok(())
    }

    /// `Resizer::overMaxArea`: a limit, and `fuzzyGreaterEqual` of the two (`float` arguments).
    fn over_max_area(&self) -> bool {
        self.max_area != 0.0 && {
            let (a, m) = (self.design_area as f32, self.max_area as f32);
            a > m || fuzzy::equal(a, m)
        }
    }

    /// `designAreaIncr(area(master))`.
    fn design_area_incr(&mut self, delta: f64) {
        self.design_area += f64::from(delta as f32);
    }

    /// `logger_->error`: the line, then the call ends (it throws).
    fn error(&mut self, code: &str, msg: &str) {
        self.report(format!("[ERROR {code}] {msg}"));
        self.out.error = Some(format!("{code}: {msg}"));
    }

    /// `RepairHold::repairHold(ends, buffer, …)`.
    fn run(&mut self) -> Result<(), Stop> {
        let buffer = crate::repair_hold::find_hold_buffer(self.hctx, &mut self.out)?.ok_or_else(|| Stop::refused("RSZ-HOLD", "no hold buffer with an area: not modelled".into()))?;
        if self.ctx.path_group.is_some() && self.ctx.libs.scene_count() > 1 {
            return Err(Stop::refused("RSZ-ABSENT", "repair_timing -hold -path_group over several corners: not modelled".into()));
        }
        // `ends1`: under -path_group the endpoints whose group hold slack is under the margin
        // (`groupEndpointSlacks(min, hold_margin)`, then `fuzzyLess(slack, margin)`: the bound is
        // inclusive, the test strict), in vertex order, for the whole call; else every endpoint.
        let mut ends = self.hold_ends_by_group()?;
        if let Some(name) = self.ctx.path_group {
            let hm = self.ha.hold_margin as f32;
            let keep: BTreeSet<String> = self.group_hold_slacks(name, hm)?.into_iter().filter(|(_, s)| fuzzy::less(*s, hm)).map(|(p, _)| p).collect();
            ends.retain(|e| keep.contains(&e.pin));
            self.ends1 = Some(keep);
        }
        let ends = ends;
        // `max_buffer_percent * instanceCount()` (`float`), truncated; at least 100.
        let instances = self.design.as_design().netlist().insts.len();
        self.max_buffer_count = i64::from(((self.ha.max_buffer_percent * instances as f32) as i32).max(100));
        let margin = self.ha.hold_margin;
        let (mut worst, viol) = crate::repair_hold::find_hold_violations(self.hctx, &ends, margin, &mut self.out);
        let mut fails: Vec<String> = viol.iter().map(|&i| ends[i].pin.clone()).collect();
        self.out.violating = fails.len();
        if fails.is_empty() {
            self.report("[INFO RSZ-0033] No hold violations found.".into());
            return Ok(());
        }
        self.report(format!("[INFO RSZ-0046] Found {} endpoints with hold violations.", fails.len()));
        self.progress(0, true, false)?;
        let mut progress = true;
        let mut pass: i64 = 1;
        while f64::from(worst) < margin && progress && !self.over_max_area() && self.inserted <= self.max_buffer_count && pass <= self.ha.max_passes && (self.ha.max_iterations < 0 || pass <= self.ha.max_iterations) {
            if self.ha.verbose || pass == 1 {
                self.progress(pass, false, false)?;
            }
            let wns = self.setup_wns()?;
            self.debug("repair_hold", 1, format!("pass {} hold slack {} setup slack {}", pass, self.ds(worst), self.ds(wns)));
            let before = self.inserted;
            self.repair_hold_pass(&mut fails, &buffer, &mut pass)?;
            self.debug("repair_hold", 1, format!("inserted {}", self.inserted - before));
            let ends = self.ends1_slacks()?;
            let (w, viol) = crate::repair_hold::find_hold_violations(self.hctx, &ends, margin, &mut self.out);
            worst = w;
            fails = viol.iter().map(|&i| ends[i].pin.clone()).collect();
            progress = self.inserted > before;
        }
        self.progress(pass, true, true)?;
        // `fuzzyLess(float, float)`: the margin narrowed to `float` as the call passes it.
        if margin == 0.0 && fuzzy::less(worst, 0.0) {
            self.report("[WARNING RSZ-0066] Unable to repair all hold violations.".into());
        } else if fuzzy::less(worst, margin as f32) {
            self.report("[WARNING RSZ-0064] Unable to repair all hold checks within margin.".into());
        }
        if self.resized > 0 {
            self.report(format!("[INFO RSZ-0132] Resized {} instances.", self.resized));
        }
        if self.inserted > 0 {
            self.report(format!("[INFO RSZ-0032] Inserted {} hold buffers.", self.inserted));
        }
        if self.inserted > self.max_buffer_count {
            self.error("RSZ-0060", "Max buffer count reached.");
        } else if self.over_max_area() {
            self.error("RSZ-0050", "Max utilization reached.");
        }
        Ok(())
    }

    /// `repairHoldPass`: the estimates brought up to date, the failing endpoints sorted by hold
    /// slack (libc++ `std::sort`), each repaired in turn, `pass` counting them.
    fn repair_hold_pass(&mut self, fails: &mut [String], buffer: &str, pass: &mut i64) -> Result<(), Stop> {
        self.design.update_parasitics().map_err(|e| Stop::error("RSZ-EST", e))?;
        let ends = self.hold_ends_by_group()?;
        let slack: HashMap<String, f32> = ends.iter().map(|e| (e.pin.clone(), e.hold_slack)).collect();
        crate::order::libcxx_sort_by(fails, |a, b| slack[a] < slack[b]);
        for end in fails.iter() {
            if self.ha.verbose {
                self.progress(*pass, false, false)?;
            }
            self.repair_end_hold(end, buffer)?;
            *pass += 1;
            if self.inserted > self.max_buffer_count {
                break;
            }
        }
        Ok(())
    }

    /// `vertexWorstSlackPath(end, min)` expanded (`PathExpanded`, from `startIndex`), with the
    /// end's setup slack.
    fn worst_hold_path(&mut self, end: &str) -> Result<Option<(HoldPath, f32)>, Stop> {
        let end = end.to_string();
        let want_tree = self.clk_tree_pins.is_none();
        let group = self.ctx.path_group.map(|n| crate::path_group::sta_group_name(n).to_string());
        self.query_all(move |gs, ss, cs| {
            let Some(v0) = crate::timing::first_vertex_named(&gs[0], &end) else { return Ok(None) };
            // Under -path_group `findWorstSlackPath` is the group's worst end there
            // (`worstGroupEnd`, one scene): the endpoint is here for the group's slack, which its
            // worst hold path need not carry.
            let group_end = group.as_deref().map(|name| ss[0].group_path_ends(name, MIN, usize::MAX, -INF, INF).into_iter().find(|e| e.vertex == v0));
            // `vertexWorstSlackPath(end, min)` over every scene's paths: the fuzzily least, the
            // earlier scene on a tie; the path expanded in its own scene.
            let mut worst = None;
            let mut min_slack = INF;
            match group_end {
                Some(Some(e)) => {
                    min_slack = e.slack;
                    worst = Some((0, e.vertex, ss[0].paths[e.vertex][e.path]));
                }
                // No path of the group at the endpoint: the endpoint's own worst
                // (`vertexWorstSlackPath`, `findWorstSlackPath`'s fallback).
                Some(None) | None => {
                    for (k, (gk, sk)) in gs.iter().zip(ss).enumerate() {
                        let Some(u) = crate::timing::first_vertex_named(gk, &end) else { continue };
                        for p in sk.paths[u].iter().filter(|p| p.tag.mm == MIN) {
                            let slack = p.arrival - p.required;
                            if fuzzy::less(slack, min_slack) {
                                min_slack = slack;
                                worst = Some((k, u, *p));
                            }
                        }
                    }
                }
            }
            let Some((k, v, mut p)) = worst else { return Ok(None) };
            let (g, s) = (&gs[k], &ss[k]);
            let mut chain = vec![v];
            let mut start_from_end = None;
            let mut i = 0;
            while let Some(prev) = p.prev {
                if start_from_end.is_none() {
                    match edge_arc_set(g, prev.edge).map(|a| a.role) {
                        Some(Role::RegClkToQ | Role::LatchEnToQ) => start_from_end = Some(i),
                        Some(Role::LatchDtoQ) => return Err(Stop::refused("RSZ-LATCH", "a hold path through a latch D->Q arc: not modelled".into())),
                        _ => {}
                    }
                }
                p = *s.paths[prev.vertex].iter().find(|q| q.tag == prev.tag).ok_or_else(|| timer_stop(format!("{}: a path's prev path is not at its vertex", g.vname(prev.vertex))))?;
                chain.push(prev.vertex);
                i += 1;
            }
            let n = chain.len();
            let start = n - 1 - start_from_end.unwrap_or(n - 1);
            chain.reverse();
            let vertices = chain[start..].iter().map(|&u| (g.vname(u), g.vertices[u].is_driver)).collect();
            let clock: Vec<bool> = chain[start..].iter().map(|u| cs[k].contains(u)).collect();
            let tree = (want_tree && clock.iter().any(|&c| c)).then(|| clock_tree_pins(g, &cs[k]));
            Ok(Some((HoldPath { slack: min_slack, len: n, vertices, clock, tree }, slack_over_scenes(gs, ss, v0, MAX, None))))
        })
    }

    /// The driver's fanouts through its out edges (`RepairHoldPredicate`: every edge but timing
    /// checks and latch D→Q), with what `repairEndHold` reads of each.
    fn driver_fanouts(&mut self, drvr: &str) -> Result<Vec<HoldFanout>, Stop> {
        let drvr = drvr.to_string();
        let libs = self.ctx.libs;
        self.query_all(move |gs, ss, _| {
            let g = &gs[0];
            let v = crate::timing::first_vertex_named(g, &drvr).ok_or_else(|| timer_stop(format!("{drvr}: not in the timing graph")))?;
            let mut out = Vec::new();
            for &e in &g.out_edges[v] {
                if g.is_check(e) || matches!(edge_arc_set(g, e).map(|a| a.role), Some(Role::LatchDtoQ)) {
                    continue;
                }
                let to = g.edges[e].to;
                let vx = &g.vertices[to];
                let port = vx.lib.is_none();
                let mut slacks = [[INF; 2]; 2];
                for (rf, row) in slacks.iter_mut().enumerate() {
                    for (mm, cell) in row.iter_mut().enumerate() {
                        *cell = slack_over_scenes(gs, ss, to, mm, Some(rf));
                    }
                }
                let cell = vx.cell.as_deref().and_then(|c| libs.link_cell(c));
                let direction = cell.and_then(|c| vx.port().and_then(|pn| c.port(pn))).map(|p| p.direction);
                let input_or_port = port || matches!(direction, Some(vyges_sta::liberty::Direction::Input | vyges_sta::liberty::Direction::Bidirect));
                let out_port = port && !vx.is_driver;
                let cap = match (cell, vx.port()) {
                    (Some(c), Some(pn)) => crate::rebuffer::port_cap(c, pn),
                    _ => 0.0,
                };
                out.push(HoldFanout { pin: g.vname(to), hold_slack: slack_over_scenes(gs, ss, to, MIN, None), slacks, input_or_port, out_port, cap });
            }
            Ok(out)
        })
    }

    /// `RepairHold::isClockTreeDriver`: the pin is on the clock tree proper
    /// ([`clock_tree_pins`], found once per repair, on the first ask).
    /// Asked of a pin off the clock network (`is_clock`) it is false at once; the walk runs at the
    /// first ask of a clock-network pin (`tree`: the path's, taken on its timing — the clock tree
    /// is no data-side insertion's to change), which logs its size (`repair_hold` level 2).
    fn is_clock_tree_driver(&mut self, pin: &str, is_clock: bool, tree: &mut Option<BTreeSet<String>>) -> bool {
        if !is_clock {
            return false;
        }
        if self.clk_tree_pins.is_none() {
            let pins = tree.take().expect("a path with a clock-network pin carries the tree when none is found yet");
            self.debug("repair_hold", 2, format!("found {} clock tree pins", pins.len()));
            self.clk_tree_pins = Some(pins);
        }
        self.clk_tree_pins.as_ref().is_some_and(|t| t.contains(pin))
    }

    /// `repairEndHold`.
    fn repair_end_hold(&mut self, end: &str, buffer: &str) -> Result<(), Stop> {
        let Some((mut path, end_setup)) = self.worst_hold_path(end)? else { return Ok(()) };
        self.debug("repair_hold", 3, format!("repair end {} hold_slack={} setup_slack={}", end, self.ds(path.slack), self.ds(end_setup)));
        if path.len <= 1 {
            return Ok(());
        }
        let (sm, hm) = (self.ha.setup_margin, self.ha.hold_margin);
        // Under -path_group only the group's path at this endpoint decides where a buffer goes
        // and how much delay it must add, until it is met (`group_only`); other failing loads
        // still share the buffer, setup checked.
        let group_only = self.ctx.path_group.is_some();
        let mut group_hold_slack = path.slack;
        for i in 0..path.vertices.len().saturating_sub(1) {
            let (pin, is_driver) = path.vertices[i].clone();
            // `!(group_hold_slack < hold_margin)`: a slack is never NaN.
            if group_only && f64::from(group_hold_slack) >= hm {
                break;
            }
            // `isClockTreeDriver` (upstream 022bcd85d2b): a hold path that starts at a clock source
            // (a clock used as data) runs through clock-tree drivers; only the data side is buffered,
            // so no other sink's clock latency moves.
            if !is_driver || !self.design.ok_to_buffer_net(&pin) || self.is_clock_tree_driver(&pin, path.clock[i], &mut path.tree) {
                continue;
            }
            let mut loads: Vec<String> = Vec::new();
            // mergeInit / mergeInto: the least of the min (hold) slacks AND of the max (setup)
            // slacks — upstream 2045c6ccbc4 merges setup with `std::min` from INF, so the setup
            // guard judges the driver by its TIGHTEST hold-violating load, not its loosest.
            let mut slacks = merge_init();
            let mut loads_have_out_port = false;
            let mut load_cap = 0.0f32;
            for f in self.driver_fanouts(&pin)? {
                if !f.input_or_port {
                    continue;
                }
                if f64::from(f.hold_slack) < hm {
                    let mut fs = f.slacks;
                    if group_only {
                        // The buffer delays both transitions by what the group needs.
                        fs[0][MIN] = group_hold_slack;
                        fs[1][MIN] = group_hold_slack;
                    }
                    merge_into(&fs, &mut slacks);
                    if f.out_port {
                        loads_have_out_port = true;
                    }
                    load_cap += f.cap;
                    loads.push(f.pin);
                }
            }
            let _ = loads_have_out_port;
            if loads.is_empty() {
                continue;
            }
            self.debug("repair_hold", 3, format!(" {} hold_slack={}/{} setup_slack={}/{} fanouts={}", pin, self.ds(slacks[0][MIN]), self.ds(slacks[1][MIN]), self.ds(slacks[0][MAX]), self.ds(slacks[1][MAX]), loads.len()));
            // `bufferDelays(buffer, load, cmdScene(), max)`: the first scene's arcs.
            let cell = self.ctx.libs.scene_cell(0, buffer).ok_or_else(|| Stop::error("RSZ-HOLD", format!("{buffer}: not a liberty cell")))?;
            let (_, out) = cell.buffer_ports().ok_or_else(|| Stop::error("RSZ-HOLD", format!("{buffer}: not a buffer")))?;
            let (bd, _) = crate::rebuffer::gate_delays(cell, &out.name, load_cap, self.hctx.tgt_slews);
            // In `double`: `float` slacks less the `double` margins.
            let s = |rf: usize, mm: usize| f64::from(slacks[rf][mm]);
            let fits = self.ha.allow_setup_violations
                || (s(0, MAX) - sm > -(s(0, MIN) - hm) && s(1, MAX) - sm > -(s(1, MIN) - hm) && (s(0, MAX) - sm) > f64::from(bd[0]) && (s(1, MAX) - sm) > f64::from(bd[1]));
            if !fits {
                continue;
            }
            let path_load = path.vertices[i + 1].0.clone();
            let d = self.design.as_design();
            let (lx, ly) = d.pin_location(&path_load);
            let (dx, dy) = d.pin_location(&pin);
            let loc = ((dx + lx) / 2, (dy + ly) / 2);
            self.design.begin_journal().map_err(|e| Stop::error("RSZ-JOURNAL", e))?;
            let (setup_before, slew_before) = self.setup_wns_and_slew(&pin)?;
            let (buffers, resizes) = self.make_hold_delay(&pin, &loads, buffer, loc)?;
            let (setup_after, slew_after) = self.setup_wns_and_slew(&pin)?;
            let slew_factor: f32 = if slew_before > 0.0 { slew_after / slew_before } else { 1.0 };
            if f64::from(slew_factor) > 1.20 || (!self.ha.allow_setup_violations && fuzzy::less(setup_after, setup_before) && f64::from(setup_after) < sm) {
                // `journalRestore`: undone; the estimates and the timer brought up to date (the
                // next read updates the timer).
                // `init()` first: the design area recomputed.
                self.design_area = self.design.design_area();
                if self.design.restore_journal().map_err(|e| Stop::error("RSZ-JOURNAL", e))? {
                    self.design.update_parasitics().map_err(|e| Stop::error("RSZ-EST", e))?;
                }
            } else {
                // `journalEnd`.
                self.design.update_parasitics().map_err(|e| Stop::error("RSZ-EST", e))?;
                self.design.commit_journal().map_err(|e| Stop::error("RSZ-JOURNAL", e))?;
                self.inserted += buffers;
                self.resized += resizes;
                if let Some(name) = self.ctx.path_group {
                    // `holdSlack(end_vertex)`: the group's slack there, INF without a path.
                    group_hold_slack = self.group_hold_slacks(name, INF)?.into_iter().find(|(p, _)| p == end).map_or(INF, |(_, s)| s);
                }
            }
        }
        Ok(())
    }

    /// `makeHoldDelay`: a buffer before the loads (not dont_touch, in pin-id order) on the
    /// driver's net, named `hold<n>`; the estimates; a resize to the target slew when its output
    /// fails `checkMaxSlewCap`. Returns the buffers and resizes made.
    fn make_hold_delay(&mut self, drvr: &str, loads: &[String], buffer: &str, loc: (i32, i32)) -> Result<(i64, i64), Stop> {
        let info = self.design.net_info();
        let mut set: Vec<String> = loads.iter().filter(|l| !self.design.pin_dont_touch(l)).cloned().collect();
        set.sort_by_key(|p| info.pin_id.get(p).copied().unwrap_or(u64::MAX));
        set.dedup();
        if set.is_empty() {
            return Ok((0, 0));
        }
        let net = listed_net_name(self.design.as_design(), drvr);
        let r = self.design.insert_buffer_before_loads(net.as_deref(), &set, buffer, loc, "hold", false, "ALWAYS").map_err(|_| Stop::error("RSZ-3009", format!("insert_buffer failed on drvr_pin '{drvr}'.")))?;
        // `insertBufferPostProcess`: the design area grows by the buffer.
        let a = self.design.master_area(buffer);
        self.design_area_incr(a);
        self.debug("repair_hold", 3, format!(" insert {}", r.inst));
        self.design.update_parasitics().map_err(|e| Stop::error("RSZ-EST", e))?;
        let mut resizes = 0;
        if !self.check_max_slew_cap(&r.output)? {
            let before = self.design.as_design().netlist().insts.iter().map(|i| &**i).find(|(n, _)| n == &r.inst).map(|(_, c)| c.clone());
            if resize_to_target_slew(self.ctx, self.design, &r, buffer)? {
                // `replaceCell`: the old master's area out, the new one's in.
                let after = self.design.as_design().netlist().insts.iter().map(|i| &**i).find(|(n, _)| n == &r.inst).map(|(_, c)| c.clone());
                if let (Some(old), Some(new)) = (before, after) {
                    let (ao, an) = (self.design.master_area(&old), self.design.master_area(&new));
                    self.design_area_incr(-ao);
                    self.design_area_incr(an);
                }
                self.design.update_parasitics().map_err(|e| Stop::error("RSZ-EST", e))?;
                resizes = 1;
            }
        }
        Ok((1, resizes))
    }

    /// `checkMaxSlewCap(drvr)`: the capacitance check, then the slew check, then the loads'
    /// slews — each `slack / limit` (`float`) at least 0.2, the first two only when a limit exists.
    fn check_max_slew_cap(&mut self, drvr: &str) -> Result<bool, Stop> {
        let ctx = self.ctx;
        let edits = self.design.take_timer_edits();
        self.timer.trace_at = self.out.trace.len();
        // the design's own tables, read in place: a copy of them was the whole design per buffer
        let d = self.design.as_design();
        let info = d.net_info();
        let parasitics: Vec<&HashMap<String, vyges_sta::graph::NetParasitics>> = (0..self.timer.inc.len()).map(|k| d.parasitics(k)).collect();
        // `checkMaxSlewCap`: `checkCapacitance` / `checkSlew` over `scenes()`, in scene 0's vertices.
        timed_all(ctx, d, &mut self.timer, edits, |gs, ss, cs| {
            let (g, clocks) = (&gs[0], &cs[0]);
            let v = crate::timing::first_vertex_named(g, drvr).ok_or_else(|| timer_stop(format!("{drvr}: not in the timing graph")))?;
            let sc = crate::timing::Scenes::new(gs);
            const RATIO: f32 = 0.2;
            let (_, limit, slack, _, corner) = crate::timing::check_capacitance(&sc, v, &parasitics, clocks, ctx.limits);
            if corner.is_some() && slack / limit < RATIO {
                return Ok(false);
            }
            if let Some(c) = crate::timing::check_slew(&sc, v, ctx.limits, clocks) {
                if c.slack / c.limit < RATIO {
                    return Ok(false);
                }
            }
            // `checkLoadSlews`: `check_clks = haveClkSlewLimits()`, the loads' clocks from the search.
            let l = crate::timing::check_load_slews(&sc, info, v, ctx.limits, clocks, 0.0, Some(ss));
            Ok(l.slack / l.limit >= RATIO)
        })
    }
}

/// `Resizer::resizeToTargetSlew(buffer output)` under placement parasitics: the new net's
/// parasitic ensured, its load at the target-slew corner, `findTargetCell`, a swap if it differs.
/// Returns whether it swapped.
fn resize_to_target_slew(ctx: &Ctx<'_>, design: &mut dyn SetupDesign, r: &crate::design::Repeater, cell: &str) -> Result<bool, Stop> {
    design.ensure_wire_parasitic(&r.out_net).map_err(|e| Stop::error("RSZ-EST", e))?;
    let d = design.as_design();
    let k = ctx.sizing.tgt_scene;
    let load_cap = {
        let graph = crate::repair_design::timer_graph(ctx.libs, k, d.netlist(), ctx.env, ctx.master_pins)?;
        let v = (0..graph.vertices.len()).position(|x| graph.vname_is(x, &r.output)).ok_or_else(|| Stop::error("RSZ-INSERT", format!("{}: not in the timing graph", r.output)))?;
        graph.load_cap(v, d.parasitics(k))
    };
    if load_cap > 0.0 {
        let target = ctx.sizing.find_target_cell(cell, load_cap, false)?;
        if target != cell {
            design.swap_master(&r.inst, &target).map_err(|e| Stop::error("RSZ-REPLACE", e))?;
            return Ok(true);
        }
    }
    Ok(false)
}

/// `Optimizer::run` for the LEGACY phase: the phase, then the final report.
impl<'c, 'd> Repair<'c, 'd> {
    /// `Resizer::overMaxArea`: a limit, and `fuzzyGreaterEqual` of the tracked area and the limit
    /// (`float` arguments).
    fn over_max_area(&self) -> bool {
        over_max_area(self.design.tracked_design_area(), self.max_area)
    }

    /// `Resizer::recountDesignAreaAfterUndo`: under a limit, the tracked area counted afresh
    /// (`init` counted it before the undo).
    fn recount_design_area_after_undo(&mut self) {
        if self.max_area != 0.0 {
            self.design.init_design_area();
        }
    }

    /// `RepairSetupContext` over the design: the timer, the first timing, the area and TNS before
    /// any move.
    fn new(ctx: &'c Ctx<'c>, design: &'d mut dyn SetupDesign, args: &'c Args) -> Result<Repair<'c, 'd>, Stop> {
        let timer = Timer::new(design, ctx.libs.scene_count(), args.sta_levels.as_ref())?;
        Self::on_timer(ctx, design, args, timer)
    }

    /// [`Repair::new`] with one graph and one search per scene from the first timing on, edited as
    /// the design is ([`Timer::hold`]); `f` on it; then the timer is done with.
    fn held<R>(ctx: &'c Ctx<'c>, design: &'d mut dyn SetupDesign, args: &'c Args, f: impl FnOnce(&mut Self) -> Result<R, Stop>) -> Result<(Outcome, R), Stop> {
        let mut timer = Timer::new(design, ctx.libs.scene_count(), args.sta_levels.as_ref())?;
        timer.hold(design)?;
        let mut r = Self::on_timer(ctx, design, args, timer)?;
        let done = f(&mut r);
        crate::stage("held:work");
        // the design goes back in the database's order on a stop too; the stop is what is reported
        let finished = r.timer.finish(r.design);
        crate::stage("held:finish");
        let out = done?;
        finished?;
        r.out.levels = r.timer.inc[0].levels.iter().map(|(k, v)| (k.to_string(), *v)).collect();
        crate::stage("held:levels");
        Ok((r.out, out))
    }

    fn on_timer(ctx: &'c Ctx<'c>, design: &'d mut dyn SetupDesign, args: &'c Args, mut timer: Timer<'c>) -> Result<Repair<'c, 'd>, Stop> {
        let timing = match snapshot(ctx, design.as_design(), &[], &mut timer, TimerEdits::default()) {
            Ok(t) => t,
            Err(e) => {
                if timer.holding {
                    let _ = timer.finish(design);
                }
                return Err(e);
            }
        };
        // RepairSetupContext: the area and TNS before any move.
        let initial_design_area = design.design_area();
        // `Resizer::init`: `initDesignArea`.
        design.init_design_area();
        let initial_tns = timing.tns();
        Ok(Repair {
            ctx,
            args,
            design,
            timing,
            phase: format!("LEGACY{}", PHASE_MARKERS[0]),
            sequence: ctx.sequence.to_vec(),
            timer,
            committer: Committer::default(),
            out: Outcome::default(),
            initial_design_area,
            max_area: 0.0,
            opto_iteration: 0,
            initial_tns,
            prev_tns: initial_tns,
            num_viols: 0,
            max_end_count: 0,
            end_index: 0,
            fix_rate_threshold: INC_FIX_RATE_THRESHOLD,
            prev_termination: false,
            two_cons_terminations: false,
            min_viol: 0.0,
            max_viol: 0.0,
            collector_violating: 0,
            tracker: None,
            moves: None,
            wns_visited: BTreeSet::new(),
            collector_ends: Vec::new(),
            collector_starts: Vec::new(),
            current_endpoint: None,
            startpoint_rows: false,
            target_slack: 0.0,
            reroute_phase: false,
            // Only a policy alone that has no legacy start (GLOBAL_SIZING) runs without the legacy
            // preamble.
            progress_header_show_starts: false,
            progress_header_printed: false,
            legacy_start: !matches!(args.phases.as_deref().map(crate::repair_timing::phase_plan), Some(crate::repair_timing::PhasePlan::GlobalSizing | crate::repair_timing::PhasePlan::ParallelEval)),
        })
    }
}

pub fn repair_setup(ctx: &Ctx<'_>, design: &mut dyn SetupDesign, args: &Args) -> Result<Outcome, Stop> {
    // `parse_max_util` then `setMaxUtilization`, before the repair. Only PARALLEL_EVAL alone reads
    // the limit here; LEGACY and the other policies stop on it in ways not modelled.
    let max_area = match args.max_utilization.as_deref() {
        None => 0.0,
        Some(v) => {
            let u: f64 = v.parse().map_err(|_| Stop::error("RSZ-0004", "-max_utilization must be between 0 and 100%.".into()))?;
            if !(0.0..=100.0).contains(&u) {
                return Err(Stop::error("RSZ-0004", "-max_utilization must be between 0 and 100%.".into()));
            }
            let pe_alone = matches!(args.phases.as_deref().map(crate::repair_timing::phase_plan), Some(crate::repair_timing::PhasePlan::ParallelEval));
            if !pe_alone {
                return Err(Stop::refused("RSZ-ABSENT", "repair_timing -max_utilization outside PARALLEL_EVAL alone: not modelled".into()));
            }
            design.core_area() * (u / 100.0)
        }
    };
    let mut r = Repair::new(ctx, design, args)?;
    r.max_area = max_area;
    // one graph and one search per scene, edited in place from step to step: made again at every step, they
    // were most of the time on a large design
    r.timer.hold(r.design)?;
    let ran = repair_phases(&mut r, ctx, args);
    // the design goes back in the database's order on a stop too; the stop is what is reported
    let finished = r.timer.finish(r.design);
    ran?;
    finished?;
    // RSZ-0051's count: every resize, VT swaps and up-match sizes too.
    r.out.resized = r.committer.committed(Move::SizeUp) + r.committer.committed(Move::SizeDownFanout) + r.committer.committed(Move::SizeUpMatch) + r.committer.committed(Move::VtSwap);
    r.out.removed = r.committer.committed(Move::Unbuffer);
    r.out.inserted = r.committer.committed(Move::Buffer);
    r.out.levels = r.timer.inc[0].levels.iter().map(|(k, v)| (k.to_string(), *v)).collect();
    Ok(r.out)
}

/// `Optimizer::run` on a timed design: the trackers, each phase, the final report.
fn repair_phases<'c>(r: &mut Repair<'c, '_>, ctx: &'c Ctx<'c>, args: &'c Args) -> Result<(), Stop> {
    // `SetupLegacyBase::start`: with the move tracker on, `captureInitialSlackDistribution` (and
    // `captureOriginalEndpointSlack`, read only by the level-2 profiles) after RSZ-0099.
    // A policy alone with no legacy start captures nothing here (GLOBAL_SIZING never does: "No
    // initial slack data captured").
    if r.tracker_level() >= 1 {
        if r.legacy_start {
            r.capture_initial_slack_distribution(true)?;
        } else {
            r.tracker = Some(move_tracker::Initial::default());
            if r.tracker_level() >= 2 {
                r.moves = Some(move_tracker::Moves::default());
            }
        }
    }
    // `prepareForPhasePipeline`: the collector's violating endpoints (the Viol column until a
    // phase collects again) and the endpoints a phase may repair.
    let preamble_ends = collect_violating(&r.timing.ends, ctx.margin);
    r.collector_violating = preamble_ends.len();
    r.collector_ends = preamble_ends.iter().map(|p| (p.pin.clone(), p.slack)).collect();
    // `RepairTargetCollector::init` → `setToEndpoint(0)`: the worst violating endpoint.
    r.current_endpoint = preamble_ends.first().map(|p| p.pin.clone());
    r.max_end_count = ((r.collector_violating as f64 * args.repair_tns_end_percent) as i64).max(1);
    // `Optimizer::run`: each phase in turn, its rows and debug lines marked by its index.
    for (i, name) in crate::repair_timing::phase_names(args.phases.as_deref()).iter().enumerate() {
        let Some(&marker) = PHASE_MARKERS.get(i) else {
            return Err(Stop::refused("RSZ-ABSENT", "more than 8 phases: not modelled".into()));
        };
        // Under a path group only LEGACY, LAST_GASP and CRIT_VT_SWAP (`findGroupFanout`) read the
        // group as the reference's do, through the collector alone; each other policy reads the
        // timer's own worst and total slacks in places.
        if ctx.path_group.is_some() && !matches!(name.as_str(), "LEGACY" | "LAST_GASP" | "CRIT_VT_SWAP" | "CAPTURE_VT_SWAP" | "PARALLEL_EVAL") {
            return Err(Stop::refused("RSZ-ABSENT", format!("repair_timing -path_group with the {name} phase: not modelled")));
        }
        // `makePolicyForPhase`: a name it does not know errors as the loop reaches it — after the
        // phases before it ran — and the call ends there, without the final report.
        if !crate::repair_timing::is_phase_name(name) {
            r.report(crate::repair_timing::unknown_phase_line(name));
            r.out.error = Some(format!("RSZ-0217: unknown phase {name}"));
            break;
        }
        match name.as_str() {
            "LEGACY" => {
                r.phase = format!("LEGACY{marker}");
                r.sequence = ctx.sequence.to_vec();
                r.iterate()?;
            }
            // `SetupReroutePolicy`: the LEGACY loop with RerouteMove alone and its own `repairPath`.
            "REROUTE" => {
                r.phase = format!("REROUTE{marker}");
                r.sequence = vec![Move::Reroute];
                r.reroute_phase = true;
                r.iterate()?;
                r.reroute_phase = false;
            }
            "WNS" | "WNS_PATH" => r.wns_phase(marker)?,
            "GLOBAL_SIZING" => r.global_sizing_policy()?,
            "TNS" => r.tns_phase(marker)?,
            "ENDPOINT_FANIN" => r.directional_phase(marker, false)?,
            "STARTPOINT_FANOUT" => r.directional_phase(marker, true)?,
            "LAST_GASP" => {
                if !args.skip_last_gasp {
                    r.last_gasp(marker)?;
                    r.print_tracker_phase_summary("LAST_GASP Phase Endpoint Profiler")?;
                }
            }
            // `SetupCritVtSwapPolicy`: nothing to do when skipped or with one VT category.
            "CRIT_VT_SWAP" => r.crit_vt_swap_phase(false)?,
            // OpenROAD #12230: the same policy, capture registers only.
            "CAPTURE_VT_SWAP" => r.crit_vt_swap_phase(true)?,
            "PARALLEL_EVAL" => r.parallel_eval_policy(marker)?,
            other => return Err(Stop::refused("RSZ-ABSENT", format!("repair_timing -phases: {other} is not modelled"))),
        }
    }
    if r.out.error.is_none() {
        r.finalize_and_report()?;
    }
    // A diagnostic: the timer as the call left it — incremental — every pin's max slack per
    // transition in fs (the least over the scenes), as the capture's `post-1.slacks` holds the
    // reference's (`VYGES_RSZ_POST_SLACKS=<file>`).
    if let Ok(path) = std::env::var("VYGES_RSZ_POST_SLACKS") {
        let edits = r.design.take_timer_edits();
        let text = timed_all(ctx, r.design.as_design(), &mut r.timer, edits, |gs, ss, _| {
            let mut out = String::new();
            for (v, _) in gs[0].vertices.iter().enumerate() {
                let mut slack = [vyges_sta::search::INF_SLACK; 2];
                for (k, s) in ss.iter().enumerate() {
                    let vk = if k == 0 { Some(v) } else { crate::timing::first_vertex_named(&gs[k], &gs[0].vname(v)) };
                    let Some(vk) = vk else { continue };
                    for (rf, sl) in slack.iter_mut().enumerate() {
                        *sl = sl.min(s.slack_of(vk, MAX, Some(rf)));
                    }
                }
                out.push_str(&format!("{} {:.6} {:.6}\n", gs[0].vname(v), f64::from(slack[0]) * 1e15, f64::from(slack[1]) * 1e15));
            }
            Ok(out)
        })?;
        let _ = std::fs::write(path, text);
    }
    Ok(())
}

impl Repair<'_, '_> {
    fn report(&mut self, line: String) {
        self.out.trace.push(line.clone());
        #[cfg(feature = "cli")]
        crate::live::line(&line);
        self.out.lines.push(line);
    }

    /// The group's `set_debug_level`, 0 when not set.
    fn debug_level(&self, group: &str) -> i64 {
        self.ctx.debug.get(&("RSZ".to_string(), group.to_string())).copied().unwrap_or(0)
    }

    /// `debugPrint(logger, RSZ, group, level, …)`: traced when the group's level reaches it.
    fn debug(&mut self, group: &str, level: i64, line: String) {
        if self.ctx.debug.get(&("RSZ".to_string(), group.to_string())).is_some_and(|&l| l >= level) {
            self.out.trace.push(format!("[DEBUG RSZ-{group}] {line}"));
        }
    }

    fn ds(&self, v: f32, digits: usize) -> String {
        delay_as_string(v, digits, self.ctx.time_scale)
    }

    /// The timer brought up to date with the edits, the parasitics left as estimated (between two
    /// moves of one pass). Witness: re-estimating here moves a removed buffer's estimated slew by
    /// one ulp on the directional phases' second pass.
    /// The pass's ranked paths re-read on the timer as it is now ([`restage`]): the same pins and
    /// tags, their values and probes the timer's. A path that lost a pin to an earlier move in the
    /// pass is refused.
    fn restage_views(&mut self, views: &[PathView]) -> Result<Vec<PathView>, Stop> {
        let edits = self.design.take_timer_edits();
        self.timer.trace_at = self.out.trace.len();
        let ctx = self.ctx;
        let design = self.design.as_design();
        timed_all(ctx, design, &mut self.timer, edits, |gs, ss, cs| {
            let mut out = Vec::with_capacity(views.len());
            for v in views {
                let ideal: BTreeSet<usize> = gs[v.scene].ideal_clock.iter().copied().collect();
                let r = restage(ctx, gs, ss, cs, design, v, &ideal).map_err(|why| Stop::refused("RSZ-ABSENT", format!("a target's path after an earlier move in the pass: {why}, not modelled")))?;
                out.push(r);
            }
            Ok(out)
        })
    }

    fn retime_without_estimate(&mut self) -> Result<(), Stop> {
        let edits = self.design.take_timer_edits();
        self.timer.trace_at = self.out.trace.len();
        self.timing = snapshot(self.ctx, self.design.as_design(), &[], &mut self.timer, edits)?;
        Ok(())
    }

    /// The timer again over the design (`updateParasitics`, `findRequireds`), with the worst path
    /// of `want` ready.
    fn retime(&mut self, want: &[String]) -> Result<(), Stop> {
        // `updateParasitics` under a resistance-aware router: `updateDirtyRoutes` runs first and its
        // `updateSlacks` asks the timer for each routed net's slack — a timer update on the edits
        // so far with the parasitics as they stand (invalid nets marked, none estimated); then
        // the estimates, `delaysInvalidFromFanin`, and the timer again.
        if self.design.route_slacks_wanted() {
            let slacks = self.mid_update_net_slacks()?;
            self.design.set_route_slacks(slacks);
        }
        self.design.update_parasitics().map_err(timer_stop)?;
        let edits = self.design.take_timer_edits();
        self.timer.trace_at = self.out.trace.len();
        self.timing = snapshot(self.ctx, self.design.as_design(), want, &mut self.timer, edits)?;
        Ok(())
    }

    /// `Sta::slack(net, max)` of every net, on the timer updated with the edits so far and the
    /// parasitics as they stand: the fuzzily least max slack over the net's load pins, the least
    /// over the scenes; INF unconstrained.
    fn mid_update_net_slacks(&mut self) -> Result<HashMap<String, f32>, Stop> {
        let edits = self.design.take_timer_edits();
        self.timer.trace_at = self.out.trace.len();
        timed_all(self.ctx, self.design.as_design(), &mut self.timer, edits, |gs, ss, _| {
            let mut out: HashMap<String, f32> = HashMap::new();
            for k in 0..gs.len() {
                let g = &gs[k];
                let names: Vec<String> = (0..g.vertices.len()).map(|v| g.vname(v)).collect();
                let index: HashMap<&str, usize> = names.iter().enumerate().map(|(i, n)| (n.as_str(), i)).collect();
                for n in &g.netlist.nets {
                    let loads: Vec<usize> = n.pins.iter().filter_map(|c| index.get(g.netlist.pin_name(c).as_str()).copied()).filter(|&v| !g.vertices[v].is_driver).collect();
                    let s = ss[k].net_slack(&loads);
                    out.entry(n.name.clone()).and_modify(|x| if fuzzy::less(s, *x) { *x = s }).or_insert(s);
                }
            }
            Ok(out)
        })
    }

    /// `SetupLegacyPolicy::iterate`.
    fn iterate(&mut self) -> Result<(), Stop> {
        self.trk_capture_pre_phase_slack()?;
        let violating_ends = self.initialize_main_repair()?;
        if !violating_ends.is_empty() {
            self.run_main_repair_loop(&violating_ends)?;
        }
        // `phaseEndpointProfilerTitle`: SetupReroutePolicy names its own.
        self.print_tracker_phase_summary(if self.reroute_phase { "REROUTE Phase Endpoint Profiler" } else { "LEGACY Phase Endpoint Profiler" })?;
        Ok(())
    }

    /// `SetupWnsPolicy::iterate` (WNS / WNS_PATH): the move sequence rebuilt, `repairSetupWns`
    /// over the worst path with its violators sorted by load delay, the phase's tracker summary.
    fn wns_phase(&mut self, marker: char) -> Result<(), Stop> {
        if self.ctx.libs.scene_count() > 1 {
            return Err(Stop::refused("RSZ-ABSENT", "repair_timing -phases WNS over several corners: not modelled".into()));
        }
        self.phase = format!("WNS{marker}");
        self.sequence = self.ctx.sequence.to_vec();
        self.trk_capture_pre_phase_slack()?;
        self.repair_setup_wns()?;
        self.print_tracker_phase_summary("WNS_PATH Phase Endpoint Profiler")?;
        Ok(())
    }

    /// `SetupWnsPolicy::repairSetupWns`: follow the design's worst endpoint, one pass at a time —
    /// a pass collects the worst path's violators and repairs the first it can; a pass that is not
    /// better (WNS, else endpoint slack or TNS) is kept within the endpoint's decreasing-slack limit
    /// (6, grown by 5 to 25 while passes succeed), then the journal is restored and the moves it
    /// made are rejected for the endpoint. Each endpoint is repaired at most `-max_passes` times.
    fn repair_setup_wns(&mut self) -> Result<(), Stop> {
        const MAX_NO_PROGRESS: i64 = 4;
        const INITIAL_DECREASING_SLACK_MAX_PASSES: i64 = 6;
        const PASS_LIMIT_INCREMENT: i64 = 5;
        const MAX_ADAPTIVE_LIMIT: i64 = 25;
        let phase = self.phase.clone();
        let margin = self.ctx.margin;
        let mut overall_no_progress = 0i64;
        let mut rejected: HashMap<String, Vec<Move>> = HashMap::new();
        let mut pass_counts: HashMap<String, i64> = HashMap::new();
        let mut visited_this_round: BTreeSet<String> = BTreeSet::new();
        let mut decreasing_endpoints: BTreeSet<String> = BTreeSet::new();
        let mut decreasing_counts: HashMap<String, i64> = HashMap::new();
        let mut pass_limits: HashMap<String, i64> = HashMap::new();
        let mut any_improvement = false;
        let mut total_decreasing = 0i64;
        let mut fix_rate_threshold = INC_FIX_RATE_THRESHOLD;
        let (mut target_end_slack, mut target_worst_slack, mut target_tns) = (0.0f32, 0.0f32, 0.0f32);
        let (_, worst) = self.timing.worst();
        let Some(mut current) = worst else {
            self.debug("repair_setup", 1, format!("{phase} Phase: No worst endpoint found"));
            return Ok(());
        };
        self.debug("repair_setup", 1, format!("{phase} Phase: Focusing on worst slack path..."));
        self.print_progress(self.opto_iteration, false)?;
        self.wns_visited.insert(current.clone());
        self.current_endpoint = Some(current.clone());
        pass_limits.insert(current.clone(), INITIAL_DECREASING_SLACK_MAX_PASSES);
        decreasing_counts.insert(current.clone(), 0);
        self.trk_set_current_endpoint(&current)?;
        loop {
            let (worst_slack, worst) = self.timing.worst();
            let Some(worst_pin) = worst else { break };
            if visited_this_round.contains(&worst_pin) {
                if !any_improvement {
                    break;
                }
                visited_this_round.clear();
                any_improvement = false;
                continue;
            }
            let mut should_switch = false;
            if visited_this_round.contains(&current) {
                should_switch = true;
            } else if current != worst_pin {
                let limit = pass_limits.entry(current.clone()).or_insert(0);
                if *limit == 0 {
                    *limit = INITIAL_DECREASING_SLACK_MAX_PASSES;
                }
                let limit = *limit;
                if *decreasing_counts.entry(current.clone()).or_insert(0) >= limit {
                    should_switch = true;
                }
            }
            if should_switch && current != worst_pin {
                current = worst_pin.clone();
                self.current_endpoint = Some(current.clone());
                self.wns_visited.insert(worst_pin.clone());
                rejected.clear();
                self.trk_set_current_endpoint(&worst_pin)?;
                pass_limits.entry(worst_pin.clone()).or_insert(INITIAL_DECREASING_SLACK_MAX_PASSES);
                decreasing_counts.entry(worst_pin.clone()).or_insert(0);
            }
            let end = current.clone();
            pass_counts.entry(end.clone()).or_insert(0);
            if pass_counts.len() as i64 > self.max_end_count {
                self.debug("repair_setup", 1, format!("{phase} Phase: Hit maximum endpoint repairs of {}", self.max_end_count));
                break;
            }
            if pass_counts[&end] >= self.args.max_passes {
                self.debug("repair_setup", 1, format!("{phase} Phase: WNS endpoint {end} exceeded pass limit {}, exiting", self.args.max_passes));
                break;
            }
            // `fuzzyGreaterEqual`: not fuzzily less. (No run has WNS fuzzily equal to the margin:
            // its mutant to a strict `>` survives.)
            if !fuzzy::less(worst_slack, margin) {
                let line = format!("{phase} Phase: WNS {} meets slack margin {}, done", self.ds(worst_slack, 3), self.ds(margin, 3));
                self.debug("repair_setup", 1, line);
                self.print_progress(self.opto_iteration, true)?;
                break;
            }
            let label = format!("WNS_PATH{}", phase.chars().last().unwrap_or('*'));
            if self.terminate_progress_with(&label, &mut fix_rate_threshold, 0, 1) {
                overall_no_progress += 1;
                if overall_no_progress >= MAX_NO_PROGRESS {
                    self.debug("repair_setup", 1, format!("{phase} Phase: No TNS progress for {overall_no_progress} cycles, exiting"));
                    break;
                }
            }
            if self.opto_iteration % OPTO_SMALL_INTERVAL == 0 {
                overall_no_progress = 0;
            }
            let (prev_end_slack, prev_worst_slack, prev_tns) = if total_decreasing == 0 {
                let p = (self.timing.slack(&current), worst_slack, self.timing.tns());
                self.begin_journal()?;
                p
            } else {
                (target_end_slack, target_worst_slack, target_tns)
            };
            self.opto_iteration += 1;
            if self.args.verbose || self.opto_iteration % PRINT_INTERVAL == 0 {
                self.print_progress(self.opto_iteration, false)?;
            }
            let Some(view) = self.focus_view(&current)? else { break };
            let pins = self.collect_violators(&current, &view)?;
            let (changed, chosen) = self.repair_pins(Some(&view), &pins, &rejected, self.args.max_repairs_per_pass, total_decreasing > 0)?;
            if !changed {
                if total_decreasing > 0 {
                    total_decreasing = 0;
                    for d in &decreasing_endpoints {
                        decreasing_counts.insert(d.clone(), 0);
                    }
                    decreasing_endpoints.clear();
                    self.restore_journal(std::slice::from_ref(&current))?;
                } else {
                    self.commit_journal()?;
                }
                *pass_counts.get_mut(&end).expect("inserted") += 1;
                visited_this_round.insert(end);
                continue;
            }
            // `updateParasitics`, `findRequireds`.
            self.retime(std::slice::from_ref(&current))?;
            let end_slack = self.timing.slack(&current);
            let (new_wns, _) = self.timing.worst();
            let new_tns = self.timing.tns();
            let better = fuzzy::greater(new_wns, prev_worst_slack) || (fuzzy::equal(new_wns, prev_worst_slack) && (fuzzy::greater(end_slack, prev_end_slack) || fuzzy::greater(new_tns, prev_tns)));
            *pass_counts.get_mut(&end).expect("inserted") += 1;
            if better {
                any_improvement = true;
                total_decreasing = 0;
                for d in &decreasing_endpoints {
                    decreasing_counts.insert(d.clone(), 0);
                }
                decreasing_endpoints.clear();
                let successful = pass_counts[&end] - *decreasing_counts.entry(end.clone()).or_insert(0);
                let mut limit = *pass_limits.entry(end.clone()).or_insert(0);
                if limit == 0 {
                    limit = INITIAL_DECREASING_SLACK_MAX_PASSES;
                }
                if pass_counts[&end] >= limit && successful > limit / 2 && limit < MAX_ADAPTIVE_LIMIT {
                    *pass_limits.get_mut(&end).expect("inserted") += PASS_LIMIT_INCREMENT;
                }
                self.commit_journal()?;
            } else {
                if total_decreasing == 0 {
                    (target_end_slack, target_worst_slack, target_tns) = (prev_end_slack, prev_worst_slack, prev_tns);
                }
                total_decreasing += 1;
                decreasing_endpoints.insert(end.clone());
                *decreasing_counts.entry(end.clone()).or_insert(0) += 1;
                let limit = pass_limits.entry(end.clone()).or_insert(0);
                if *limit == 0 {
                    *limit = INITIAL_DECREASING_SLACK_MAX_PASSES;
                }
                let limit = *limit;
                if decreasing_counts[&end] > limit {
                    total_decreasing = 0;
                    for d in &decreasing_endpoints {
                        decreasing_counts.insert(d.clone(), 0);
                    }
                    decreasing_endpoints.clear();
                    visited_this_round.insert(end.clone());
                    self.restore_journal(std::slice::from_ref(&current))?;
                    for (pin, kind) in chosen {
                        let r = rejected.entry(pin).or_default();
                        if !r.contains(&kind) {
                            r.push(kind);
                        }
                    }
                }
            }
        }
        self.print_progress(self.opto_iteration, true)?;
        let (wns, _) = self.timing.worst();
        let tns = self.timing.tns();
        let line = format!("{phase} Phase complete. WNS: {}, TNS: {}", self.ds(wns, 3), self.ds(tns, 1));
        self.debug("repair_setup", 1, line);
        Ok(())
    }

    /// `SetupTnsPolicy::iterate`: the move sequence rebuilt, `repairSetupTns` over every
    /// violating endpoint but the worst, the phase's tracker summary.
    fn tns_phase(&mut self, marker: char) -> Result<(), Stop> {
        if self.ctx.libs.scene_count() > 1 {
            return Err(Stop::refused("RSZ-ABSENT", "repair_timing -phases TNS over several corners: not modelled".into()));
        }
        self.phase = format!("TNS{marker}");
        self.sequence = self.ctx.sequence.to_vec();
        self.trk_capture_pre_phase_slack()?;
        self.repair_setup_tns()?;
        self.print_tracker_phase_summary("TNS Phase Endpoint Profiler")?;
        Ok(())
    }

    /// `SetupTnsPolicy::repairSetupTns`: the violating endpoints in the collector's order from the
    /// SECOND (the worst is WNS's), each not yet met and not worked on by a WNS phase, for up to
    /// `-max_passes` passes under its own journal — a better pass (WNS, else the endpoint's slack)
    /// is committed and a new journal opened; past the decreasing-slack limit the journal is
    /// restored and the pass's moves rejected for the endpoint. A row after each endpoint when
    /// verbose, after the first, and every tenth.
    fn repair_setup_tns(&mut self) -> Result<(), Stop> {
        const INITIAL_DECREASING_SLACK_MAX_PASSES: i64 = 6;
        const PASS_LIMIT_INCREMENT: i64 = 5;
        const MAX_ADAPTIVE_LIMIT: i64 = 25;
        let phase = self.phase.clone();
        let margin = self.ctx.margin;
        self.debug("repair_setup", 1, format!("{phase} Phase: Focusing on all violating endpoints..."));
        self.print_progress(self.opto_iteration, false)?;
        let (mut prev_global_wns, _) = self.timing.worst();
        // `collectViolatingEndpoints`.
        let violating_ends = collect_violating(&self.timing.ends, margin);
        self.collector_violating = violating_ends.len();
        self.collector_ends = violating_ends.iter().map(|p| (p.pin.clone(), p.slack)).collect();
        if violating_ends.is_empty() {
            self.debug("repair_setup", 1, format!("{phase} Phase: No violating endpoints, exiting"));
            return Ok(());
        }
        self.debug("repair_setup", 1, format!("{phase} Phase: Processing {} violating endpoints (skipping worst endpoint)", violating_ends.len()));
        let mut pass_limits: HashMap<String, i64> = HashMap::new();
        for (endpoint_index, ve) in violating_ends.iter().enumerate().skip(1) {
            if endpoint_index as i64 >= self.max_end_count {
                self.debug("repair_setup", 1, format!("{phase} Phase: Hit maximum endpoint repairs of {}", self.max_end_count));
                break;
            }
            let end = ve.pin.clone();
            // `setToEndpoint`.
            self.current_endpoint = Some(end.clone());
            let mut endpoint_slack = self.timing.slack(&end);
            if !fuzzy::less(endpoint_slack, margin) || self.wns_visited.contains(&end) {
                continue;
            }
            self.trk_set_current_endpoint(&end)?;
            let line = format!("{phase} Phase: Working on endpoint {end} (index {endpoint_index}), slack = {}", self.ds(endpoint_slack, 3));
            self.debug("repair_setup", 1, line);
            let mut rejected: HashMap<String, Vec<Move>> = HashMap::new();
            let mut current_limit = *pass_limits.entry(end.clone()).or_insert(INITIAL_DECREASING_SLACK_MAX_PASSES);
            let mut pass = 1i64;
            let mut decreasing = 0i64;
            let mut successful = 0i64;
            let mut force_single = false;
            let mut prev_endpoint_slack = endpoint_slack;
            self.begin_journal()?;
            let mut journal_open = true;
            while pass <= self.args.max_passes {
                let Some(view) = self.focus_view(&end)? else { break };
                let pins = self.collect_violators(&end, &view)?;
                let (changed, chosen) = self.repair_pins(Some(&view), &pins, &rejected, self.args.max_repairs_per_pass, force_single)?;
                if !changed {
                    if decreasing > current_limit {
                        self.restore_journal(std::slice::from_ref(&end))?;
                    } else {
                        self.commit_journal()?;
                    }
                    journal_open = false;
                    break;
                }
                self.retime(std::slice::from_ref(&end))?;
                endpoint_slack = self.timing.slack(&end);
                let (global_wns, _) = self.timing.worst();
                let better = fuzzy::greater(global_wns, prev_global_wns) || (fuzzy::equal(global_wns, prev_global_wns) && fuzzy::greater(endpoint_slack, prev_endpoint_slack));
                if better {
                    prev_global_wns = global_wns;
                    if !fuzzy::less(endpoint_slack, margin) {
                        self.commit_journal()?;
                        journal_open = false;
                        break;
                    }
                    prev_endpoint_slack = endpoint_slack;
                    decreasing = 0;
                    force_single = false;
                    successful += 1;
                    if pass >= current_limit && successful > current_limit / 2 && current_limit < MAX_ADAPTIVE_LIMIT {
                        let l = pass_limits.get_mut(&end).expect("inserted");
                        *l += PASS_LIMIT_INCREMENT;
                        current_limit = *l;
                    }
                    self.commit_journal()?;
                    self.begin_journal()?;
                } else {
                    force_single = true;
                    decreasing += 1;
                    if decreasing > current_limit {
                        self.restore_journal(std::slice::from_ref(&end))?;
                        journal_open = false;
                        for (pin, kind) in chosen {
                            let r = rejected.entry(pin).or_default();
                            if !r.contains(&kind) {
                                r.push(kind);
                            }
                        }
                        break;
                    }
                }
                pass += 1;
            }
            if journal_open {
                self.commit_journal()?;
            }
            self.opto_iteration += 1;
            if self.args.verbose || endpoint_index == 1 || self.opto_iteration % PRINT_INTERVAL == 0 {
                self.print_progress(self.opto_iteration, false)?;
            }
        }
        self.print_progress(self.opto_iteration, true)?;
        let (wns, _) = self.timing.worst();
        let tns = self.timing.tns();
        let line = format!("{phase} Phase complete. WNS: {}, TNS: {}", self.ds(wns, 3), self.ds(tns, 1));
        self.debug("repair_setup", 1, line);
        Ok(())
    }

    /// `SetupDirectionalPolicy::iterate` (ENDPOINT_FANIN, or STARTPOINT_FANOUT with
    /// `use_starts`): the move sequence rebuilt, `repairSetupDirectional`, the phase's tracker
    /// summary.
    fn directional_phase(&mut self, marker: char, use_starts: bool) -> Result<(), Stop> {
        if self.ctx.libs.scene_count() > 1 {
            return Err(Stop::refused("RSZ-ABSENT", "repair_timing -phases ENDPOINT_FANIN / STARTPOINT_FANOUT over several corners: not modelled".into()));
        }
        let name = if use_starts { "STARTPOINT_FANOUT" } else { "ENDPOINT_FANIN" };
        self.phase = format!("{name}{marker}");
        self.sequence = self.ctx.sequence.to_vec();
        self.startpoint_rows = use_starts;
        self.trk_capture_pre_phase_slack()?;
        let r = self.repair_setup_directional(use_starts);
        self.startpoint_rows = false;
        r?;
        self.print_tracker_phase_summary(if use_starts { "STARTPOINT_FANOUT Phase Startpoint Profiler" } else { "ENDPOINT_FANIN Phase Endpoint Profiler" })?;
        Ok(())
    }

    /// `SetupDirectionalPolicy::repairSetupDirectional`: each violating point (endpoints, or
    /// startpoints) in the collector's order, refined over three thresholds — the point's slack
    /// plus 20%, 50%, 100% of its magnitude — each pass under a journal: the cone's pins worse than
    /// the threshold (fanin of an endpoint, fanout of a startpoint) sorted by load delay, repaired
    /// up to their count per pass; kept when better (WNS, else the point's slack or the focused
    /// TNS with neither TNS worse), else restored and its moves rejected for the point.
    fn repair_setup_directional(&mut self, use_starts: bool) -> Result<(), Stop> {
        // (The first threshold's mutant to 50% survives: both collect the same cone pins here.)
        const MARGIN_PERCENTAGES: [f32; 3] = [0.20, 0.50, 1.00];
        const DIMINISHING_RETURNS: f32 = 1e-11;
        let phase = self.phase.clone();
        let margin = self.ctx.margin;
        let (point_type, point_cap) = if use_starts { ("startpoint", "Startpoint") } else { ("endpoint", "Endpoint") };
        self.debug("repair_setup", 1, format!("{phase} Phase: Iterative threshold refinement..."));
        // `collectViolatingPoints`.
        let points: Vec<String> = if use_starts {
            let starts = collect_violating(&self.timing.starts, margin);
            self.collector_starts = starts.iter().map(|p| p.pin.clone()).collect();
            self.collector_starts.clone()
        } else {
            let ends = collect_violating(&self.timing.ends, margin);
            self.collector_violating = ends.len();
            self.collector_ends = ends.iter().map(|p| (p.pin.clone(), p.slack)).collect();
            ends.iter().map(|p| p.pin.clone()).collect()
        };
        if points.is_empty() {
            self.debug("repair_setup", 1, format!("{phase} Phase: No violating {point_type}s, exiting"));
            return Ok(());
        }
        // ENDPOINT_FANIN accepts a journal on the startpoints' TNS too: collected here, whatever
        // the progress row shows; then the row.
        if !use_starts {
            self.collector_starts = collect_violating(&self.timing.starts, margin).iter().map(|p| p.pin.clone()).collect();
        }
        self.print_progress(self.opto_iteration, false)?;
        self.debug("repair_setup", 1, format!("{phase} Phase: Processing {} violating {point_type}s", points.len()));
        let mut processed = 0i64;
        for (point_index, point) in points.iter().enumerate() {
            if point_index as i64 >= self.max_end_count {
                self.debug("repair_setup", 1, format!("{phase} Phase: Hit maximum point repairs of {}", self.max_end_count));
                break;
            }
            if !use_starts {
                self.current_endpoint = Some(point.clone());
            }
            let mut point_slack = self.point_slack(point, use_starts);
            if !fuzzy::less(point_slack, margin) {
                self.debug("repair_setup", 2, format!("{phase} Phase: {point_cap} {point} (index {point_index}) already meets timing, skipping"));
                continue;
            }
            let line = format!("{phase} Phase: Processing {point_type} {point} (index {point_index}), slack = {}", self.ds(point_slack, 3));
            self.debug("repair_setup", 1, line);
            let mut rejected: HashMap<String, Vec<Move>> = HashMap::new();
            self.trk_set_current_endpoint(point)?;
            let mut pass_count = 0i64;
            let mut prev_point_slack = point_slack;
            for pct in MARGIN_PERCENTAGES {
                if pass_count >= self.args.max_passes {
                    self.debug("repair_setup", 1, format!("{phase} Phase: {point_cap} {point} reached pass limit {}, moving to next {point_type}", self.args.max_passes));
                    break;
                }
                point_slack = self.point_slack(point, use_starts);
                if !fuzzy::less(point_slack, margin) {
                    self.debug("repair_setup", 1, format!("{phase} Phase: {point_cap} {point} now meets timing, moving to next {point_type}"));
                    break;
                }
                let threshold = point_slack + point_slack.abs() * pct;
                let (prev_wns, _) = self.timing.worst();
                let prev_end_tns = self.timing.tns();
                let prev_start_tns = self.collector_start_tns();
                self.begin_journal()?;
                pass_count += 1;
                self.opto_iteration += 1;
                if self.args.verbose || self.opto_iteration % PRINT_INTERVAL == 0 {
                    self.print_progress(self.opto_iteration, false)?;
                }
                let pins = self.directional_violators(use_starts, point, threshold)?;
                let n = pins.len() as i64;
                let (changed, chosen) = self.repair_pins(None, &pins, &rejected, n, false)?;
                if !changed {
                    self.commit_journal()?;
                    continue;
                }
                self.retime(&[])?;
                let new_point_slack = self.point_slack(point, use_starts);
                let (new_wns, _) = self.timing.worst();
                let new_end_tns = self.timing.tns();
                let new_start_tns = self.collector_start_tns();
                let end_tns_improved = fuzzy::greater(new_end_tns, prev_end_tns);
                let start_tns_improved = fuzzy::greater(new_start_tns, prev_start_tns);
                let both_ok = (end_tns_improved || fuzzy::equal(new_end_tns, prev_end_tns)) && (start_tns_improved || fuzzy::equal(new_start_tns, prev_start_tns));
                let focused = if use_starts { start_tns_improved } else { end_tns_improved };
                let better = fuzzy::greater(new_wns, prev_wns) || (fuzzy::equal(new_wns, prev_wns) && (fuzzy::greater(new_point_slack, prev_point_slack) || focused) && both_ok);
                let improvement = new_point_slack - prev_point_slack;
                let line = format!(
                    "{phase} Phase: Threshold {pass_count}/3: {point_type} slack {} -> {} (imp: {}), WNS {} -> {}, TNS {} -> {}, StTNS {} -> {}{}",
                    self.ds(prev_point_slack, 3),
                    self.ds(new_point_slack, 3),
                    self.ds(improvement, 3),
                    self.ds(prev_wns, 3),
                    self.ds(new_wns, 3),
                    self.ds(prev_end_tns, 1),
                    self.ds(new_end_tns, 1),
                    self.ds(prev_start_tns, 1),
                    self.ds(new_start_tns, 1),
                    if better { " [ACCEPT]" } else { " [REJECT]" }
                );
                self.debug("repair_setup", 1, line);
                if better {
                    self.commit_journal()?;
                    prev_point_slack = new_point_slack;
                    if improvement < DIMINISHING_RETURNS {
                        let line = format!("{phase} Phase: Improvement {} < {} (diminishing returns), moving to next {point_type}", self.ds(improvement, 3), self.ds(DIMINISHING_RETURNS, 3));
                        self.debug("repair_setup", 1, line);
                        break;
                    }
                } else {
                    self.restore_journal(&[])?;
                    for (pin, kind) in chosen {
                        let r = rejected.entry(pin).or_default();
                        if !r.contains(&kind) {
                            r.push(kind);
                        }
                    }
                }
            }
            processed += 1;
        }
        self.print_progress(self.opto_iteration, true)?;
        let (wns, _) = self.timing.worst();
        let tns = self.timing.tns();
        let line = format!("{phase} Phase complete. {point_cap}s processed: {processed}, WNS: {}, TNS: {}", self.ds(wns, 3), self.ds(tns, 1));
        self.debug("repair_setup", 1, line);
        Ok(())
    }

    /// `Sta::slack(point vertex, max)`: an endpoint's, or a startpoint's (its load vertex).
    fn point_slack(&self, point: &str, use_starts: bool) -> f32 {
        if use_starts {
            self.timing.starts.iter().find(|p| p.pin == point).map_or(INF, |p| p.slack)
        } else {
            self.timing.slack(point)
        }
    }

    /// `getOverallStartpointTns(false)`: over every startpoint the collector cached (walk order),
    /// their slacks now, the negative ones summed in `float` — [`startpoint_tns`]. Every reader
    /// here comes after a `collectViolatingStartpoints`, so the cache is never empty when read.
    fn collector_start_tns(&self) -> f32 {
        startpoint_tns(&self.timing.starts)
    }

    /// `collectViolatorsByDirectionalTraversal`: an endpoint's fanin cone (`traverseFaninCone`
    /// from its vertex, in-edges newest first, breadth first: each driver pin not on a clock
    /// network nor a top port, kept when its RISE slack is under the threshold — the cone not
    /// followed past a register or a pin at or above it), or a startpoint's fanout cone
    /// (`collectViolatorsByFanoutTraversal`: the startpoint itself, then each instance reached by
    /// an input pin, its output pins under the threshold); then by load delay.
    fn directional_violators(&mut self, use_starts: bool, point: &str, threshold: f32) -> Result<Vec<String>, Stop> {
        self.design.update_parasitics().map_err(timer_stop)?;
        let edits = self.design.take_timer_edits();
        let ctx = self.ctx;
        let design = self.design.as_design();
        let pins: Vec<String> = timed_all(ctx, design, &mut self.timer, edits, |gs, ss, cs| {
            let (g, s, clocks) = (&gs[0], &ss[0], &cs[0]);
            let vx = |v: usize| &g.vertices[v];
            let port_dir = |v: usize| {
                let x = vx(v);
                match (x.cell.as_deref(), x.port()) {
                    (Some(c), Some(p)) => g.libs[x.lib.unwrap_or(0)].cells.get(c).and_then(|c| c.port(p)).map(|p| p.direction),
                    _ => None,
                }
            };
            let is_output = |v: usize| matches!(port_dir(v), Some(vyges_sta::liberty::Direction::Output));
            let is_input = |v: usize| matches!(port_dir(v), Some(vyges_sta::liberty::Direction::Input));
            let top_port = |v: usize| vx(v).lib.is_none();
            let rise_slack = |v: usize| s.slack_of(v, MAX, Some(vyges_sta::liberty::RISE));
            let is_register = |v: usize| vx(v).cell.as_deref().and_then(|c| ctx.libs.link_cell(c)).is_some_and(|c| !c.sequentials.is_empty() || c.has_seq_bank);
            // The instance's pins (its master's signal terminals, in order) as vertices.
            let inst_pins = |v: usize| -> Vec<usize> {
                let vyges_sta::netlist::Conn::Inst(k, _) = &vx(v).conn else { return Vec::new() };
                let inst = &g.netlist.insts[*k];
                ctx.master_pins.get(&inst.1).map_or(Vec::new(), |ports| {
                    ports.iter().filter_map(|p| {
                        let name = g.netlist.pin_name(&vyges_sta::netlist::Conn::Inst(*k, p.clone()));
                        (0..g.vertices.len()).position(|x| g.vname(x) == name && (g.vertices[x].is_driver || !(0..g.vertices.len()).any(|y| g.vname(y) == name && g.vertices[y].is_driver)))
                    }).collect()
                })
            };
            let Some(pv) = (0..g.vertices.len()).position(|x| g.vname(x) == point && (use_starts == g.vertices[x].is_driver || (0..g.vertices.len()).filter(|&y| g.vname(y) == point).count() == 1)) else {
                return Ok(Vec::new());
            };
            let mut found: Vec<usize> = Vec::new();
            let mut visited: BTreeSet<usize> = BTreeSet::new();
            let mut queue: std::collections::VecDeque<usize> = std::collections::VecDeque::new();
            queue.push_back(pv);
            visited.insert(pv);
            if use_starts {
                // The startpoint itself (a register output), unless it is a top-level input port:
                // a port has no liberty driver to repair, so only its fanout is collected
                // (upstream f31077f4ab; before it the port was collected too, and counted in the
                // pass budget).
                if collects_startpoint(top_port(pv), rise_slack(pv), threshold) {
                    found.push(pv);
                }
                while let Some(v) = queue.pop_front() {
                    for &e in g.out_edges[v].iter().rev() {
                        let to = g.edges[e].to;
                        if visited.contains(&to) {
                            continue;
                        }
                        visited.insert(to);
                        if top_port(to) && !vx(to).is_driver {
                            continue;
                        }
                        if is_input(to) {
                            for out in inst_pins(to).into_iter().filter(|&p| is_output(p)) {
                                if rise_slack(out) < threshold && !found.contains(&out) {
                                    found.push(out);
                                }
                                if !visited.contains(&out) {
                                    queue.push_back(out);
                                    visited.insert(out);
                                }
                            }
                        }
                    }
                }
            } else {
                while let Some(v) = queue.pop_front() {
                    for &e in g.in_edges[v].iter().rev() {
                        let from = g.edges[e].from;
                        if visited.contains(&from) || clocks.contains(&from) {
                            continue;
                        }
                        visited.insert(from);
                        if top_port(from) || !is_output(from) {
                            continue;
                        }
                        if rise_slack(from) >= threshold {
                            continue;
                        }
                        found.push(from);
                        if is_register(from) {
                            continue;
                        }
                        for inp in inst_pins(from).into_iter().filter(|&p| is_input(p)) {
                            if !visited.contains(&inp) {
                                queue.push_back(inp);
                                visited.insert(inp);
                            }
                        }
                    }
                }
            }
            Ok(found.into_iter().map(|v| g.vname(v)).collect())
        })?;
        let mut data = self.violator_data(&pins)?;
        crate::order::libcxx_sort_by(&mut data, |a, b| a.1 > b.1 || (a.1 == b.1 && a.2 < b.2) || (a.1 == b.1 && a.2 == b.2 && a.0 < b.0));
        Ok(data.into_iter().map(|d| d.0).collect())
    }

    /// `vertexWorstSlackPath(current endpoint)`, timed now.
    fn focus_view(&mut self, end: &str) -> Result<Option<PathView>, Stop> {
        if !self.timing.paths.contains_key(end) {
            let edits = self.design.take_timer_edits();
            self.timer.trace_at = self.out.trace.len();
            self.timing = snapshot(self.ctx, self.design.as_design(), &[end.to_string()], &mut self.timer, edits)?;
        }
        Ok(self.timing.paths.get(end).cloned())
    }

    /// `RepairTargetCollector::collectViolators(1, -1, SORT_BY_LOAD_DELAY)` with the current
    /// endpoint set: the worst path's output pins from its start (no top-level port, no clock
    /// pin) — none when the path's slack is positive — sorted by load delay (greater first), then
    /// local TNS (smaller first), then name.
    fn collect_violators(&mut self, end: &str, view: &PathView) -> Result<Vec<String>, Stop> {
        if self.timing.slack(end) > 0.0 {
            return Ok(Vec::new());
        }
        // From the path's start: the pins before it are its clock path (`isClock`). ⚠️ No run has
        // a driver on its clock path (each clock port drives the registers directly): the mutant
        // scanning from 0 survives.
        let mut pins: BTreeSet<String> = view.stages.iter().skip(view.start).filter(|s| s.is_driver && !s.top_port).map(|s| s.pin.clone()).collect();
        // `visitLatchFaninSegments` → `collectExpandedPathDriverPins`: each latch D fanin path's
        // drivers from its start (no top-level port, no clock pin).
        for seg in &view.latch_segments {
            pins.extend(seg.stages.iter().skip(seg.start).filter(|s| s.is_driver && !s.top_port).map(|s| s.pin.clone()));
        }
        let pins: Vec<String> = pins.into_iter().collect();
        let mut data = self.violator_data(&pins)?;
        crate::order::libcxx_sort_by(&mut data, |a, b| a.1 > b.1 || (a.1 == b.1 && a.2 < b.2) || (a.1 == b.1 && a.2 == b.2 && a.0 < b.0));
        Ok(data.into_iter().map(|d| d.0).collect())
    }

    /// `updatePinData` for each pin: `(pin, load delay, local TNS)` — the effort delays'
    /// (`getEffortDelays`, `-INF` with no arc) and `getLocalPinTns` (the fanout loads' negative
    /// slacks summed in `float`, out-edges newest first, output pins skipped).
    fn violator_data(&mut self, pins: &[String]) -> Result<Vec<(String, f32, f32)>, Stop> {
        self.design.update_parasitics().map_err(timer_stop)?;
        let edits = self.design.take_timer_edits();
        let ctx = self.ctx;
        let design = self.design.as_design();
        timed_all(ctx, design, &mut self.timer, edits, |gs, ss, _| {
            let (g, s) = (&gs[0], &ss[0]);
            let mut out = Vec::with_capacity(pins.len());
            for pin in pins {
                let Some(dv) = vertex_at(g, pin, true) else { continue };
                let load = effort_delays(g, s, dv).map_or(-INF, |(l, _)| l);
                let mut tns = 0.0f32;
                for &e in g.out_edges[dv].iter().rev() {
                    let to = g.edges[e].to;
                    let tx = &g.vertices[to];
                    let output = match (tx.cell.as_deref(), tx.port()) {
                        (Some(c), Some(p)) => g.libs[tx.lib.unwrap_or(0)].cells.get(c).and_then(|c| c.port(p)).is_some_and(|p| matches!(p.direction, vyges_sta::liberty::Direction::Output)),
                        // A top-level output port.
                        _ => !tx.is_driver,
                    };
                    if output {
                        continue;
                    }
                    let slack = s.slack_of(to, MAX, None);
                    if slack < 0.0 {
                        tns += slack;
                    }
                }
                out.push((pin.clone(), load, tns));
            }
            Ok(out)
        })
    }

    /// `SetupLegacyBase::repairPins(pins, focus_path, rejected, chosen, force_single_repair)`: each
    /// pin's target on the focus path (a driver from its start, not a top-level port), its rejected
    /// moves skipped, until a repair; the moves accepted.
    fn repair_pins(&mut self, focus: Option<&PathView>, pins: &[String], rejected: &HashMap<String, Vec<Move>>, max_repairs_per_pass: i64, force_single: bool) -> Result<(bool, Vec<(String, Move)>), Stop> {
        let mut chosen = Vec::new();
        if pins.is_empty() {
            return Ok((false, chosen));
        }
        let repairs_per_pass = if force_single { 1 } else { self.repairs_per_pass(max_repairs_per_pass) };
        let mut changed = 0i64;
        let mut timing_stale = false;
        // `focus_slack`: the collector's current endpoint's.
        self.target_slack = self.current_endpoint.as_deref().map_or(0.0, |e| self.timing.sta_slack(e));
        // The focus path's vertex (its endpoint), to look the path up again after a refresh.
        let focus_end = focus.and_then(|v| v.stages.last()).map(|s| s.pin.clone());
        // `focus_path` once looked up again (none found: null, so the pin's own target).
        let mut refreshed: Option<Option<PathView>> = None;
        for pin in pins {
            if changed >= repairs_per_pass {
                break;
            }
            // After an accepted move the targets' paths are stale: `updateParasitics`,
            // `findRequireds`, and the focus path found again from its endpoint
            // (`findWorstSlackPath`, so in the group under -path_group) — upstream 8627cb2e37,
            // 77b020d681, 86825ab08b. Before them the next target read the timer with the
            // parasitics as they were, and the focus path as found before the first move.
            if timing_stale {
                match &focus_end {
                    Some(end) => {
                        self.retime(std::slice::from_ref(end))?;
                        refreshed = Some(self.timing.paths.get(end).cloned());
                    }
                    None => self.retime(&[])?,
                }
                timing_stale = false;
            }
            // `makePinTargetOnPath` on the focus path, else on the pin's own worst path
            // (`makePinTarget`: `vertexWorstSlackPath` at its driver vertex).
            let own;
            let current = match &refreshed {
                Some(r) => r.as_ref(),
                None => focus,
            };
            let view = match current {
                Some(v) => v,
                None => {
                    let Some(v) = self.focus_view(pin)? else { continue };
                    own = v;
                    &own
                }
            };
            // `visitPathSegments`: the main path first, then each latch D fanin path.
            let found = std::iter::once(view).chain(view.latch_segments.iter()).find_map(|seg| (seg.start..seg.stages.len()).find(|&i| seg.stages[i].pin == *pin && seg.stages[i].is_driver).map(|i| (seg, i)));
            let Some((seg, index)) = found else { continue };
            if seg.stages[index].top_port {
                continue;
            }
            let focus_slack = self.target_slack;
            self.trk_violator(pin, focus_slack, focus_slack)?;
            let rej = rejected.get(pin).cloned().unwrap_or_default();
            let changed_before = changed;
            if let Some(kind) = self.try_repair_target(seg, index, &mut changed, repairs_per_pass, &rej)? {
                chosen.push((pin.clone(), kind));
            }
            timing_stale = changed != changed_before;
        }
        Ok((changed > 0, chosen))
    }

    /// `RepairTargetCollector::repairsPerPass(max)`: one, plus `max − 1` scaled by where the
    /// current endpoint's slack sits between the collector's least and worst violation (rounded,
    /// clamped to `[1, max]`; 0 for a max of 0 or less — upstream 92dc2f20db2).
    fn repairs_per_pass(&self, max_repairs_per_pass: i64) -> i64 {
        if max_repairs_per_pass <= 0 {
            return 0;
        }
        let (mut min_viol, mut max_viol) = (-INF, 0.0f32);
        if let (Some(first), Some(last)) = (self.collector_ends.first(), self.collector_ends.last()) {
            min_viol = -last.1;
            max_viol = -first.1;
        }
        let path_slack = self.current_endpoint.as_deref().map_or(0.0, |e| self.timing.slack(e));
        interpolated_repairs(max_repairs_per_pass, path_slack, min_viol, max_viol)
    }

    /// `RSZ move_tracker`'s debug level (0: off).
    fn tracker_level(&self) -> i64 {
        self.ctx.debug.get(&("RSZ".to_string(), move_tracker::GROUP.to_string())).copied().unwrap_or(0)
    }

    /// A line the tracker logs: the command's output, and the trace.
    fn tracker_line(&mut self, line: String) {
        self.report(line);
    }

    /// `MoveCommitter::printTrackerPhaseSummary("<PHASE> Phase Summary", profiler_title, true)`.
    fn print_tracker_phase_summary(&mut self, profiler_title: &str) -> Result<(), Stop> {
        let phase = profiler_title.split(" Phase ").next().unwrap_or_default();
        self.trk_phase_summary(&format!("{phase} Phase Summary"), Some(profiler_title))
    }

    /// `MoveTracker::captureInitialSlackDistribution`: its two lines go to the preamble.
    /// `to_preamble`: the legacy start's capture (spliced after RSZ-0099); else a policy's own
    /// start, in the report where it runs.
    fn capture_initial_slack_distribution(&mut self, to_preamble: bool) -> Result<(), Stop> {
        let view = self.tracker_view()?;
        let initial = move_tracker::capture(&view.pins, &view.ends);
        if to_preamble {
            self.out.preamble.extend(move_tracker::capture_lines(&initial));
        } else {
            for l in move_tracker::capture_lines(&initial) {
                self.tracker_line(l);
            }
        }
        self.tracker = Some(initial);
        // `captureOriginalEndpointSlack`, right after: every endpoint's slack (level 2 reads it).
        if self.tracker_level() >= 2 {
            // Category 1 of the missed-opportunities report tests each visited pin's own slack
            // against -1 ms; ours passes the path slack, which no pin slack falls below unless
            // the design's WNS does. Guarded with half the threshold.
            if self.timing.worst().0 < -0.5e-3 {
                return Err(Stop::refused("RSZ-ABSENT", "the move tracker at level 2 with a WNS below -0.5 ms (its Category 1 test reads each pin's own slack): not modelled".into()));
            }
            let mut m = move_tracker::Moves::default();
            m.capture_original_endpoint_slack(&view.ends);
            self.moves = Some(m);
        }
        Ok(())
    }

    /// `MoveCommitter::printTrackerFinalReports` at level 1: `trackCriticalPins`, the
    /// distributions, then the reports over the violating endpoints and the critical pins.
    fn print_tracker_final_reports(&mut self) -> Result<(), Stop> {
        let Some(initial) = self.tracker.clone() else { return Ok(()) };
        let view = self.tracker_view()?;
        let live = |id: u64| view.slacks.contains_key(&id);
        let (pins, pins_destroyed) = move_tracker::split(&initial.pins, live);
        let (ends, ends_destroyed) = move_tracker::split(&initial.endpoint_slacks, live);
        let pins: Vec<(f32, f32)> = pins.iter().map(|&(id, s)| (s, view.slacks[&id][0])).collect();
        let ends: Vec<(f32, Option<f32>)> = ends.iter().map(|&(id, s)| (s, Some(view.slacks[&id][1]))).collect();
        let distribution = move_tracker::slack_distribution("Pin Slack Distribution", &pins, pins_destroyed, &ends, ends_destroyed);
        let visited = self.moves.as_ref().map(|m| m.visited()).unwrap_or_default();
        let (top, critical, critical_count) = self.tracker_reports(&visited)?;
        let moves = self.moves.clone().unwrap_or_default();
        if !moves.names_known() {
            return Err(Stop::refused("RSZ-ABSENT", "the move tracker's reports name a pin visited with no current endpoint (its name read from the netlist then): not modelled".into()));
        }
        let lines = {
            let ptr = self.trk_pointer();
            move_tracker::final_reports(distribution, &top, &critical, critical_count, &moves, &ptr).map_err(|e| Stop::refused("RSZ-ABSENT", e))?
        };
        for l in lines {
            self.tracker_line(l);
        }
        Ok(())
    }

    /// What the final reports read: the violating endpoints (`slack < 0`, `search->endpoints()` in
    /// vertex order, then sorted by slack), each with its worst path expanded and its k worst path
    /// ends; and `trackCriticalPins`' pins (a non-clock driver whose RISE slack in ps is below 0)
    /// in Category 2's order — the set's (pin address) order, sorted by slack.
    fn tracker_reports(&mut self, visited: &std::collections::HashSet<u64>) -> Result<(Vec<move_tracker::TopEnd>, Vec<move_tracker::CriticalPin>, usize), Stop> {
        if self.ctx.libs.scene_count() > 1 || self.ctx.ssdc.clocks.iter().any(|c| c.propagated) || !self.ctx.ssdc.path_delays.is_empty() {
            let ends = collect_violating(&self.timing.ends, 0.0).len();
            if ends > 0 {
                return Err(Stop::refused("RSZ-ABSENT", "repair_timing: the move tracker's path enumeration over several scenes, a propagated clock or a path-delay exception is not modelled".into()));
            }
        }
        self.design.update_parasitics().map_err(timer_stop)?;
        let edits = self.design.take_timer_edits();
        let ctx = self.ctx;
        let design = self.design.as_design();
        timed_all(ctx, design, &mut self.timer, edits, |gs, ss, cs| {
            let (g, s) = (&gs[0], &ss[0]);
            let netlist = design.netlist();
            let ids = &design.net_info().pin_id;
            let mut index: HashMap<String, Vec<usize>> = HashMap::new();
            for (v, _) in g.vertices.iter().enumerate() {
                index.entry(g.vname(v)).or_default().push(v);
            }
            let vertices = |name: &str| index.get(name).map_or(&[][..], |v| v.as_slice());
            // `pinLoadVertex` / `pinDrvrVertex`: a pin's one vertex, or of a bidirect's two the load's
            // / the driver's.
            let load_vertex = |name: &str| vertices(name).iter().copied().find(|&v| !g.vertices[v].is_driver).or_else(|| vertices(name).first().copied());
            let drvr_vertex = |name: &str| vertices(name).iter().copied().find(|&v| g.vertices[v].is_driver);
            let wire_fanout = |v: usize| g.out_edges[v].iter().filter(|&&e| matches!(g.edges[e].kind, EdgeKind::Wire)).count();
            let cell_of = |v: usize| g.vertices[v].cell.as_deref().map(str::to_string);
            let mut viol: Vec<(String, f32)> = setup_ends(ctx, gs, ss, cs)?.into_iter().filter(|p| p.slack < 0.0).map(|p| (p.pin, p.slack)).collect();
            crate::order::libcxx_sort_by(&mut viol, |a, b| a.1 < b.1);
            let mut top = Vec::with_capacity(viol.len());
            for (name, slack) in viol {
                let Some(v) = load_vertex(&name) else { continue };
                // `vertexWorstSlackPath(vertex, max)`: the fuzzily least slack, the first of equals.
                let mut worst: Option<&vyges_sta::search::Path> = None;
                for p in s.paths[v].iter().filter(|p| p.tag.mm == MAX) {
                    if worst.is_none_or(|w| fuzzy::less(p.required - p.arrival, w.required - w.arrival)) {
                        worst = Some(p);
                    }
                }
                let Some(worst) = worst else { continue };
                // `PathExpanded`: from the start (the clock source, for a register's path).
                let mut expanded = vyges_sta::path_enum::chain(s, v, worst);
                // The reference's expansion of a path through an enabled latch starts at the latch
                // (its Q arrives from the enable); ours follows the D path back.
                if expanded.iter().any(|n| n.prev.and_then(|(e, _)| edge_arc_set(g, e)).is_some_and(|a| a.role == Role::LatchDtoQ)) {
                    return Err(Stop::refused("RSZ-ABSENT", format!("the move tracker's endpoint report on a path through a latch D -> Q ({name}): not modelled")));
                }
                expanded.reverse();
                let startpoint = expanded
                    .iter()
                    .find(|n| {
                        let x = &g.vertices[n.vertex];
                        let lc = x.cell.as_deref().and_then(|c| ctx.libs.link_cell(c));
                        lc.is_some_and(|c| (!c.sequentials.is_empty() || c.has_seq_bank) && x.port().and_then(|p| c.port(p)).is_some_and(|p| p.direction == vyges_sta::liberty::Direction::Output))
                    })
                    .or(expanded.first())
                    .map(|n| g.vname(n.vertex));
                // The largest arrival step (from 0: a step must be positive).
                let mut step: Option<(usize, f32)> = None;
                let mut worst_delay = 0.0f32;
                for i in 1..expanded.len() {
                    let d = expanded[i].arrival - expanded[i - 1].arrival;
                    if d > worst_delay {
                        worst_delay = d;
                        step = Some((i, d));
                    }
                }
                let worst_pin = step.map(|(i, d)| {
                    let pin = &g.vname(expanded[i].vertex);
                    let label = match cell_of(expanded[i].vertex) {
                        Some(c) => format!("{pin} ({c})"),
                        None => pin.clone(),
                    };
                    (label, d, load_vertex(pin).map_or(0, wire_fanout))
                });
                let path_slacks: Vec<f32> = s.endpoint_path_ends(v, 100, 100).iter().map(|pe| pe.slack).collect();
                if let Ok(path) = std::env::var("VYGES_RSZ_ENUM_DUMP") {
                    use std::io::Write;
                    if let Ok(mut f) = std::fs::OpenOptions::new().create(true).append(true).open(path) {
                        for (k, pe) in s.endpoint_path_ends(v, 100, 100).iter().enumerate() {
                            let _ = writeln!(f, "next path {} {} {} delay {:.3} slack {:.3}", k + 1, name, if pe.nodes[0].tag.rf == 0 { "^" } else { "v" }, f64::from(pe.arrival()) * 1e9, f64::from(pe.slack) * 1e9);
                            for n in &pe.nodes {
                                let _ = writeln!(f, "  {} {} {:.3}", g.vname(n.vertex), if n.tag.rf == 0 { "^" } else { "v" }, f64::from(n.arrival) * 1e9);
                            }
                        }
                    }
                }
                top.push(move_tracker::TopEnd { name, slack, startpoint, levels: expanded.len(), worst: worst_pin, path_slacks });
            }
            // `trackCriticalPins`, in the set's order: the pins' addresses when the gate supplies
            // them, else the terminal table's order.
            let mut critical: Vec<(u64, String, usize, f32)> = Vec::new();
            for (i, (_, cell)) in netlist.insts.iter().map(|i| &**i).enumerate() {
                let lib_cell = ctx.libs.link_cell(cell);
                for port in ctx.master_pins.get(cell).map_or(&[][..], |v| v.as_slice()) {
                    let name = netlist.pin_name(&vyges_sta::netlist::Conn::Inst(i, port.clone()));
                    let driver = lib_cell.and_then(|c| c.port(port)).is_some_and(|p| {
                        matches!(p.direction, vyges_sta::liberty::Direction::Output | vyges_sta::liberty::Direction::Tristate | vyges_sta::liberty::Direction::Bidirect)
                    });
                    let Some(dv) = drvr_vertex(&name).filter(|_| driver) else { continue };
                    if vertices(&name).iter().any(|u| cs[0].contains(u)) {
                        continue;
                    }
                    let mut slack = INF;
                    for &u in vertices(&name) {
                        let x = s.slack_of(u, MAX, Some(vyges_sta::liberty::RISE));
                        if fuzzy::less(x, slack) {
                            slack = x;
                        }
                    }
                    if move_tracker::ps(slack) < 0.0 {
                        let id = ids.get(&name).copied().unwrap_or(u64::MAX);
                        critical.push((id, name, dv, slack));
                    }
                }
            }
            match ctx.pin_addr.filter(|pa| critical.iter().all(|c| pa.addr(c.0).is_some())) {
                Some(pa) => critical.sort_by_key(|c| pa.addr(c.0)),
                None => critical.sort_by_key(|c| c.0),
            }
            // `all_critical_pins_.size()`; Category 2 sorts only the pins never visited (filtered
            // first, then libc++'s unstable sort — on tied slacks the order depends on both).
            let critical_count = critical.len();
            critical.retain(|c| !visited.contains(&c.0));
            crate::order::libcxx_sort_by(&mut critical, |a, b| a.3 < b.3);
            let critical = critical
                .into_iter()
                .map(|(id, name, dv, slack)| move_tracker::CriticalPin { id: (id != u64::MAX).then_some(id), cell: cell_of(dv), effort: effort_delays(g, s, dv), fanout: wire_fanout(dv), name, slack })
                .collect();
            Ok((top, critical, critical_count))
        })
    }

    /// The design's pins as `MoveTracker` reads them now (the timer brought up to date first).
    fn tracker_view(&mut self) -> Result<move_tracker::View, Stop> {
        self.design.update_parasitics().map_err(timer_stop)?;
        let edits = self.design.take_timer_edits();
        let ctx = self.ctx;
        let design = self.design.as_design();
        timed_all(ctx, design, &mut self.timer, edits, |gs, ss, cs| {
            let netlist = design.netlist();
            let ids = &design.net_info().pin_id;
            // Each scene's vertices by pin name (a bidirect pin has two).
            let index: Vec<HashMap<String, Vec<usize>>> = gs
                .iter()
                .map(|g| {
                    let mut m: HashMap<String, Vec<usize>> = HashMap::new();
                    for v in 0..g.vertices.len() {
                        m.entry(g.vname(v)).or_default().push(v);
                    }
                    m
                })
                .collect();
            // `Sta::slack(pin, rf, scenes, max)`: the fuzzily least over every scene and each of
            // the pin's vertices (`rf` None: both transitions).
            let slack = |name: &str, rf: Option<usize>| {
                let mut s = INF;
                for (k, idx) in index.iter().enumerate() {
                    for &u in idx.get(name).map_or(&[][..], |v| v.as_slice()) {
                        let x = ss[k].slack_of(u, MAX, rf);
                        if fuzzy::less(x, s) {
                            s = x;
                        }
                    }
                }
                s
            };
            let mut pins = Vec::new();
            for (i, (_, cell)) in netlist.insts.iter().map(|i| &**i).enumerate() {
                let lib_cell = ctx.libs.link_cell(cell);
                for port in ctx.master_pins.get(cell).map_or(&[][..], |v| v.as_slice()) {
                    let name = netlist.pin_name(&vyges_sta::netlist::Conn::Inst(i, port.clone()));
                    // `Network::isDriver`: an output, tristate or bidirect port.
                    let driver = lib_cell.and_then(|c| c.port(port)).is_some_and(|p| {
                        matches!(p.direction, vyges_sta::liberty::Direction::Output | vyges_sta::liberty::Direction::Tristate | vyges_sta::liberty::Direction::Bidirect)
                    });
                    let clock = index[0].get(name.as_str()).is_some_and(|vs| vs.iter().any(|v| cs[0].contains(v)));
                    // A pin on no net has no id, and no path: never kept.
                    let id = ids.get(&name).copied().unwrap_or(u64::MAX);
                    // RISE only (`RiseFall::rise()->asRiseFallBoth()`). The capture's use survives its
                    // mutant (report_move_tracker's violators' worst paths rise); the same rule in
                    // Category 2 (`tracker_reports`) is witnessed — its mutant `crit_rise` is killed.
                    let rise_slack = slack(&name, Some(vyges_sta::liberty::RISE));
                    pins.push(move_tracker::DriverPin { id, driver, clock, rise_slack });
                }
            }
            // `search->endpoints()`: each endpoint's slack, both transitions over every scene.
            let ends: Vec<(u64, f32)> = setup_ends(ctx, gs, ss, cs)?.iter().map(|p| (ids.get(&p.pin).copied().unwrap_or(u64::MAX), p.slack)).collect();
            // Every terminal on a net, by id: its RISE slack (a pin's, `Sta::slack(pin, rise)`) and
            // its slack over both transitions (an endpoint's, `Sta::slack(pinLoadVertex, max)`;
            // a bidirect pin is not told apart). ⚠️ A terminal on no net has no id here: a slot
            // reused by an unconnected terminal reads as destroyed.
            let slacks = ids.iter().map(|(n, &id)| (id, [slack(n, Some(vyges_sta::liberty::RISE)), slack(n, None)])).collect();
            Ok(move_tracker::View { pins, ends, slacks })
        })
    }

    /// `initializeMainRepair`: the violating endpoints, row 0, and the violation range.
    fn initialize_main_repair(&mut self) -> Result<Vec<Point>, Stop> {
        let phase = self.phase.clone();
        let violating_ends = collect_violating(&self.timing.ends, self.ctx.margin);
        self.collector_violating = violating_ends.len();
        self.collector_ends = violating_ends.iter().map(|p| (p.pin.clone(), p.slack)).collect();
        // `RepairTargetCollector::init` → `setToEndpoint(0)`: the worst violating endpoint.
        self.current_endpoint = violating_ends.first().map(|p| p.pin.clone());
        // A diagnostic: the endpoints in the order the loop visits them, each slack's bits.
        if let Ok(path) = std::env::var("VYGES_RSZ_ENDS_DUMP") {
            let text: String = violating_ends.iter().map(|p| format!("{} {:e}\n", p.pin, p.slack)).collect();
            let _ = std::fs::write(path, text);
        }
        if violating_ends.is_empty() {
            self.debug("repair_setup", 1, format!("{phase} Phase: No violating endpoints, exiting"));
            return Ok(violating_ends);
        }
        self.debug("repair_setup", 1, format!("{phase} Phase: {} violating endpoints found", violating_ends.len()));
        self.max_end_count = ((violating_ends.len() as f64 * self.args.repair_tns_end_percent) as i64).max(1);
        self.initial_tns = self.timing.tns();
        self.prev_tns = self.initial_tns;
        self.num_viols = violating_ends.len() as i64;
        self.fix_rate_threshold = INC_FIX_RATE_THRESHOLD;
        self.print_progress(self.opto_iteration, false)?;
        self.min_viol = -violating_ends.last().expect("non-empty").slack;
        self.max_viol = -violating_ends[0].slack;
        Ok(violating_ends)
    }

    /// `runMainRepairLoop`.
    fn run_main_repair_loop(&mut self, violating_ends: &[Point]) -> Result<(), Stop> {
        let phase = self.phase.clone();
        for end in violating_ends {
            if self.args.max_iterations > 0 && self.opto_iteration >= self.args.max_iterations {
                break;
            }
            let Some(mut es) = self.begin_endpoint_repair(&end.pin)? else { break };
            self.repair_endpoint(&mut es)?;
            if self.args.verbose || self.opto_iteration == 1 {
                self.print_progress(self.opto_iteration, true)?;
            }
            if self.two_cons_terminations {
                self.debug("repair_setup", 1, format!("{phase} Phase: Exiting due to no TNS progress for two opto cycles"));
                break;
            }
        }
        self.print_progress(self.opto_iteration, true)?;
        let (wns, _) = self.timing.worst();
        let tns = self.timing.tns();
        let line = format!("{phase} Phase complete. WNS: {}, TNS: {}", self.ds(wns, 3), self.ds(tns, 1));
        self.debug("repair_setup", 1, line);
        Ok(())
    }

    /// `beginEndpointRepair` → `beginJournaledEndpointSearch`.
    fn begin_endpoint_repair(&mut self, end: &str) -> Result<Option<EndpointState>, Stop> {
        let phase = self.phase.clone();
        // `useWorstEndpoint`.
        self.current_endpoint = Some(end.to_string());
        let mut es = EndpointState {
            end: end.to_string(),
            end_slack: 0.0,
            worst_slack: 0.0,
            worst_vertex: None,
            prev_end_slack: 0.0,
            prev_worst_slack: 0.0,
            pass: 1,
            decreasing_slack_passes: 0,
            force_single_repair: false,
            journal_open: false,
        };
        self.refresh_endpoint_slacks(&mut es);
        self.trk_set_current_endpoint(end)?;
        self.end_index += 1;
        if self.end_index > self.max_end_count {
            return Ok(None);
        }
        self.begin_journal()?;
        es.journal_open = true;
        let line = format!(
            "{phase} Phase: Doing endpoint {} ({}/{}) WNS = {}, endpoint slack = {}, TNS = {}",
            crate::repair_timing::sta_to_sdc(&es.end),
            self.end_index,
            self.max_end_count,
            self.ds(es.worst_slack, 3),
            self.ds(es.end_slack, 3),
            self.ds(self.prev_tns, 1)
        );
        self.debug("repair_setup", 1, line);
        es.prev_end_slack = es.end_slack;
        es.prev_worst_slack = es.worst_slack;
        Ok(Some(es))
    }

    /// `refreshEndpointSlacks`.
    fn refresh_endpoint_slacks(&self, es: &mut EndpointState) {
        es.end_slack = self.timing.slack(&es.end);
        let (wns, at) = self.timing.worst();
        es.worst_slack = wns;
        es.worst_vertex = at;
    }

    /// `SetupLegacyPolicy::repairEndpoint`: the pass loop.
    fn repair_endpoint(&mut self, es: &mut EndpointState) -> Result<(), Stop> {
        let phase = self.phase.clone();
        let margin = self.ctx.margin;
        while es.pass <= self.args.max_passes {
            self.opto_iteration += 1;
            if self.args.verbose || self.opto_iteration == 1 {
                self.print_progress(self.opto_iteration, false)?;
            }
            if self.terminate_progress() {
                if self.prev_termination {
                    self.two_cons_terminations = true;
                } else {
                    self.prev_termination = true;
                }
                let line = format!("{phase} Phase: Restoring best slack; endpoint slack = {}, WNS = {}", self.ds(es.prev_end_slack, 3), self.ds(es.prev_worst_slack, 3));
                self.debug("repair_setup", 2, line);
                self.restore_endpoint_state(es)?;
                break;
            }
            if self.opto_iteration % OPTO_SMALL_INTERVAL == 0 {
                self.prev_termination = false;
            }
            // fuzzyGreaterEqual.
            if !fuzzy::less(es.end_slack, margin) {
                self.num_viols -= 1;
                let line = format!("{phase} Phase: Endpoint slack {} meets slack margin {}, done", self.ds(es.worst_slack, 3), self.ds(margin, 3));
                self.debug("repair_setup", 1, line);
                self.finish_endpoint_search(es)?;
                break;
            }
            let prev_tns_local = self.timing.tns();
            let end = es.end.clone();
            let changed = self.repair_path(&end, es.end_slack, es.force_single_repair)?;
            if !changed {
                if es.pass != 1 {
                    self.debug("repair_setup", 2, format!("{phase} Phase: No change after {} decreasing slack passes.", es.decreasing_slack_passes));
                    let line = format!("{phase} Phase: Restoring best slack; endpoint slack = {}, WNS = {}", self.ds(es.prev_end_slack, 3), self.ds(es.prev_worst_slack, 3));
                    self.debug("repair_setup", 2, line);
                }
                self.debug("repair_setup", 1, format!("{phase} Phase: No change possible for endpoint {} ", crate::repair_timing::sta_to_sdc(&es.end)));
                self.finish_endpoint_search(es)?;
                break;
            }
            // updateParasitics, findRequireds; the next pass reads this endpoint's path, or the
            // worst endpoint's.
            self.retime(std::slice::from_ref(&es.end))?;
            self.refresh_endpoint_slacks(es);
            let better = path_improved(es.end_slack, es.worst_slack, es.prev_end_slack, es.prev_worst_slack);
            let new_tns = self.timing.tns();
            let line = format!(
                "{phase} Phase: {} after changes: WNS ({} -> {}) TNS ({} -> {}) Endpoint slack ({} -> {})",
                if better { "Improved" } else { "Worsened" },
                self.ds(es.prev_worst_slack, 3),
                self.ds(es.worst_slack, 3),
                self.ds(prev_tns_local, 1),
                self.ds(new_tns, 1),
                self.ds(es.prev_end_slack, 3),
                self.ds(es.end_slack, 3)
            );
            self.debug("repair_setup", 3, line);
            if better {
                if !fuzzy::less(es.end_slack, margin) {
                    self.num_viols -= 1;
                }
                es.prev_end_slack = es.end_slack;
                es.prev_worst_slack = es.worst_slack;
                es.decreasing_slack_passes = 0;
                // An improving pass lifts the one-repair throttle a worsening one set (upstream
                // 92dc2f20db2; before, it stayed on for every later pass).
                es.force_single_repair = false;
                self.save_improved_checkpoint(es)?;
            } else {
                es.force_single_repair = true;
                es.decreasing_slack_passes += 1;
                if es.decreasing_slack_passes > DECREASING_SLACK_MAX_PASSES {
                    let line = format!("{phase} Phase: Endpoint {} stuck after {} non-improving passes (limit {DECREASING_SLACK_MAX_PASSES})", es.end, es.decreasing_slack_passes);
                    self.debug("repair_setup", 2, line);
                    let line = format!("{phase} Phase: Restoring best slack; endpoint slack = {}, WNS = {}", self.ds(es.prev_end_slack, 3), self.ds(es.prev_worst_slack, 3));
                    self.debug("repair_setup", 2, line);
                    self.restore_endpoint_state(es)?;
                    break;
                }
                self.debug("repair_setup", 3, format!("{phase} Phase: Allowing decreasing slack for {}/{DECREASING_SLACK_MAX_PASSES} passes", es.decreasing_slack_passes));
            }
            // overMaxArea: -max_utilization is refused outside PARALLEL_EVAL, so never.
            // The first endpoint follows the worst one only when it moves, taking its slack with
            // it (`prev_end_slack` stays the high-water mark — upstream 6d88a0eb5b8); then
            // `useWorstEndpoint` and `setCurrentEndpoint`.
            if self.end_index == 1 {
                if let Some(w) = es.worst_vertex.clone().filter(|w| *w != es.end) {
                    es.end = w.clone();
                    es.end_slack = es.worst_slack;
                    self.current_endpoint = Some(w.clone());
                    self.trk_set_current_endpoint(&w)?;
                }
            }
            es.pass += 1;
            if self.args.max_iterations > 0 && self.opto_iteration >= self.args.max_iterations {
                break;
            }
        }
        // The loop ran out (max passes, max iterations): the open journal is finalized by
        // whether worsening passes are pending since the last improved checkpoint (upstream
        // 2494eb313a8; they were accepted before).
        if es.journal_open {
            if restores_open_journal(es.decreasing_slack_passes) {
                let line = format!("{phase} Phase: Restoring best slack; endpoint slack = {}, WNS = {}", self.ds(es.prev_end_slack, 3), self.ds(es.prev_worst_slack, 3));
                self.debug("repair_setup", 2, line);
                self.restore_endpoint_state(es)?;
            } else {
                self.accept_endpoint_state(es)?;
            }
        }
        Ok(())
    }

    /// `SetupLastGaspPolicy::iterate`: the sequence narrowed to VtSwap, SizeUpMatch, SizeUp and
    /// SwapPins; the violating endpoints again; per endpoint up to 10 passes, a pass kept only
    /// when WNS and TNS both hold (fuzzily), else the journal restored.
    fn last_gasp(&mut self, marker: char) -> Result<(), Stop> {
        self.trk_capture_pre_phase_slack()?;
        self.phase = format!("LAST_GASP{marker}");
        let phase = self.phase.clone();
        // initializeLastGaspRepair.
        self.sequence.clear();
        if !self.args.skip_vt_swap {
            self.sequence.push(Move::VtSwap);
        }
        self.sequence.push(Move::SizeUpMatch);
        self.sequence.push(Move::SizeUp);
        if !self.args.skip_pin_swap {
            self.sequence.push(Move::SwapPins);
        }
        let violating_ends = collect_violating(&self.timing.ends, self.ctx.margin);
        self.collector_violating = violating_ends.len();
        self.collector_ends = violating_ends.iter().map(|p| (p.pin.clone(), p.slack)).collect();
        // `RepairTargetCollector::init` → `setToEndpoint(0)`: the worst violating endpoint.
        self.current_endpoint = violating_ends.first().map(|p| p.pin.clone());
        self.num_viols = violating_ends.len() as i64;
        let curr_tns = self.timing.tns();
        if !fuzzy::less(curr_tns, 0.0) {
            self.debug("repair_setup", 1, format!("{phase} Phase: TNS is {}, exiting", self.ds(curr_tns, 1)));
            return Ok(());
        }
        if violating_ends.is_empty() {
            self.debug("repair_setup", 1, format!("{phase} Phase: No violating endpoints found"));
            return Ok(());
        }
        self.max_end_count = violating_ends.len() as i64;
        self.end_index = 0;
        self.prev_tns = curr_tns;
        let mut prev_worst_slack = violating_ends[0].slack;
        self.fix_rate_threshold = INC_FIX_RATE_THRESHOLD;
        self.prev_termination = false;
        self.two_cons_terminations = false;
        self.debug("repair_setup", 1, format!("{phase} Phase: {} violating endpoints remain", self.max_end_count));
        self.print_progress(self.opto_iteration, false)?;
        // runLastGaspLoop.
        for end in &violating_ends {
            if self.last_gasp_should_stop() {
                break;
            }
            // beginLastGaspEndpoint → beginJournaledEndpointSearch.
            let mut es = EndpointState {
                end: end.pin.clone(),
                end_slack: 0.0,
                worst_slack: 0.0,
                worst_vertex: None,
                prev_end_slack: 0.0,
                prev_worst_slack: 0.0,
                pass: 1,
                decreasing_slack_passes: 0,
                force_single_repair: false,
                journal_open: false,
            };
            self.refresh_endpoint_slacks(&mut es);
            self.trk_set_current_endpoint(&end.pin)?;
            self.end_index += 1;
            if self.end_index > self.max_end_count {
                self.debug("repair_setup", 1, format!("{phase} Phase: Hit maximum endpoint repairs of {}", self.max_end_count));
                break;
            }
            self.begin_journal()?;
            es.journal_open = true;
            es.prev_end_slack = es.end_slack;
            es.prev_worst_slack = es.worst_slack;
            let line = format!("{phase} Phase: Doing endpoint {} ({}/{}) endpoint slack = {}, WNS = {}", crate::repair_timing::sta_to_sdc(&es.end), self.end_index, self.max_end_count, self.ds(es.end_slack, 3), self.ds(es.worst_slack, 3));
            self.debug("repair_setup", 1, line);
            self.repair_last_gasp_endpoint(&mut es, &mut prev_worst_slack)?;
            if self.args.verbose || self.opto_iteration == 1 {
                self.print_progress(self.opto_iteration, true)?;
            }
            if self.last_gasp_should_stop() {
                self.debug("repair_setup", 1, format!("{phase} Phase: No TNS progress for two opto cycles, exiting"));
                break;
            }
        }
        let (wns, _) = self.timing.worst();
        let tns = self.timing.tns();
        let line = format!("{phase} Phase complete. WNS: {}, TNS: {}", self.ds(wns, 3), self.ds(tns, 1));
        self.debug("repair_setup", 1, line);
        Ok(())
    }

    /// `shouldStopLastGasp`.
    fn last_gasp_should_stop(&self) -> bool {
        self.two_cons_terminations || (self.args.max_iterations > 0 && self.opto_iteration >= self.args.max_iterations)
    }

    /// `repairLastGaspEndpoint` with `advanceLastGaspProgress`.
    fn repair_last_gasp_endpoint(&mut self, es: &mut EndpointState, prev_worst_slack: &mut f32) -> Result<(), Stop> {
        let phase = self.phase.clone();
        let margin = self.ctx.margin;
        while es.pass <= 10 {
            self.opto_iteration += 1;
            if self.terminate_progress() {
                if self.prev_termination {
                    self.two_cons_terminations = true;
                } else {
                    self.prev_termination = true;
                }
                self.accept_endpoint_state(es)?;
                break;
            }
            if self.opto_iteration % OPTO_SMALL_INTERVAL == 0 {
                self.prev_termination = false;
            }
            if self.args.verbose || self.opto_iteration == 1 {
                self.print_progress(self.opto_iteration, false)?;
            }
            if !fuzzy::less(es.end_slack, margin) {
                self.num_viols -= 1;
                self.accept_endpoint_state(es)?;
                break;
            }
            let end = es.end.clone();
            let changed = self.repair_path(&end, es.end_slack, false)?;
            if !changed {
                self.finish_endpoint_search(es)?;
                break;
            }
            self.retime(std::slice::from_ref(&es.end))?;
            self.refresh_endpoint_slacks(es);
            let curr_tns = self.timing.tns();
            // advanceLastGaspProgress.
            let improved = !fuzzy::less(es.worst_slack, *prev_worst_slack) && !fuzzy::less(curr_tns, self.prev_tns);
            if !improved {
                let line = format!(
                    "{phase} Phase: Move rejected for endpoint {} pass {} because WNS worsened {} -> {} and TNS worsened {} -> {}",
                    self.end_index,
                    es.pass,
                    self.ds(*prev_worst_slack, 3),
                    self.ds(es.worst_slack, 3),
                    self.ds(self.prev_tns, 1),
                    self.ds(curr_tns, 1)
                );
                self.debug("repair_setup", 2, line);
                self.restore_endpoint_state(es)?;
                break;
            }
            let line = format!(
                "{phase} Phase: Move accepted for endpoint {} pass {} because WNS improved {} -> {} and TNS improved {} -> {}",
                self.end_index,
                es.pass,
                self.ds(*prev_worst_slack, 3),
                self.ds(es.worst_slack, 3),
                self.ds(self.prev_tns, 1),
                self.ds(curr_tns, 1)
            );
            self.debug("repair_setup", 2, line);
            *prev_worst_slack = es.worst_slack;
            self.prev_tns = curr_tns;
            if !fuzzy::less(es.end_slack, margin) {
                self.num_viols -= 1;
                self.accept_endpoint_state(es)?;
                break;
            }
            self.save_improved_checkpoint(es)?;
            // `useWorstEndpoint` and `setCurrentEndpoint` on the worst endpoint.
            if self.end_index == 1 {
                if let Some(w) = es.worst_vertex.clone() {
                    self.trk_set_current_endpoint(&w)?;
                    es.end = w;
                }
            }
            es.pass += 1;
            if self.args.max_iterations > 0 && self.opto_iteration >= self.args.max_iterations {
                self.accept_endpoint_state(es)?;
                break;
            }
        }
        self.accept_endpoint_state(es)
    }

    /// `terminateProgress`: every `opto_small_interval_` iterations the incremental fix rate,
    /// which past iteration 1000 must reach a threshold doubled every `opto_large_interval_`.
    fn terminate_progress(&mut self) -> bool {
        let (label, mut threshold) = (self.phase.clone(), self.fix_rate_threshold);
        let stop = self.terminate_progress_with(&label, &mut threshold, self.end_index, self.max_end_count);
        self.fix_rate_threshold = threshold;
        stop
    }

    /// `terminateProgress(iteration, initial_tns, prev_tns, fix_rate_threshold, endpt_index,
    /// num_endpts, phase_name, marker)`: `label` is the phase name with its marker.
    fn terminate_progress_with(&mut self, label: &str, fix_rate_threshold: &mut f32, endpt_index: i64, num_endpts: i64) -> bool {
        let iteration = self.opto_iteration;
        if iteration % OPTO_LARGE_INTERVAL == 0 {
            *fix_rate_threshold *= 2.0;
        }
        if iteration % OPTO_SMALL_INTERVAL == 0 {
            let curr_tns = self.timing.tns();
            if fix_rate_unmeasurable(self.ctx.margin, self.initial_tns, curr_tns) {
                self.prev_tns = curr_tns;
                return false;
            }
            let inc_fix_rate = (self.prev_tns - curr_tns) / self.initial_tns;
            self.prev_tns = curr_tns;
            if iteration > 1000 && inc_fix_rate < *fix_rate_threshold {
                let line = format!("{label} Phase: Exiting at iteration {iteration} because incr fix rate {:.2}% is < {:.2}% [endpt {endpt_index}/{num_endpts}]", inc_fix_rate * 100.0, *fix_rate_threshold * 100.0);
                self.debug("repair_setup", 1, line);
                return true;
            }
        }
        false
    }

    /// `repairBudget`: one repair, or more for a slack nearer the worst violation; none for a
    /// max of 0 or less, even when forced to one (upstream 92dc2f20db2).
    fn repair_budget(&self, path_slack: f32, force_single_repair: bool) -> i64 {
        repair_budget(self.args.max_repairs_per_pass, path_slack, self.min_viol, self.max_viol, force_single_repair)
    }

    /// `SetupLegacyBase::repairPath`.
    fn repair_path(&mut self, end: &str, path_slack: f32, force_single_repair: bool) -> Result<bool, Stop> {
        if !self.timing.paths.contains_key(end) {
            let edits = self.design.take_timer_edits();
            self.timer.trace_at = self.out.trace.len();
            self.timing = snapshot(self.ctx, self.design.as_design(), &[end.to_string()], &mut self.timer, edits)?;
        }
        let Some(view) = self.timing.paths.get(end).cloned() else { return Ok(false) };
        if view.stages.len() <= 1 {
            return Ok(false);
        }
        if self.reroute_phase {
            return self.reroute_repair_path(&view, path_slack);
        }
        let repairs_per_pass = self.repair_budget(path_slack, force_single_repair);
        // `visitPathSegments`: the drivers of the main path, then of each latch D fanin path, each
        // segment ranked on its own, merged by a stable sort on the load delay.
        let segments: Vec<&PathView> = std::iter::once(&view).chain(view.latch_segments.iter()).collect();
        let mut ranked: Vec<(usize, usize, f32)> = Vec::new();
        for (k, seg) in segments.iter().enumerate() {
            ranked.extend(rank_path_drivers(seg).into_iter().map(|(i, d)| (k, i, d)));
        }
        ranked.sort_by(|a, b| b.2.partial_cmp(&a.2).unwrap_or(std::cmp::Ordering::Equal));
        self.target_slack = path_slack;
        let line = format!("Path slack: {}, repairs: {repairs_per_pass}, ranked_targets: {}", self.ds(path_slack, 3), ranked.len());
        self.debug("repair_setup", 3, line);
        let mut changed = 0i64;
        let mut segs: Vec<PathView> = segments.into_iter().cloned().collect();
        let mut stale = false;
        for (k, index, _) in ranked {
            if changed >= repairs_per_pass {
                break;
            }
            // A move accepted earlier in the pass: the targets ranked before it keep their pins and
            // tags and read the timer it changed — the netlist's edits timed, NO net estimated
            // again (`repairPath` makes no `updateParasitics` between targets: a changed net keeps
            // its estimate, a new one has none, until the pass ends or a removal updates them).
            if stale {
                self.retime_without_estimate()?;
                segs = self.restage_views(&segs)?;
            }
            let before = changed;
            self.try_repair_path_target(&segs[k], index, &mut changed, repairs_per_pass)?;
            stale = changed != before;
        }
        Ok(changed > 0)
    }

    /// `SetupReroutePolicy::repairPath`: each path driver (not the first pin, not a top port, not
    /// the last pin) whose next pin is reached by a wire — its wire delay printed, kept when
    /// positive — ranked by that delay, larger first, then the LATER pin first; each tried in
    /// turn with one repair, the first that changes anything ending the pass.
    fn reroute_repair_path(&mut self, view: &PathView, path_slack: f32) -> Result<bool, Stop> {
        let n = view.stages.len();
        let mut wire_delays: Vec<(usize, f32)> = Vec::new();
        for i in view.start..n {
            let st = &view.stages[i];
            if i == 0 || !st.is_driver || st.top_port || i + 1 >= n {
                continue;
            }
            let Some(delay) = view.stages[i + 1].in_wire_delay else { continue };
            if delay > 0.0 {
                wire_delays.push((i, delay));
            }
            let line = format!("{} wire delay = {}", crate::repair_timing::sta_to_sdc(&st.pin), self.ds(delay, 3));
            self.debug("repair_setup", 3, line);
        }
        // A strict order (the index breaks every tie), so the sort's stability is no value.
        wire_delays.sort_by(|a, b| b.1.partial_cmp(&a.1).unwrap_or(std::cmp::Ordering::Equal).then(b.0.cmp(&a.0)));
        let line = format!("Reroute wire pass: delays: {}, path slack: {}", wire_delays.len(), self.ds(path_slack, 3));
        self.debug("repair_setup", 3, line);
        self.target_slack = path_slack;
        let mut changed = 0i64;
        for (index, _) in wire_delays {
            if self.try_repair_path_target(view, index, &mut changed, 1)? {
                return Ok(true);
            }
        }
        Ok(false)
    }

    /// `RerouteGenerator::generate` → `RerouteCandidate::apply`: on global-route parasitics only;
    /// the driver's instance not dont_touch, its net present and not special nor already
    /// resistance-aware, and rerouting it on the least resistive layer at least halving its
    /// resistance (`kMinResistanceReduction`); then the net marked to be routed again
    /// resistance-aware.
    fn reroute_move(&mut self, view: &PathView, index: usize) -> Result<Option<MoveResult>, Stop> {
        const MIN_RESISTANCE_REDUCTION: f32 = 0.50;
        let st = &view.stages[index];
        let pin = st.pin.clone();
        let Some(inst) = st.inst.clone() else {
            self.debug("reroute_move", 2, "REJECT RerouteMove: No driver pin".into());
            return Ok(None);
        };
        if self.design.net_info().dont_touch_insts.contains(&inst) {
            self.debug("reroute_move", 2, format!("REJECT RerouteMove {pin}: {inst} is \"don't touch\""));
            return Ok(None);
        }
        let Some((net, special)) = self.design.pin_net(&pin) else {
            self.debug("reroute_move", 2, format!("REJECT RerouteMove {pin}: No net found for driver pin"));
            return Ok(None);
        };
        if special {
            self.debug("reroute_move", 2, format!("REJECT RerouteMove {pin}: Net is special"));
            return Ok(None);
        }
        if self.design.net_res_aware(&net) {
            self.debug("reroute_move", 2, format!("REJECT RerouteMove {pin}: Net is already resistance-aware routed"));
            return Ok(None);
        }
        let (resistance, estimated) = self.design.net_resistances(&net);
        let reduction = if resistance > 0.0 { (resistance - estimated) / resistance } else { 0.0 };
        if reduction < MIN_RESISTANCE_REDUCTION {
            let line = format!("REJECT RerouteMove {pin}: Expected resistance reduction {:.1}% below threshold {:.1}% ({resistance} -> {estimated} estimated)", 100.0 * reduction, 100.0 * MIN_RESISTANCE_REDUCTION);
            self.debug("reroute_move", 2, line);
            return Ok(None);
        }
        self.trk_attempt(&pin, Move::Reroute)?;
        self.design.reroute_net(&net).map_err(|e| Stop::refused("RSZ-GR", e))?;
        self.debug("reroute_move", 1, format!("ACCEPT RerouteMove {pin}: Rerouted net {net} (resistance {resistance} -> {estimated} estimated)"));
        Ok(Some(MoveResult { kind: Move::Reroute, count: 1, insts: vec![inst] }))
    }

    /// `tryRepairPathTarget` → `logRepairTarget`, then `tryRepairTarget`: each generator of the
    /// move sequence in order, until one's candidate is committed (`tryCandidateSequence`).
    fn try_repair_path_target(&mut self, view: &PathView, index: usize, changed: &mut i64, repairs_per_pass: i64) -> Result<bool, Stop> {
        let slack = self.target_slack;
        self.trk_violator(&view.stages[index].pin, slack, slack)?;
        Ok(self.try_repair_target(view, index, changed, repairs_per_pass, &[])?.is_some())
    }

    /// `tryRepairTarget`: the move types in `rejected` skipped (before `isApplicable`); the
    /// accepted move's type.
    fn try_repair_target(&mut self, view: &PathView, index: usize, changed: &mut i64, repairs_per_pass: i64, rejected: &[Move]) -> Result<Option<Move>, Stop> {
        let st = &view.stages[index];
        let line = format!("{} {} fanout = {} drvr_index = {index}", st.pin, st.cell.as_deref().unwrap_or("none"), st.fanout);
        self.debug("repair_setup", 3, line);
        for m in self.sequence.clone() {
            if rejected.contains(&m) || !self.is_applicable(m, st, index) {
                continue;
            }
            self.debug("repair_setup", 1, format!("Considering {} for {}", m.name(), st.pin));
            // `allowsBatchRepair`: SizeDownFanout repeats on the target until nothing is accepted
            // (`trySizeDownFanoutBatch`), each round on the timer the last move changed.
            if m == Move::SizeDownFanout {
                let mut accepted = false;
                while let Some(r) = self.size_down_fanout_move(view, index)? {
                    *changed += 1;
                    self.commit(r);
                    accepted = true;
                    self.retime_without_estimate()?;
                }
                if accepted {
                    return Ok(Some(Move::SizeDownFanout));
                }
                continue;
            }
            let result = match m {
                Move::SizeUp => self.size_up_move(view, index)?,
                Move::Unbuffer => self.unbuffer_move(view, index)?,
                Move::SwapPins => self.swap_pins_move(view, index)?,
                Move::Buffer => self.buffer_move(view, index)?,
                Move::Clone => self.clone_move(view, index)?,
                Move::SplitLoad => self.split_load_move(view, index)?,
                Move::SizeUpMatch => self.size_up_match_move(view, index)?,
                Move::VtSwap => self.vt_swap_move(view, index)?,
                Move::Reroute => self.reroute_move(view, index)?,
                Move::BufferToInverters => self.buffer_to_inverters_move(view, index)?,
                other => return Err(Stop::refused("RSZ-ABSENT", format!("{}: not modelled", other.name()))),
            };
            if let Some(r) = result {
                // repairProgressIncrement: an unbuffer or a buffer-to-inverters spends the pass's
                // whole budget.
                *changed += if matches!(r.kind, Move::Unbuffer | Move::BufferToInverters) { repairs_per_pass } else { 1 };
                let kind = r.kind;
                self.commit(r);
                return Ok(Some(kind));
            }
        }
        Ok(None)
    }

    /// `MoveGenerator::isApplicable` on a path driver target: SwapPins also needs a path index
    /// above 0; Buffer a fanout of 1 to 19 on a net it may buffer (`okToBufferNet`); SizeUpMatch a
    /// path index of 2 or more.
    fn is_applicable(&self, m: Move, st: &Stage, index: usize) -> bool {
        match m {
            Move::Buffer => buffer_fanout_applicable(st.fanout) && self.ok_to_buffer_net(&st.pin),
            Move::SizeUpMatch => index >= 2,
            // `RerouteGenerator::isApplicable`: a global router and its parasitics.
            Move::Reroute => self.design.global_routed(),
            _ => true,
        }
    }

    /// CloneGenerator (`resolveDriverTarget` with its rejections, the pending Buffer / SplitLoad
    /// guards, the moved loads, the half-driving cell, the centroid) → `CloneCandidate::applyClone`.
    fn clone_move(&mut self, view: &PathView, index: usize) -> Result<Option<MoveResult>, Stop> {
        let st = &view.stages[index];
        if st.fanout <= clone::CLONE_MIN_FANOUT {
            self.debug("clone_move", 2, format!("REJECT CloneMove {}: Fanout {} <= {} min fanout", st.pin, st.fanout, clone::CLONE_MIN_FANOUT));
            return Ok(None);
        }
        if !self.ok_to_buffer_net(&st.pin) {
            self.debug("clone_move", 2, format!("REJECT CloneMove {}: Not OK to buffer net", st.pin));
            return Ok(None);
        }
        let (Some(inst), Some(cell_name)) = (&st.inst, &st.cell) else { return Ok(None) };
        let Some(cell) = self.ctx.libs.link_cell(cell_name) else { return Ok(None) };
        if !clone::is_single_output_combinational(cell).map_err(|e| Stop::refused("RSZ-ABSENT", e))? {
            self.debug("clone_move", 2, format!("REJECT CloneMove {}: Not single output combinational", st.pin));
            return Ok(None);
        }
        let id = self.design.inst_id(inst);
        if self.committer.pending_insts.get(&Move::Buffer).is_some_and(|l| l.contains(&id)) {
            self.debug("clone_move", 2, format!("REJECT CloneMove {}: Has pending BufferMove", st.pin));
            return Ok(None);
        }
        if self.committer.pending_insts.get(&Move::SplitLoad).is_some_and(|l| l.contains(&id)) {
            self.debug("clone_move", 2, format!("REJECT CloneMove {}: Has pending SplitLoadMove", st.pin));
            return Ok(None);
        }
        let Some(fanouts) = st.fanout_slacks.clone() else { return Ok(None) };
        if fanouts.is_empty() {
            return Ok(None);
        }
        let info = self.design.net_info();
        let moved = clone::select_moved_loads(&fanouts, &|i| info.dont_touch_insts.contains(i));
        if moved.is_empty() {
            return Ok(None);
        }
        let swappable = self.ctx.sizing.swappable_cells(cell_name)?;
        let cands: Vec<&Cell> = swappable.iter().filter_map(|n| self.ctx.libs.link_cell(n)).collect();
        let dont_use = |n: &str| self.ctx.sizing.dont_use.contains(n);
        let clone_cell = clone::choose_clone_cell(cell, &cands, &dont_use, self.ctx.limits).map_err(|e| Stop::refused("RSZ-ABSENT", e))?;
        let d = self.design.as_design();
        let loc = clone::compute_clone_location(d.pin_location(&st.pin), &fanouts, &|p| d.pin_location(p));
        self.trk_attempt(&st.pin, Move::Clone)?;
        let clone_inst = self.design.clone_instance(inst, &clone_cell, loc, &moved).map_err(|e| Stop::error("RSZ-CLONE", e))?;
        self.debug("clone_move", 1, format!("ACCEPT CloneMove {}: ({cell_name}) -> {clone_inst} ({clone_cell})", st.pin));
        Ok(Some(MoveResult { kind: Move::Clone, count: 1, insts: vec![clone_inst, inst.clone()] }))
    }

    /// SplitLoadGenerator (`resolveDriverPin` with its rejections, the first half of the ranked
    /// fanouts but top-level ports, the lowest-drive buffer at the driver) →
    /// `SplitLoadCandidate::applySplitBuffer` (inserted before those loads, "split", IF_NEEDED;
    /// then `resizeToTargetSlew` on its output).
    fn split_load_move(&mut self, view: &PathView, index: usize) -> Result<Option<MoveResult>, Stop> {
        let st = &view.stages[index];
        if st.fanout <= clone::CLONE_MIN_FANOUT {
            self.debug("split_load_move", 2, format!("REJECT SplitLoadMove {}: Fanout {} <= {} min fanout", st.pin, st.fanout, clone::CLONE_MIN_FANOUT));
            return Ok(None);
        }
        if !self.ok_to_buffer_net(&st.pin) {
            self.debug("split_load_move", 2, format!("REJECT SplitLoadMove {}: Not OK to buffer net", st.pin));
            return Ok(None);
        }
        let Some(fanouts) = st.split_slacks.clone() else { return Ok(None) };
        if fanouts.is_empty() {
            return Ok(None);
        }
        // chooseSplitLoads: a PinSet (pin-id order).
        let info = self.design.net_info();
        let mut loads: Vec<String> = fanouts[..fanouts.len() / 2].iter().filter(|f| !f.top_port).map(|f| f.pin.clone()).collect();
        loads.sort_by_key(|p| info.pin_id.get(p).copied().unwrap_or(u64::MAX));
        loads.dedup();
        if loads.is_empty() {
            return Ok(None);
        }
        let d = self.design.as_design();
        let Some(net) = listed_net_name(d, &st.pin) else { return Ok(None) };
        let loc = d.pin_location(&st.pin);
        let cell = self.ctx.lowest_buffer.to_string();
        // A candidate (its estimate always legal): the attempt, before its apply.
        self.trk_attempt(&st.pin, Move::SplitLoad)?;
        let rep = match self.design.insert_buffer_before_loads(Some(&net), &loads, &cell, loc, "split", false, "IF_NEEDED") {
            Ok(r) => r,
            Err(_) => {
                self.debug("split_load_move", 2, format!("REJECT SplitLoadMove {}: Couldn't insert buffer", st.pin));
                return Ok(None);
            }
        };
        self.debug("split_load_move", 1, format!("ACCEPT SplitLoadMove {}: Inserted buffer {}", st.pin, rep.inst));
        self.resize_to_target_slew(&rep, &cell)?;
        Ok(Some(MoveResult { kind: Move::SplitLoad, count: 1, insts: vec![rep.inst] }))
    }

    fn resize_to_target_slew(&mut self, r: &crate::design::Repeater, cell: &str) -> Result<(), Stop> {
        resize_to_target_slew(self.ctx, self.design, r, cell).map(|_| ())
    }

    /// BufferGenerator → `BufferCandidate::apply`: `rebufferPin` (the passes in
    /// [`rebuffer::Rebuf::rebuffer_pin`], then `exportBufferTree`), accepted when it inserted
    /// anything.
    fn buffer_move(&mut self, view: &PathView, index: usize) -> Result<Option<MoveResult>, Stop> {
        let st = &view.stages[index];
        // BufferGenerator always makes its candidate: the attempt, before its apply.
        self.trk_attempt(&st.pin, Move::Buffer)?;
        let (count, inserted) = match st.rebuffer.clone() {
            None | Some(RebufProbe::Skip) => (0, Vec::new()),
            Some(RebufProbe::Warn(w)) => {
                self.report(w);
                (0, Vec::new())
            }
            Some(RebufProbe::Ready(probe)) => self.rebuffer_pin(&probe)?,
        };
        if count <= 0 {
            self.debug("buffer_move", 2, format!("REJECT BufferMove {}: Couldn't insert any buffers", st.pin));
            return Ok(None);
        }
        self.debug("buffer_move", 1, format!("ACCEPT BufferMove {}: Inserted {count} buffers", st.pin));
        let inst = st.inst.clone().unwrap_or_default();
        Ok(Some(MoveResult { kind: Move::Buffer, count, insts: touched_by_rebuffer(inst, inserted) }))
    }

    /// `Rebuffer::rebufferPin` with the net annotated: the passes, then the export.
    fn rebuffer_pin(&mut self, probe: &rebuffer::Probe) -> Result<(i64, Vec<String>), Stop> {
        let rctx = self.ctx.rebuffer.ok_or_else(|| Stop::refused("RSZ-ABSENT", "BufferMove without characterized buffers".into()))?;
        // The SDC network's pathName: a lone escape drops (`out\[12\]` prints `out[12]`).
        self.debug("rebuffer", 2, format!("driver {}", crate::repair_timing::sta_to_sdc(&probe.pin)));
        for w in &probe.warnings {
            self.report(w.clone());
        }
        let mut rb = rebuffer::Rebuf::new(rctx, probe, self.debug_level("rebuffer"));
        let chosen = rb.rebuffer_pin();
        for (level, line) in std::mem::take(&mut rb.trace) {
            match level {
                Some(l) => self.debug("rebuffer", l, line),
                None => self.report(line),
            }
        }
        if let Some(r) = rb.refused.take() {
            return Err(Stop::refused("RSZ-ORDER", r));
        }
        let chosen = chosen.map_err(|e| Stop::error("RSZ-REBUFFER", e))?;
        let Some(root) = chosen else { return Ok((0, Vec::new())) };
        let net = listed_net_name(self.design.as_design(), &probe.pin).ok_or_else(|| Stop::error("RSZ-REBUFFER", format!("{}: no net", probe.pin)))?;
        let mut count = 0i64;
        let mut inputs: HashMap<usize, String> = HashMap::new();
        let mut loads = Vec::new();
        let mut net = net;
        let mut inserted = Vec::new();
        self.export_buffer_tree(&rb.nodes, root, &mut net, &mut loads, &mut count, &mut inputs, "rebuffer", &mut inserted)?;
        self.debug("rebuffer", 2, "-------------------------------".into());
        Ok((count, inserted))
    }

    /// `exportBufferTree`'s bottom-up insertion: a load (not dont_touch) is a terminal of the
    /// parent; a buffer is inserted before its subtree's loads (on the ORIGINAL driver net, loads
    /// on other nets allowed) and its input becomes the parent's load.
    #[allow(clippy::too_many_arguments)]
    /// `net`: the original driver net (the reference's `Net*`), its name as it stands — a buffer
    /// before a port load names the new net after the port and renames this one.
    fn export_buffer_tree(&mut self, nodes: &[rebuffer::Node], n: usize, net: &mut String, current: &mut Vec<String>, count: &mut i64, inputs: &mut HashMap<usize, String>, base: &str, inserted: &mut Vec<String>) -> Result<(), Stop> {
        match nodes[n].kind.clone() {
            rebuffer::Kind::Wire { r } | rebuffer::Kind::Via { r, .. } => self.export_buffer_tree(nodes, r, net, current, count, inputs, base, inserted),
            rebuffer::Kind::Junction { r, r2 } => {
                self.export_buffer_tree(nodes, r, net, current, count, inputs, base, inserted)?;
                self.export_buffer_tree(nodes, r2, net, current, count, inputs, base, inserted)
            }
            rebuffer::Kind::Load { pin } => {
                if self.design.pin_dont_touch(&pin) {
                    self.debug("rebuffer", 3, format!("exportBufferTree: skipped load {pin} due to dont touch"));
                } else if !current.contains(&pin) {
                    current.push(pin);
                }
                Ok(())
            }
            rebuffer::Kind::Buffer { cell, r } => {
                let mut child = Vec::new();
                self.export_buffer_tree(nodes, r, net, &mut child, count, inputs, base, inserted)?;
                if child.is_empty() {
                    return Ok(());
                }
                // A PinSet: pin-id order.
                let info = self.design.net_info();
                child.sort_by_key(|p| info.pin_id.get(p).copied().unwrap_or(u64::MAX));
                let at = (nodes[n].x, nodes[n].y);
                let rep = self.design.insert_buffer_before_loads(Some(net.as_str()), &child, &cell, at, base, true, "ALWAYS").map_err(|e| Stop::error("RSZ-INSERT", e))?;
                *count += 1;
                // `exportBufferTree`'s `inserted_buffers`, in insertion order (OpenROAD #12398)
                inserted.push(rep.inst.clone());
                // the buffer's input is on the original net: its name now (renamed for a port load)
                if let Some(now) = listed_net_name(self.design.as_design(), &rep.input) {
                    *net = now;
                }
                self.debug("rebuffer", 3, format!("insert {} ({cell}) -> {} loads", rep.inst, child.len()));
                for p in &child {
                    self.debug("rebuffer", 3, format!("  load pin: {p}"));
                }
                inputs.insert(n, rep.input.clone());
                if !current.contains(&rep.input) {
                    current.push(rep.input);
                }
                Ok(())
            }
        }
    }

    /// SizeUpMatchGenerator (`resolveDriverTarget`, the previous driver with ONE wire fanout, a
    /// same-family stronger cell there) → `SizeUpMatchCandidate::apply`: the driver takes the
    /// previous driver's cell, if no fanin net's max capacitance suffers.
    fn size_up_match_move(&mut self, view: &PathView, index: usize) -> Result<Option<MoveResult>, Stop> {
        let st = &view.stages[index];
        let Some(inst) = &st.inst else {
            self.debug("size_up_match_move", 2, format!("REJECT SizeUpMatchMove {}: No driver instance", st.pin));
            return Ok(None);
        };
        if self.design.net_info().dont_touch_insts.contains(inst) {
            self.debug("size_up_match_move", 2, format!("REJECT SizeUpMatchMove {}: {inst} is \"don't touch\"", st.pin));
            return Ok(None);
        }
        if self.design.net_info().fixed_insts.contains(inst) {
            self.debug("size_up_match_move", 2, format!("REJECT SizeUpMatchMove {}: {inst} is fixed", st.pin));
            return Ok(None);
        }
        let cell = st.cell.clone().unwrap_or_default();
        if !self.ctx.sizing.masters.get(&cell).is_some_and(|m| m.logic_std) {
            self.debug("size_up_match_move", 2, format!("REJECT SizeUpMatchMove {}: {inst} isn't logic std cell", st.pin));
            return Ok(None);
        }
        let Some(curr) = self.ctx.libs.link_cell(&cell) else {
            self.debug("size_up_match_move", 2, format!("REJECT SizeUpMatchMove {}: No liberty cell found for {inst}", st.pin));
            return Ok(None);
        };
        // loadPreviousDriverPin: the path two stages back.
        let Some(prev) = index.checked_sub(2).map(|k| &view.stages[k]) else {
            self.debug("size_up_match_move", 2, format!("REJECT SizeUpMatchMove {}: No previous driver pin", st.pin));
            return Ok(None);
        };
        // hasSingleStageFanout: its wire fanout — counted only until it passes 1, so a rejection
        // always reports 2. NO wire fanout passes: a half adder's SN reached through CON has its
        // input pin two stages back (no wire out-edge), which goes on to selectReplacement — its own
        // cell, so nothing, silently. ("No previous driver vertex" is a pin with no vertex: none
        // on a path.)
        if prev.fanout > 1 {
            self.debug("size_up_match_move", 2, format!("REJECT SizeUpMatchMove {}: Previous driver fanout 2 > 1", st.pin));
            return Ok(None);
        }
        // selectReplacement: the previous driver's cell when it is the same family (buffer or
        // inverter) and drives stronger (`bufferDriveResistance`).
        let Some(prev_cell) = prev.cell.as_deref().filter(|c| *c != cell).and_then(|c| self.ctx.libs.link_cell(c)) else { return Ok(None) };
        let same_family = (prev_cell.is_buffer() && curr.is_buffer()) || (prev_cell.is_inverter() && curr.is_inverter());
        let r = |c: &Cell| c.buffer_ports().map_or(0.0, |(_, o)| c.drive_resistance(&o.name));
        if !same_family || r(prev_cell) >= r(curr) {
            return Ok(None);
        }
        let to = prev_cell.name.clone();
        // The candidate: the attempt, before its apply (the max-capacitance check is the apply's).
        self.trk_attempt(&st.pin, Move::SizeUpMatch)?;
        if !replacement_preserves_max_cap(self.ctx.libs, &cell, &to, &st.fanin_caps) {
            self.debug("size_up_match_move", 2, format!("REJECT SizeUpMatchMove {}: Couldn't replace {cell} -> {to}", st.pin));
            return Ok(None);
        }
        self.design.swap_master(inst, &to).map_err(|e| Stop::error("RSZ-REPLACE", e))?;
        self.debug("size_up_match_move", 1, format!("ACCEPT SizeUpMatchMove {}: Replaced {cell} -> {to}", st.pin));
        Ok(Some(MoveResult { kind: Move::SizeUpMatch, count: 1, insts: vec![inst.clone()] }))
    }

    /// `Resizer::okToBufferNet(driver)`: the design's test, and `isPlacedNet` on the driver's net
    /// (`!placed_net_ || placed_net_(net)`: under the placer's predicate, a SIGNAL or CLOCK net).
    fn ok_to_buffer_net(&self, drvr_pin: &str) -> bool {
        self.design.ok_to_buffer_net(drvr_pin) && self.design.as_design().pin_net(drvr_pin).is_none_or(|(net, _)| crate::timing::is_placed_net(self.design.net_info(), &net, self.args.placed_nets))
    }

    /// `MoveCommitter::commit` of an accepted candidate: recorded, and kept in the open level.
    fn commit(&mut self, r: MoveResult) {
        let ids: Vec<u32> = r.insts.iter().map(|i| &**i).map(|i| self.design.inst_id(i)).collect();
        self.committer.record(&r, &ids);
        if let Some(level) = self.committer.levels.last_mut() {
            level.push((r, ids));
        }
    }

    /// `VtSwapGenerator::selectPathBestCell` → `VtSwapCandidate::applyReplacement`: the path driver's
    /// instance, with two VT categories or more, not dont_touch, a logic standard cell; the best
    /// VT-equivalent cell (`selectBetterRfDriveVtCell`); refused by the max-capacitance guard, else
    /// `replaceCell`.
    fn vt_swap_move(&mut self, view: &PathView, index: usize) -> Result<Option<MoveResult>, Stop> {
        let st = &view.stages[index];
        let (Some(inst), Some(cell)) = (&st.inst, &st.cell) else { return Ok(None) };
        if self.design.net_info().dont_touch_insts.contains(inst) || !self.ctx.sizing.masters.get(cell).is_some_and(|m| m.logic_std) || !self.ctx.sizing.can_vt_swap(cell, self.ctx.vt_category_count) {
            return Ok(None);
        }
        let Some(best) = select_better_rf_drive_vt_cell(self.ctx, cell) else { return Ok(None) };
        // The candidate: the attempt, before its apply (the max-capacitance guard is the apply's).
        self.trk_attempt(&st.pin, Move::VtSwap)?;
        if !replacement_preserves_max_cap(self.ctx.libs, cell, &best, &st.fanin_caps) {
            self.debug("vt_swap_move", 2, format!("REJECT VTSwapMove {}: {cell} -> {best} violates max capacitance", st.pin));
            return Ok(None);
        }
        self.design.swap_master(inst, &best).map_err(|e| Stop::error("RSZ-REPLACE", e))?;
        self.debug("vt_swap_move", 1, format!("ACCEPT VTSwapMove {}: {cell} -> {best}", st.pin));
        Ok(Some(MoveResult { kind: Move::VtSwap, count: 1, insts: vec![inst.clone()] }))
    }

    /// SizeUpGenerator → SizeUpCandidate::apply (`Resizer::replaceCell`).
    fn size_up_move(&mut self, view: &PathView, index: usize) -> Result<Option<MoveResult>, Stop> {
        let st = &view.stages[index];
        let Some(m) = size_up(self.ctx, self.design.as_design(), view, index)? else { return Ok(None) };
        self.trk_attempt(&st.pin, Move::SizeUp)?;
        self.design.swap_master(&m.inst, &m.to).map_err(|e| Stop::error("RSZ-REPLACE", e))?;
        self.debug("size_up_move", 1, format!("ACCEPT SizeUpMove {}: {} -> {}", st.pin, m.from, m.to));
        Ok(Some(MoveResult { kind: Move::SizeUp, count: 1, insts: vec![m.inst] }))
    }

    /// `SizeDownFanoutGenerator::generate` → the first candidate → `SizeDownFanoutCandidate::apply`
    /// (`replaceCell`): the driver's wire fanouts not yet sized down, by slack (greatest first, then
    /// name); each load a logic standard cell, not dont_touch, stepped down ONE size — the largest
    /// input capacitance below its own, no larger area (equal caps: the last ranked) — within its
    /// outputs' cap and slew limits and its delay budget (a register: its worst output slack; else
    /// the lesser of its own and its worst input's).
    fn size_down_fanout_move(&mut self, view: &PathView, index: usize) -> Result<Option<MoveResult>, Stop> {
        let st = view.stages[index].clone();
        let (Some(drvr_cell), Some(drvr_port)) = (st.cell.clone(), st.port.clone()) else { return Ok(None) };
        let ctx = self.ctx;
        let Some(dc) = ctx.libs.link_cell(&drvr_cell) else { return Ok(None) };
        let drvr_res = dc.drive_resistance(&drvr_port);
        self.debug("size_down_fanout_move", 2, format!("sizing down for crit fanout {}", st.pin));
        let fanouts = self.size_down_fanout_loads(&st.pin)?;
        // Fanouts already sized down (`hasMoves`), then by slack, greater first, then by name.
        let mut fanouts: Vec<SdfLoad> = fanouts.into_iter().filter(|f| f.inst.as_deref().is_none_or(|i| !self.committer.has_moves(Move::SizeDownFanout, self.design.inst_id(i)))).collect();
        crate::order::libcxx_sort_by(&mut fanouts, |a, b| a.slack > b.slack || (a.slack == b.slack && a.pin < b.pin));
        for f in &fanouts {
            let line = format!(" fanout {} slack: {} drvr slack: {}", f.pin, self.ds(f.slack, 3), self.ds(self.target_slack, 3));
            self.debug("size_down_fanout_move", 2, line);
        }
        let mut candidates: Vec<(SdfLoad, String)> = Vec::new();
        for f in fanouts {
            // `resolveLoadContext`.
            let (Some(load_inst), Some(cell_name), Some(port)) = (f.inst.clone(), f.cell.clone(), f.port.clone()) else { continue };
            let Some(cell) = ctx.libs.link_cell(&cell_name) else { continue };
            // ⚠️ `dontTouch(load_inst)` is the instance's alone; this also reads the pin's net.
            if self.design.pin_dont_touch(&f.pin) || self.design.net_info().fixed_insts.contains(&load_inst) || !ctx.sizing.masters.get(&cell_name).is_some_and(|m| m.logic_std) {
                continue;
            }
            let scene_cell = ctx.libs.scene_cell(0, &cell_name).unwrap_or(cell);
            let Some(input_cap) = port_capacitance(scene_cell, &port) else { continue };
            // `computeDelayBudget`.
            let sequential = !cell.sequentials.is_empty() || cell.has_seq_bank;
            let budget = if sequential {
                self.debug("size_down_fanout_move", 4, format!(" Sequential element: using worst output slack: {} (pin slack: {})", self.ds(f.worst_output_slack, 3), self.ds(f.slack, 3)));
                f.worst_output_slack
            } else {
                let b = crate::rebuffer::std_min(f.slack, f.worst_input_slack);
                self.debug("size_down_fanout_move", 4, format!(" Combinational gate: using worst input slack: {} (pin slack: {}, worst input: {})", self.ds(b, 3), self.ds(f.slack, 3), self.ds(f.worst_input_slack, 3)));
                b
            };
            // `rankSwappableCells`.
            let mut swaps: Vec<String> = if cell.is_buffer() {
                if ctx.fast_buffers.contains(&cell_name) {
                    let mut v: Vec<String> = ctx.fast_buffers.to_vec();
                    // `getFastBufferSizes`: by area, then cell id (⚠️ name here: no tie in the corpus).
                    v.sort_by(|a, b| {
                        let (ca, cb) = (ctx.libs.link_cell(a).map_or(0.0, |c| c.area), ctx.libs.link_cell(b).map_or(0.0, |c| c.area));
                        ca.partial_cmp(&cb).unwrap_or(std::cmp::Ordering::Equal).then_with(|| a.cmp(b))
                    });
                    v
                } else {
                    Vec::new()
                }
            } else {
                ctx.sizing.swappable_cells(&cell_name)?
            };
            if swaps.len() > 1 {
                let key = |n: &str| -> Option<(f32, f32)> {
                    let c = ctx.libs.scene_cell(0, n).or_else(|| ctx.libs.link_cell(n))?;
                    Some((port_capacitance(c, &port)?, worst_intrinsic_delay(c, &port)))
                };
                crate::order::libcxx_sort_by(&mut swaps, |a, b| match (key(a), key(b)) {
                    (Some((c1, i1)), Some((c2, i2))) => (c1, i2) < (c2, i1),
                    (x, _) => x.is_some(),
                });
            }
            let names: Vec<String> = swaps.iter().map(|s| if *s == cell_name { format!("*{s}*") } else { s.clone() }).collect();
            self.debug("size_down_fanout_move", 3, format!("size_down_fanout fanout {} swaps={}", f.pin, names.join(" ")));
            for o in &f.outputs {
                let delay = gate_delay(ctx.sizing, scene_cell, &o.port, o.cap);
                let line = format!(" current {}->{} gate={cell_name} delay={} cap={} slew={} slack={}", f.pin, o.pin, self.ds(delay, 3), crate::repair_timing::fmt_float(o.cap), self.ds(o.slew, 3), self.ds(f.slack, 3));
                self.debug("size_down_fanout_move", 4, line);
            }
            // `selectReplacementCell`: one step down.
            let cap_of = |n: &str| ctx.libs.scene_cell(0, n).or_else(|| ctx.libs.link_cell(n)).and_then(|c| port_capacitance(c, &port)).unwrap_or(INF);
            let mut step: Option<String> = None;
            let mut step_cap = -1.0f32;
            for s in &swaps {
                if *s == cell_name {
                    continue;
                }
                let c = cap_of(s);
                let area = ctx.libs.link_cell(s).map_or(INF, |c| c.area);
                if c < input_cap && c >= step_cap && area <= cell.area {
                    step_cap = c;
                    step = Some(s.clone());
                }
            }
            let replacement = match step {
                Some(s) if !self.sdf_violates_output_limits(&s, &f) && self.sdf_fits_budget(&s, &f, &cell_name, &port, input_cap, drvr_res, budget, sequential) => Some(s),
                _ => None,
            };
            match replacement {
                Some(r) => candidates.push((f, r)),
                None => {
                    let line = format!("REJECT SizeDownFanoutMove {} -> {}: ({cell_name} -> none) slack={}", st.pin, f.pin, self.ds(f.slack, 3));
                    self.debug("size_down_fanout_move", 3, line);
                }
            }
        }
        if candidates.is_empty() {
            self.debug("size_down_fanout_move", 2, format!("REJECT SizeDownFanoutMove {}: Couldn't size down any gates", st.pin));
            return Ok(None);
        }
        // `tryCandidateSequence`: the first candidate (every estimate is legal).
        let (f, to) = candidates.swap_remove(0);
        self.trk_attempt(&st.pin, Move::SizeDownFanout)?;
        let inst = f.inst.clone().expect("a load instance");
        let from = f.cell.clone().expect("a load cell");
        self.design.swap_master(&inst, &to).map_err(|e| Stop::error("RSZ-REPLACE", e))?;
        let line = format!("ACCEPT SizeDownFanoutMove {} -> {}: ({from} -> {to}) slack={}", st.pin, f.pin, self.ds(f.slack, 3));
        self.debug("size_down_fanout_move", 3, line);
        Ok(Some(MoveResult { kind: Move::SizeDownFanout, count: 1, insts: vec![inst] }))
    }

    /// `violatesOutputLimits`: the replacement's output port missing, over its cap limit at the
    /// output's load, or over its slew limit at the Elmore-scaled slew.
    fn sdf_violates_output_limits(&mut self, cell: &str, f: &SdfLoad) -> bool {
        let ctx = self.ctx;
        let Some(c) = ctx.libs.link_cell(cell) else { return true };
        for o in &f.outputs {
            let Some(p) = c.port(&o.port) else { return true };
            if let Some(max_cap) = p.max_capacitance.filter(|&m| m > 0.0 && o.cap > m) {
                self.debug("opt_moves", 2, format!("  skip based on max cap {} gate={cell} cap={} max_cap={}", o.pin, crate::repair_timing::fmt_float(o.cap), crate::repair_timing::fmt_float(max_cap)));
                return true;
            }
            let new_slew = o.slew_factor * c.drive_resistance(&o.port) * o.cap;
            let lib = ctx.libs.scene_library(0, cell).or_else(|| ctx.libs.default_library());
            if let Some(lib) = lib {
                let (max_slew, exists) = crate::timing::find_slew_limit(lib, p.direction, p.max_transition, ctx.limits);
                {
                    if exists && new_slew > max_slew {
                        self.debug("opt_moves", 2, format!("  skip based on max slew {} gate={cell} slew={} max_slew={}", o.pin, crate::repair_timing::fmt_float(new_slew), crate::repair_timing::fmt_float(max_slew)));
                        return true;
                    }
                }
            }
        }
        false
    }

    /// `fitsDelayBudget`: the worst output's delay change (with the driver's change from the
    /// smaller load, but for a register) against the budget — over a positive budget, or any
    /// increase against a negative one.
    #[allow(clippy::too_many_arguments)]
    fn sdf_fits_budget(&mut self, cell: &str, f: &SdfLoad, cur: &str, port: &str, input_cap: f32, drvr_res: f32, budget: f32, sequential: bool) -> bool {
        let ctx = self.ctx;
        let Some(c) = ctx.libs.scene_cell(0, cell).or_else(|| ctx.libs.link_cell(cell)) else { return false };
        let new_cap = port_capacitance(c, port).unwrap_or(INF);
        let drvr_delta = -drvr_res * (input_cap - new_cap);
        let cur_cell = ctx.libs.scene_cell(0, cur).or_else(|| ctx.libs.link_cell(cur));
        let mut worst_change = -INF;
        let mut first_new = 0.0f32;
        for (k, o) in f.outputs.iter().enumerate() {
            let new_delay = gate_delay(ctx.sizing, c, &o.port, o.cap);
            let old_delay = cur_cell.map_or(0.0, |cc| gate_delay(ctx.sizing, cc, &o.port, o.cap));
            if k == 0 {
                first_new = new_delay;
            }
            let change = if sequential { new_delay - old_delay } else { new_delay + drvr_delta - old_delay };
            worst_change = crate::rebuffer::std_max(worst_change, change);
        }
        let first_old = f.outputs.first().and_then(|o| cur_cell.map(|cc| gate_delay(ctx.sizing, cc, &o.port, o.cap))).unwrap_or(0.0);
        let first_pin = f.outputs.first().map_or(String::new(), |o| o.pin.clone());
        let body = format!(
            "{}->{first_pin} gate={cell} drvr_delta {} + new_delay {} - old_delay {} < slack {} ({} < {})",
            f.pin,
            self.ds(drvr_delta, 3),
            self.ds(first_new, 3),
            self.ds(first_old, 3),
            self.ds(budget, 3),
            self.ds(worst_change, 3),
            self.ds(budget, 3)
        );
        self.debug("size_down_fanout_move", 4, format!(" new delay {body}"));
        let violates = (budget > 0.0 && worst_change > budget) || (budget < 0.0 && worst_change > 0.0);
        if violates {
            self.debug("size_down_fanout_move", 4, format!(" skip based on delay {body}"));
        }
        !violates
    }

    /// The driver's wire fanouts as SizeDownFanout reads them: the timer brought up to date with
    /// the edits, the parasitics NOT estimated again (the generator reads the timer as it stands).
    fn size_down_fanout_loads(&mut self, drvr: &str) -> Result<Vec<SdfLoad>, Stop> {
        let edits = self.design.take_timer_edits();
        let ctx = self.ctx;
        let design = self.design.as_design();
        timed_all(ctx, design, &mut self.timer, edits, |gs, ss, _| {
            let (g, s) = (&gs[0], &ss[0]);
            let par = design.parasitics(0);
            let Some(dv) = vertex_at(g, drvr, true) else { return Ok(Vec::new()) };
            let vertex_of = |name: &str, drv: bool| (0..g.vertices.len()).position(|x| g.vname(x) == name && g.vertices[x].is_driver == drv).or_else(|| (0..g.vertices.len()).position(|x| g.vname(x) == name));
            let mut out = Vec::new();
            for &e in g.out_edges[dv].iter().rev() {
                if !matches!(g.edges[e].kind, EdgeKind::Wire) {
                    continue;
                }
                let fv = g.edges[e].to;
                let x = &g.vertices[fv];
                let (inst, k) = match &x.conn {
                    vyges_sta::netlist::Conn::Inst(k, _) => (Some(g.netlist.insts[*k].0.clone()), Some(*k)),
                    vyges_sta::netlist::Conn::Port(_) => (None, None),
                };
                let mut load = SdfLoad { pin: g.vname(fv), inst, cell: x.cell.as_deref().map(str::to_string), port: x.port().map(str::to_string), slack: s.slack_of(fv, MAX, None), worst_input_slack: INF, worst_output_slack: INF, outputs: Vec::new() };
                if let (Some(k), Some(cell)) = (k, x.cell.as_deref().and_then(|c| ctx.libs.link_cell(c))) {
                    for p in ctx.master_pins.get(&g.netlist.insts[k].1).map_or(&[][..], |v| v.as_slice()) {
                        let Some(port) = cell.port(p) else { continue };
                        let name = g.netlist.pin_name(&vyges_sta::netlist::Conn::Inst(k, p.clone()));
                        match port.direction {
                            vyges_sta::liberty::Direction::Input => {
                                if let Some(v) = vertex_of(&name, true) {
                                    load.worst_input_slack = crate::rebuffer::std_min(load.worst_input_slack, s.slack_of(v, MAX, None));
                                }
                            }
                            vyges_sta::liberty::Direction::Output => {
                                let Some(v) = vertex_of(&name, false) else { continue };
                                load.worst_output_slack = crate::rebuffer::std_min(load.worst_output_slack, s.slack_of(v, MAX, None));
                                let cap = g.load_cap(v, par);
                                let slew = g.slew[v][0][MAX].max(g.slew[v][1][MAX]);
                                let res = cell.drive_resistance(p);
                                let slew_factor = if res <= 0.0 || cap <= 0.0 { 0.0 } else { slew / (res * cap) };
                                load.outputs.push(SdfOutput { pin: name, port: p.clone(), cap, slew, slew_factor });
                            }
                            _ => {}
                        }
                    }
                }
                out.push(load);
            }
            Ok(out)
        })
    }

    /// `UnbufferGenerator::generate` (`isEligible`, its guards in order) → `UnbufferCandidate::apply`
    /// (`Resizer::removeBuffer`).
    fn unbuffer_move(&mut self, view: &PathView, index: usize) -> Result<Option<MoveResult>, Stop> {
        let st = &view.stages[index];
        self.debug("unbuffer_move", 4, format!("checking unbuffer eligibility for {}", st.pin));
        let r = match &st.unbuffer {
            None => return Ok(None),
            Some(unbuffer::Verdict::NoDriverContext) => {
                self.debug("unbuffer_move", 4, format!("buffer target {} is not removable because driver context did not resolve", st.pin));
                return Ok(None);
            }
            Some(unbuffer::Verdict::NoPathContext) => {
                let inst = st.inst.clone().unwrap_or_default();
                self.debug("unbuffer_move", 4, format!("buffer {} is not removed because path context did not resolve", network_name(&inst, self.ctx.hierarchy)));
                return Ok(None);
            }
            Some(unbuffer::Verdict::Resolved(r)) => (**r).clone(),
        };
        if let Some(why) = self.committer.blocking_buffer_removal(self.design.inst_id(&r.inst)) {
            self.debug("unbuffer_move", 4, format!("buffer {} is not removed because {why}", network_name(&r.inst, self.ctx.hierarchy)));
            return Ok(None);
        }
        // passesFanoutGuard, then passesCapGuard.
        if let Some(reject) = r.fanout_reject.as_ref().or(r.cap_reject.as_ref()) {
            self.debug("unbuffer_move", 2, reject.clone());
            return Ok(None);
        }
        for l in &r.slack_lines {
            self.debug("remove_buffer", 1, l.clone());
        }
        if !r.slack_ok {
            self.debug("unbuffer_move", 4, format!("buffer {} is not removed because estimated slack is not OK", network_name(&r.inst, self.ctx.hierarchy)));
            return Ok(None);
        }
        if !self.can_remove_buffer(&r) {
            self.debug("unbuffer_move", 4, format!("buffer {} is not removed because canRemoveBuffer rejected it", network_name(&r.inst, self.ctx.hierarchy)));
            return Ok(None);
        }
        // UnbufferCandidate::apply → removeBuffer.
        self.trk_attempt(&st.pin, Move::Unbuffer)?;
        self.debug("repair_setup", 3, format!("remove_buffer {} ({})", r.inst, r.cell));
        // `name(net)` of each side, as the nets stand before the removal.
        let (in_name, out_name) = (self.net_display_name(&r.inst, &r.in_port), self.net_display_name(&r.inst, &r.out_port));
        let removed = self.design.remove_buffer(&r.inst, &r.in_port, &r.out_port).map_err(|e| Stop::error("RSZ-0168", e))?;
        // `name(net)`, `pathName(buffer)`, `name(net)`.
        let h = self.ctx.hierarchy;
        let in_name = in_name.unwrap_or_else(|| network_name(&removed.in_net, h).to_string());
        let out_name = out_name.unwrap_or_else(|| network_name(&removed.out_net, h).to_string());
        self.debug("remove_buffer", 1, format!("remove_buffer {in_name} (input net) - {} ({}) - {out_name} (output net)", r.inst, r.cell));
        Ok(Some(MoveResult { kind: Move::Unbuffer, count: 1, insts: vec![r.inst] }))
    }

    /// `BufferToInvertersGenerator::generate` → `BufferToInvertersCandidate::apply`: the path's
    /// buffer (path index 2 or more) not claimed by another move and passing `canRemoveBuffer`
    /// (dont_touch and fixed honoured), replaced by two inverters of [`pick_inverter`]'s cell at
    /// [`inverter_points`] between the previous driver and the load centroid.
    fn buffer_to_inverters_move(&mut self, view: &PathView, index: usize) -> Result<Option<MoveResult>, Stop> {
        let st = &view.stages[index];
        // `canBePathDriver() && path_index >= 2`: every target here is a path driver.
        if index < 2 {
            return Ok(None);
        }
        let (Some(inst), Some(cell_name)) = (&st.inst, &st.cell) else { return Ok(None) };
        let Some(cell) = self.ctx.libs.link_cell(cell_name).filter(|c| c.is_buffer()) else { return Ok(None) };
        let h = self.ctx.hierarchy;
        if let Some(why) = self.committer.blocking_buffer_removal(self.design.inst_id(inst)) {
            self.debug("buffer_to_inverters_move", 4, format!("Buffer {} is not inv-buffered because {why}", network_name(inst, h)));
            return Ok(None);
        }
        let Some((in_port, out_port)) = cell.buffer_ports().map(|(i, o)| (i.name.clone(), o.name.clone())) else { return Ok(None) };
        if !self.design.can_remove_buffer(inst, &in_port, &out_port) {
            self.debug("buffer_to_inverters_move", 4, format!("Buffer {} is not inv-buffered because canRemoveBuffer rejected it", network_name(inst, h)));
            return Ok(None);
        }
        let Some((inv, inv_in, inv_out)) = pick_inverter(self.ctx.libs, self.ctx.sizing.dont_use, cell) else {
            self.debug("buffer_to_inverters_move", 4, format!("Buffer {} has no usable inverter replacement", network_name(inst, h)));
            return Ok(None);
        };
        // `tryCandidateSequence`: the default estimate is legal; the attempt, then the commit.
        self.trk_attempt(&st.pin, Move::BufferToInverters)?;
        // apply: the previous driver (`prevDriverPath`), the buffer, the output net's loads.
        let drvr_loc = self.design.pin_location(&view.stages[index - 2].pin);
        let buffer_loc = self.design.inst_location(inst);
        let loads: Vec<(i32, i32)> = self.output_net_loads(inst, &out_port).iter().map(|p| self.design.pin_location(p)).collect();
        let locs = inverter_points(drvr_loc, load_centroid(&loads, buffer_loc));
        let Some((_inv1, _inv2)) = self.design.buffer_to_inverters(inst, &in_port, &out_port, &inv, &inv_in, &inv_out, locs).map_err(|e| Stop::error("RSZ-0168", e))? else { return Ok(None) };
        self.debug("buffer_to_inverters_move", 1, format!("ACCEPT BufferToInvertersMove: Replaced buffer {} with two {inv} inverters", network_name(inst, h)));
        Ok(Some(MoveResult { kind: Move::BufferToInverters, count: 1, insts: vec![_inv1, _inv2] }))
    }

    /// `connectedPinIterator(net)` filtered by `isLoad`: the leaf input (or bidirectional) pins and
    /// the top output (or inout) ports on the flat net of `inst/port`.
    fn output_net_loads(&self, inst: &str, port: &str) -> Vec<String> {
        let nl = self.design.netlist();
        let Some(k) = nl.insts.iter().map(|i| &**i).position(|(n, _)| n == inst) else { return Vec::new() };
        let Some(net) = nl.nets.iter().find(|n| n.pins.iter().any(|c| matches!(c, vyges_sta::netlist::Conn::Inst(i, p) if *i == k && p == port))) else { return Vec::new() };
        net.pins
            .iter()
            .filter(|c| match c {
                vyges_sta::netlist::Conn::Inst(i, p) => self.ctx.libs.link_cell(&nl.insts[*i].1).and_then(|c| c.port(p)).is_some_and(|p| matches!(p.direction, vyges_sta::liberty::Direction::Input | vyges_sta::liberty::Direction::Bidirect)),
                vyges_sta::netlist::Conn::Port(j) => matches!(nl.ports[*j].1, vyges_sta::netlist::PortDir::Output | vyges_sta::netlist::PortDir::Inout),
            })
            .map(|c| nl.pin_name(c))
            .collect()
    }

    /// `dbNetwork::name(Net*)` of the flat net on `inst/port`: its first output iterm (net pin
    /// order) decides the module prefix removed (`db_net_name`).
    fn net_display_name(&self, inst: &str, port: &str) -> Option<String> {
        let nl = self.design.netlist();
        let k = nl.insts.iter().map(|i| &**i).position(|(n, _)| n == inst)?;
        let net = nl.nets.iter().find(|n| n.pins.iter().any(|c| matches!(c, vyges_sta::netlist::Conn::Inst(i, p) if *i == k && p == port)))?;
        let first_output = net.pins.iter().find_map(|c| match c {
            vyges_sta::netlist::Conn::Inst(i, p) => {
                let cell = self.ctx.libs.link_cell(&nl.insts[*i].1)?;
                (cell.port(p)?.direction == vyges_sta::liberty::Direction::Output).then(|| nl.pin_name(c))
            }
            vyges_sta::netlist::Conn::Port(_) => None,
        });
        Some(crate::repair_timing::db_net_name(&net.name, first_output.as_deref(), self.ctx.hierarchy))
    }

    /// `SwapPinsGenerator::generate` (`resolveDriverContext`: a liberty driver port of a cell that
    /// is neither buffer nor inverter; the dont_touch and already-swapped guards; `loadInputPort`;
    /// [`swap_pins::select_swap_port`]), the estimate (legal when strictly faster), then
    /// `SwapPinsCandidate::apply` → `Resizer::swapPins`.
    fn swap_pins_move(&mut self, view: &PathView, index: usize) -> Result<Option<MoveResult>, Stop> {
        let st = &view.stages[index];
        let (Some(inst), Some(cell_name), Some(drvr_port)) = (&st.inst, &st.cell, &st.port) else { return Ok(None) };
        let Some(cell) = self.ctx.libs.link_cell(cell_name).filter(|c| c.port(drvr_port).is_some()) else { return Ok(None) };
        if cell.is_buffer() || cell.is_inverter() {
            return Ok(None);
        }
        if self.design.net_info().dont_touch_insts.contains(inst) {
            self.debug("swap_pins_move", 2, format!("REJECT SwapPinsMove {}: {inst} is \"don't touch\"", st.pin));
            return Ok(None);
        }
        if self.committer.has_moves(Move::SwapPins, self.design.inst_id(inst)) {
            self.debug("swap_pins_move", 2, format!("REJECT SwapPinsMove {}: Already swapped {inst}", st.pin));
            return Ok(None);
        }
        // loadInputPort: the arc's from-port, not an output.
        let Some(input_port) = st.in_port.as_deref().filter(|p| cell.port(p).is_some_and(|q| q.direction != vyges_sta::liberty::Direction::Output)) else { return Ok(None) };
        let tgt = self.ctx.sizing.tgt_slews;
        let in_slew = |port: &str, rf: usize| st.in_slews.iter().find(|(p, _)| p == port).map_or(tgt[rf], |(_, s)| s[rf]);
        // The target's scene (`activeScene`): the stage's load and input slews are read there
        // (the path's scene), and each arc's delay model is that scene's.
        let scene_cell = self.ctx.libs.scene_cell(view.scene, cell_name).unwrap_or(cell);
        let picked = swap_pins::select_swap_port(cell, scene_cell, drvr_port, input_port, st.load_cap, &in_slew).map_err(|e| Stop::refused("RSZ-ABSENT", e))?;
        let Some((swap_port, current_delay, swap_delay)) = picked else { return Ok(None) };
        // SwapPinsCandidate::estimate: legal when the swap is faster. (Redundant after a strict
        // selection — a different port is only ever strictly faster — so a mutant relaxing it to
        // `< 0` is equivalent and survives; kept as the reference has it.)
        if current_delay - swap_delay <= 0.0 {
            return Ok(None);
        }
        self.trk_attempt(&st.pin, Move::SwapPins)?;
        self.debug("swap_pins_move", 1, format!("ACCEPT SwapPinsMove {}: Cell {cell_name}, pins {input_port} <-> {swap_port}", st.pin));
        match self.design.swap_pins(inst, input_port, &swap_port).map_err(|e| Stop::error("RSZ-SWAP", e))? {
            PinSwap::DontTouch(net) => {
                self.debug("swap_pins_move", 2, format!("REJECT SwapPinsMove {inst}: Net {net} is \"don't touch\""));
                Ok(None)
            }
            PinSwap::Swapped | PinSwap::NoNet => Ok(Some(MoveResult { kind: Move::SwapPins, count: 1, insts: vec![inst.clone()] })),
        }
    }

    /// `Resizer::canRemoveBuffer(buffer, true)`: a logic standard cell that is a buffer (the probe
    /// resolved a buffer), then the database's checks. No SDC command names an instance pin, an
    /// instance or a net here (`isConstrained`): those commands are refused when the SDC is read.
    fn can_remove_buffer(&self, r: &unbuffer::Resolved) -> bool {
        self.ctx.sizing.masters.get(&r.cell).is_some_and(|m| m.logic_std) && self.design.can_remove_buffer(&r.inst, &r.in_port, &r.out_port)
    }

    /// `MoveCommitter::beginJournal`.
    fn begin_journal(&mut self) -> Result<(), Stop> {
        self.design.begin_journal().map_err(|e| Stop::error("RSZ-JOURNAL", e))?;
        self.committer.levels.push(Vec::new());
        if let Some(m) = self.moves.as_mut() {
            m.begin_journal();
        }
        Ok(())
    }

    /// `MoveCommitter::commitJournal` (its `updateParasiticsAndTiming` finds nothing invalid: the
    /// pass re-timed after its edits): the level merged into its parent, or at the outermost the
    /// pending moves committed.
    fn commit_journal(&mut self) -> Result<(), Stop> {
        let Some(top) = self.committer.levels.pop() else { return Ok(()) };
        self.design.commit_journal().map_err(|e| Stop::error("RSZ-JOURNAL", e))?;
        // The tracker mirrors it: an outermost commit finalizes the level's moves.
        if let Some(m) = self.moves.as_mut() {
            m.commit_journal();
        }
        match self.committer.levels.last_mut() {
            Some(parent) => parent.extend(top),
            None => {
                // acceptPendingMoves → commitTrackedMoves.
                self.committer.accept_pending();
                if let Some(m) = self.moves.as_mut() {
                    m.commit_moves();
                }
            }
        }
        Ok(())
    }

    /// `MoveCommitter::restoreJournal`: this level's edits undone and its moves unrecorded; then
    /// the timer again when the level had any edit.
    fn restore_journal(&mut self, want: &[String]) -> Result<(), Stop> {
        let Some(top) = self.committer.levels.pop() else { return Ok(()) };
        let had_changes = self.design.restore_journal().map_err(|e| Stop::error("RSZ-JOURNAL", e))?;
        // The tracker mirrors it: the level's moves rejected.
        if let Some(m) = self.moves.as_mut() {
            m.restore_journal();
        }
        for (r, ids) in &top {
            self.committer.unrecord(r, ids);
        }
        if had_changes {
            self.retime(want)?;
        }
        // The outermost restore: rejectTrackedMoves.
        if self.committer.levels.is_empty() {
            if let Some(m) = self.moves.as_mut() {
                m.reject_moves();
            }
        }
        Ok(())
    }

    /// `acceptEndpointState`.
    fn accept_endpoint_state(&mut self, es: &mut EndpointState) -> Result<(), Stop> {
        if es.journal_open {
            self.commit_journal()?;
            es.journal_open = false;
        }
        Ok(())
    }

    /// `restoreEndpointState`.
    fn restore_endpoint_state(&mut self, es: &mut EndpointState) -> Result<(), Stop> {
        if es.journal_open {
            self.restore_journal(std::slice::from_ref(&es.end))?;
            es.journal_open = false;
        }
        Ok(())
    }

    /// `finishEndpointSearch`: the first pass's state is kept, a later one's restored.
    fn finish_endpoint_search(&mut self, es: &mut EndpointState) -> Result<(), Stop> {
        if es.pass == 1 {
            self.accept_endpoint_state(es)
        } else {
            self.restore_endpoint_state(es)
        }
    }

    /// `saveImprovedCheckpoint`.
    fn save_improved_checkpoint(&mut self, es: &mut EndpointState) -> Result<(), Stop> {
        self.accept_endpoint_state(es)?;
        self.begin_journal()?;
        es.journal_open = true;
        Ok(())
    }

    /// The area growth since the repair began, in percent (infinite from an empty design).
    fn area_growth_percent(&self) -> f64 {
        let area = self.design.design_area();
        if self.initial_design_area.abs() > 0.0 {
            (area - self.initial_design_area) / self.initial_design_area * 100.0
        } else {
            f64::INFINITY
        }
    }

    /// `OptimizationPolicy::printProgressHeader`: the header for the layout `show` names, unless the
    /// last one printed already had it.
    fn print_progress_header(&mut self, show: bool) {
        if self.progress_header_printed && self.progress_header_show_starts == show {
            return;
        }
        self.progress_header_printed = true;
        self.progress_header_show_starts = show;
        for l in progress_header(show) {
            self.report(l);
        }
    }

    /// `SetupLegacyBase::printProgress`: the header at iteration 0, or when this phase shows the
    /// other layout (`showStartpointMetrics`: a STARTPOINT_FANOUT phase); a row every
    /// `print_interval_` iterations, or when forced. With the startpoint metrics the startpoints
    /// are collected and StTNS (over every startpoint) printed; Viol as the collector last counted.
    fn print_progress(&mut self, iteration: i64, force: bool) -> Result<(), Stop> {
        let show = self.startpoint_rows;
        let metrics_changed = self.progress_header_printed && self.progress_header_show_starts != show;
        if iteration == 0 || metrics_changed {
            self.print_progress_header(show);
        }
        if iteration % PRINT_INTERVAL != 0 && !force {
            return Ok(());
        }
        // `collectViolatingStartpoints`, only with the startpoint metrics.
        let starts = if show { collect_violating(&self.timing.starts, self.ctx.margin) } else { Vec::new() };
        if show {
            self.collector_starts = starts.iter().map(|p| p.pin.clone()).collect();
        }
        let (wns, en_tns, worst_end) = self.timing.row(self.ctx.margin);
        // `getWorstPin(use_startpoints)`: the first violating startpoint of least slack.
        let worst = if show { starts.first().map(|p| p.pin.clone()) } else { worst_end };
        let field = format!("{iteration}{}", self.phase.chars().last().unwrap_or('*'));
        // `VYGES_RSZ_PW_TRACE=<file>`: the row's raw WNS and TNS (seconds) before they are rounded,
        // as the instrumented reference's `VYGW|` lines (`rsz-progress-raw-patch.py`)
        if let Some(path) = std::env::var_os("VYGES_RSZ_PW_TRACE") {
            use std::io::Write;
            if let Ok(mut f) = std::fs::OpenOptions::new().create(true).append(true).open(&path) {
                let _ = writeln!(f, "VYGW|{field}|{:?}|{:?}", f64::from(wns), f64::from(en_tns));
            }
            // and at the first row, every endpoint's TNS slack (fs), as the timer holds them, and
            // the last update's VYGES_RSZ_SLACKS (the state that row reads) kept as `<it>.row0`
            if iteration == 0 {
                if let Some(sl) = std::env::var_os("VYGES_RSZ_SLACKS") {
                    let mut to = sl.clone();
                    to.push(".row0");
                    let _ = std::fs::copy(&sl, to);
                }
                let mut path = path.clone();
                path.push(".ends");
                let s: String = self.timing.ends.iter().map(|p| format!("{} {:.9}\n", p.pin, f64::from(p.wns_slack) * 1e15)).collect();
                let _ = std::fs::write(path, s);
            }
        }
        let row = progress_row(
            &Row {
                iter: &field,
                removed: self.committer.total(Move::Unbuffer),
                // SizeUp, SizeDownFanout, SizeUpMatch and VtSwap (none: no VT library).
                resized: self.committer.total(Move::SizeUp) + self.committer.total(Move::SizeDownFanout) + self.committer.total(Move::SizeUpMatch) + self.committer.total(Move::VtSwap),
                inserted: self.committer.total(Move::Buffer) + self.committer.total(Move::SplitLoad),
                cloned: self.committer.total(Move::Clone),
                swaps: self.committer.total(Move::SwapPins),
                area_growth_percent: self.area_growth_percent(),
                wns,
                st_tns: show.then(|| startpoint_tns(&self.timing.starts)),
                en_tns,
                viol: self.collector_violating,
                worst: worst.as_deref().unwrap_or(""),
            },
            self.ctx.time_scale,
        );
        self.report(row);
        Ok(())
    }

    /// `OptimizationPolicy::finalizeAndReport`: a fresh collector's row, the closing rule, then
    /// `reportRepairSummary`.
    fn finalize_and_report(&mut self) -> Result<(), Stop> {
        // `printFinalProgress` → `printProgressHeader`, unless a phase printed it (this policy
        // shows no startpoint metrics); the row then follows the layout last printed, and the
        // final collector collects startpoints only for it.
        if !self.progress_header_printed {
            self.print_progress_header(false);
        }
        let show = self.progress_header_show_starts;
        let violating = collect_violating(&self.timing.ends, self.ctx.margin).len();
        let (wns, en_tns, worst) = self.timing.row(self.ctx.margin);
        let row = progress_row(
            &Row {
                iter: "final",
                removed: self.committer.total(Move::Unbuffer),
                // SizeUp, SizeDownFanout, SizeUpMatch and VtSwap (none: no VT library).
                resized: self.committer.total(Move::SizeUp) + self.committer.total(Move::SizeDownFanout) + self.committer.total(Move::SizeUpMatch) + self.committer.total(Move::VtSwap),
                inserted: self.committer.total(Move::Buffer) + self.committer.total(Move::SplitLoad),
                cloned: self.committer.total(Move::Clone),
                swaps: self.committer.total(Move::SwapPins),
                area_growth_percent: self.area_growth_percent(),
                wns,
                st_tns: show.then(|| startpoint_tns(&self.timing.starts)),
                en_tns,
                viol: violating,
                worst: worst.as_deref().unwrap_or(""),
            },
            self.ctx.time_scale,
        );
        self.report(row);
        self.report("-".repeat(126));
        self.print_tracker_final_reports()?;
        let unbuffer = self.committer.committed(Move::Unbuffer);
        if unbuffer > 0 {
            self.report(format!("[INFO RSZ-0059] Removed {unbuffer} buffers."));
        }
        let (buffers, splits) = (self.committer.committed(Move::Buffer), self.committer.committed(Move::SplitLoad));
        if buffers > 0 || splits > 0 {
            if splits == 0 {
                self.report(format!("[INFO RSZ-0040] Inserted {buffers} buffers."));
            } else {
                self.report(format!("[INFO RSZ-0045] Inserted {} buffers, {splits} to split loads.", buffers + splits));
            }
        }
        // After the insertions, before the resizes (`OptimizationPolicy::printSummary`).
        let to_inverters = self.committer.committed(Move::BufferToInverters);
        if to_inverters > 0 {
            self.report(format!("[INFO RSZ-0109] Replaced {to_inverters} buffers with inverters."));
        }
        let (size_up, up_match, down, vt) = (self.committer.committed(Move::SizeUp), self.committer.committed(Move::SizeUpMatch), self.committer.committed(Move::SizeDownFanout), self.committer.committed(Move::VtSwap));
        if size_up + up_match + down + vt > 0 {
            self.report(format!("[INFO RSZ-0051] Resized {} instances: {size_up} up, {up_match} up match, {down} down, {vt} VT", size_up + up_match + down + vt));
        }
        let swaps = self.committer.committed(Move::SwapPins);
        if swaps > 0 {
            self.report(format!("[INFO RSZ-0043] Swapped pins on {swaps} instances."));
        }
        let clones = self.committer.committed(Move::Clone);
        if clones > 0 {
            self.report(format!("[INFO RSZ-0049] Cloned {clones} instances."));
        }
        let reroutes = self.committer.committed(Move::Reroute);
        if reroutes > 0 {
            self.report(format!("[INFO RSZ-0053] Rerouted {reroutes} nets resistance-aware."));
        }
        if fuzzy::less(wns, self.ctx.margin) {
            self.report("[WARNING RSZ-0062] Unable to repair all setup violations.".to_string());
        }
        // `Optimizer::repairSetup`'s last check: RSZ-0025 is an error (it throws).
        if self.over_max_area() {
            return Err(Stop::refused("RSZ-0025", "the run ends over -max_utilization (RSZ-0025, an error): not modelled".into()));
        }
        Ok(())
    }
}

/// `BufferToInvertersGenerator::generate`'s replacement: over the libraries in order, each
/// library's `inverters()` (liberty dont_use excluded, name order), skipping the resizer's
/// dont_use and non-link cells and cells without buffer ports, the inverter whose drive
/// resistance is closest to the buffer's — strict `<` on the float difference, so the FIRST of
/// equals wins. The cell and its input and output ports.
fn pick_inverter(libs: &Libs, dont_use: &BTreeSet<String>, buffer: &Cell) -> Option<(String, String, String)> {
    let target = crate::sizing::cell_drive_resistance(buffer);
    let mut best = None;
    let mut min_diff = f32::MAX;
    for (li, lib) in libs.libs.iter().enumerate() {
        for cell in lib.cells.values().filter(|c| !c.dont_use && c.is_inverter()) {
            if dont_use.contains(&cell.name) || !libs.is_link_cell(li, &cell.name) {
                continue;
            }
            let Some((i, o)) = cell.buffer_ports() else { continue };
            let diff = (crate::sizing::cell_drive_resistance(cell) - target).abs();
            if diff < min_diff {
                min_diff = diff;
                best = Some((cell.name.clone(), i.name.clone(), o.name.clone()));
            }
        }
    }
    best
}

/// The loads' centroid: 64-bit sums divided by the count (truncating), else the buffer's location.
fn load_centroid(loads: &[(i32, i32)], buffer_loc: (i32, i32)) -> (i32, i32) {
    if loads.is_empty() {
        return buffer_loc;
    }
    let n = loads.len() as i64;
    let (sx, sy) = loads.iter().fold((0i64, 0i64), |(x, y), &(lx, ly)| (x + i64::from(lx), y + i64::from(ly)));
    ((sx / n) as i32, (sy / n) as i32)
}

/// The two inverters at 1/3 and 2/3 from the previous driver to the load centroid, in `int`
/// arithmetic: `d + (c − d) / 3` and `d + 2 (c − d) / 3`, each division truncating toward zero.
fn inverter_points(drvr: (i32, i32), centroid: (i32, i32)) -> [(i32, i32); 2] {
    let at = |k: i32| (drvr.0 + k * (centroid.0 - drvr.0) / 3, drvr.1 + k * (centroid.1 - drvr.1) / 3);
    [at(1), at(2)]
}

/// `SetupLegacyPolicy::pathImproved`: a better WNS, or the same WNS and a better endpoint slack.
fn path_improved(end_slack: f32, worst_slack: f32, prev_end_slack: f32, prev_worst_slack: f32) -> bool {
    fuzzy::greater(worst_slack, prev_worst_slack) || (fuzzy::equal(worst_slack, prev_worst_slack) && fuzzy::greater(end_slack, prev_end_slack))
}

/// `Resizer::overMaxArea`: `max_area_ && fuzzyGreaterEqual(design_area_, max_area_)` — 0 means no
/// limit; both doubles narrowed to `float` (`fuzzyGreaterEqual` takes floats).
fn over_max_area(design_area: f64, max_area: f64) -> bool {
    max_area != 0.0 && {
        let (a, m) = (design_area as f32, max_area as f32);
        a > m || fuzzy::equal(a, m)
    }
}


/// A rebuffering move's `touched_instances` (`BufferCandidate::apply`, `RebufferMtCandidate::
/// apply`; OpenROAD #12398, #12518 at the b6cfa691 pin): the driver, then every buffer this
/// apply inserted, in `exportBufferTree` order — so the committer's buffer record covers them
/// (`hasBlockingBufferRemovalMove`, the clone and rebuffer generators' guards). Before: the
/// driver alone.
pub(crate) fn touched_by_rebuffer(driver: String, inserted: Vec<String>) -> Vec<String> {
    std::iter::once(driver).chain(inserted).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Upstream rule (`MoveCommitter::recordAcceptedResult`, OpenROAD #12575; the gtest
    /// NestedJournalTest.OuterRestoreUnwindsPendingMoves): a touch is recorded as pending only; a
    /// journal restore that unrecords the move leaves no trace, so `hasMoves` no longer sees the
    /// instance (before #12575 the touch also went straight into the committed set and stayed).
    #[test]
    fn a_restored_move_no_longer_blocks_its_instance() {
        let mut c = Committer::default();
        let r = MoveResult { kind: Move::SizeUp, count: 1, insts: vec!["a".into()] };
        c.record(&r, &[7]);
        assert!(c.has_moves(Move::SizeUp, 7));
        c.unrecord(&r, &[7]);
        assert_eq!(c.total(Move::SizeUp), 0);
        assert!(!c.has_moves(Move::SizeUp, 7));
        assert_eq!(c.blocking_buffer_removal(7), None);
    }

    /// Upstream rule (NestedJournalTest.NestedRestoreUnwindsInnerOnly after #12575): an inner
    /// restore drops only the inner move's touch; the outer commit then makes the outer move's
    /// touch committed, and the inner instance stays untouched for its type.
    #[test]
    fn an_inner_restore_unwinds_only_the_inner_touch() {
        let mut c = Committer::default();
        let a = MoveResult { kind: Move::SizeUp, count: 1, insts: vec!["a".into()] };
        let b = MoveResult { kind: Move::Clone, count: 1, insts: vec!["b".into()] };
        c.record(&a, &[1]);
        c.record(&b, &[2]);
        c.unrecord(&b, &[2]);
        assert!(c.has_moves(Move::SizeUp, 1));
        assert!(!c.has_moves(Move::Clone, 2));
        c.accept_pending();
        assert_eq!(c.committed(Move::SizeUp), 1);
        assert_eq!(c.committed(Move::Clone), 0);
        assert!(c.has_moves(Move::SizeUp, 1));
        assert!(!c.has_moves(Move::Clone, 2));
        assert_eq!(c.blocking_buffer_removal(2), None);
        assert_eq!(c.blocking_buffer_removal(1), Some("it has been resized"));
    }

    /// Upstream rule (`Rebuffer::reportBnetFailure`; #12611 moves the report to `commitDrivers`):
    /// a failed inner buffer tree is RSZ-2002 naming that buffer's pin, not RSZ-2001 on the driver.
    #[test]
    fn a_failed_inner_buffer_tree_is_rsz_2002_on_its_pin() {
        assert_eq!(report_bnet_failure("u1/Z", Some("b1/A")), Stop::error("RSZ-2002", "failed bnet construction for b1/A".into()));
        assert_eq!(report_bnet_failure("u1/Z", None), Stop::error("RSZ-2001", "failed bnet construction for u1/Z".into()));
    }

    /// Rule (`BufferCandidate::apply` / `RebufferMtCandidate::apply`, OpenROAD #12398 / #12518):
    /// the move touches the driver and then each buffer it inserted, in insertion order.
    #[test]
    fn a_rebuffer_move_touches_the_driver_and_its_inserted_buffers() {
        assert_eq!(touched_by_rebuffer("u1".into(), vec!["rebuffer2".into(), "rebuffer1".into()]), ["u1", "rebuffer2", "rebuffer1"]);
        assert_eq!(touched_by_rebuffer("u1".into(), Vec::new()), ["u1"]);
    }

    /// Upstream rule (`isPortBuffer`, Rebuffer.cc at f11b4276): over the buffer's OWN terminals
    /// (`dbInst::getITerms`), a net with exactly one instance terminal and at least one port. A
    /// hierarchical child whose name extends the buffer's (`b/x`) is another instance.
    #[test]
    fn a_port_buffer_is_judged_by_its_own_terminals_nets() {
        use vyges_sta::netlist::{inst, Conn, Net, Netlist, PortDir};
        let pin = |i: usize, p: &str| Conn::Inst(i, p.into());
        let nl = Netlist {
            insts: vec![inst("b", "BUF"), inst("b/x", "BUF"), inst("c", "BUF"), inst("d", "BUF"), inst("e", "BUF")],
            ports: vec![("p".into(), PortDir::Input), ("q".into(), PortDir::Output)],
            nets: vec![
                Net { name: "n0".into(), pins: vec![pin(1, "A"), Conn::Port(0)] }.into(),
                Net { name: "n1".into(), pins: vec![pin(1, "Z"), pin(0, "A")] }.into(),
                Net { name: "n2".into(), pins: vec![pin(0, "Z"), pin(2, "A")] }.into(),
                Net { name: "n3".into(), pins: vec![pin(2, "Z"), pin(3, "A"), Conn::Port(1)] }.into(),
                // e alone on a net with NO port (a dangling output): one instance pin is not enough
                Net { name: "n4".into(), pins: vec![pin(4, "Z")] }.into(),
            ],
        };
        assert!(is_port_buffer_in(&nl, 1), "b/x alone with port p");
        assert!(!is_port_buffer_in(&nl, 0), "b's nets each have two instance pins; b/x's port net is not b's");
        assert!(!is_port_buffer_in(&nl, 2), "c's port net also has d");
        assert!(!is_port_buffer_in(&nl, 3));
        assert!(!is_port_buffer_in(&nl, 4), "e's lone net has no port");
        // the one-walk table says the same for every instance
        let table = port_buffers(&nl);
        for (i, &fast) in table.iter().enumerate() {
            assert_eq!(fast, is_port_buffer_in(&nl, i), "instance {i}");
            // and so does the walk over the instance's own nets alone
            let own = (0..nl.nets.len()).filter(|&k| nl.nets[k].pins.iter().any(|c| matches!(c, Conn::Inst(j, _) if *j == i)));
            assert_eq!(is_port_buffer_on(&nl, i, own), is_port_buffer_in(&nl, i), "instance {i}, own nets");
        }
    }

    /// Rule (`Rebuffer::loadSlewSatisfactory` / `Resizer::driveResistance(pin_)`, OpenROAD #12109):
    /// the rebuffered driver's resistance is the largest arc drive over its SEARCHED fanin edges,
    /// not the liberty port's over every arc: a register's clear arc (7 ns / 2 pF, preset / clear
    /// arcs disabled by default) does not count, CLK -> Q's (3 ns / 2 pF) does.
    #[test]
    fn the_rebuffered_driver_resistance_skips_the_clear_arc() {
        use vyges_sta::netlist::{Conn, Net, Netlist, PortDir};
        let text = r#"library (l) { time_unit : "1ns" ; capacitive_load_unit (1, pf) ;
            lu_table_template (t) { variable_1 : input_net_transition ; variable_2 : total_output_net_capacitance ;
              index_1 ("0, 1") ; index_2 ("0, 2") ; }
            cell (dffr) {
              ff (IQ, IQN) { clocked_on : "CLK"; next_state : "D"; clear : "!RN"; }
              pin (CLK) { direction : input ; clock : true ; }
              pin (D) { direction : input ; }
              pin (RN) { direction : input ; }
              pin (Q) { direction : output ; function : "IQ" ;
                timing () { related_pin : "CLK" ; timing_type : rising_edge ;
                  rise_transition (t) { values ("1, 3", "5, 9") ; } fall_transition (t) { values ("1, 3", "5, 9") ; } }
                timing () { related_pin : "RN" ; timing_type : clear ; timing_sense : positive_unate ;
                  fall_transition (t) { values ("1, 7", "5, 9") ; } } } } }"#;
        let libs = vec![vyges_sta::liberty::Library::read(&vyges_sta::liberty_parse::parse(text).unwrap()).unwrap()];
        let i = |k: usize, p: &str| Conn::Inst(k, p.into());
        let net = |n: &str, pins: Vec<Conn>| Net { name: n.into(), pins }.into();
        let netlist = Netlist {
            insts: vec![vyges_sta::netlist::inst("f1", "dffr")],
            ports: vec![("clk".into(), PortDir::Input), ("d".into(), PortDir::Input), ("rn".into(), PortDir::Input), ("q".into(), PortDir::Output)],
            nets: vec![net("clk", vec![i(0, "CLK"), Conn::Port(0)]), net("d", vec![i(0, "D"), Conn::Port(1)]), net("rn", vec![i(0, "RN"), Conn::Port(2)]), net("q", vec![i(0, "Q"), Conn::Port(3)])],
        };
        let g = Graph::build(&libs, &netlist).unwrap();
        let q = (0..g.vertices.len()).find(|&x| g.vname(x) == "f1/Q").unwrap();
        let cell = &libs[0].cells["dffr"];
        assert_eq!(drvr_pin_resistance(&g, &libs, q, cell, "Q"), (3.0 * 1e-9f32) / (2.0 * 1e-12f32));
        assert_eq!(cell.drive_resistance("Q"), (7.0 * 1e-9f32) / (2.0 * 1e-12f32), "the port's, which no longer decides");
    }

    /// `Resizer::overMaxArea`: no limit (0) is never over; at the limit is over
    /// (`fuzzyGreaterEqual`), and so is a hair below it — the comparison is on `float`s within
    /// the fuzzy tolerance, not on the doubles.
    #[test]
    fn the_area_limit_is_reached_at_it_within_float_fuzz() {
        assert!(!over_max_area(1.0e-9, 0.0), "max_area 0 means no -max_utilization");
        let m = 894.0e-12;
        assert!(over_max_area(m, m));
        assert!(over_max_area(m * (1.0 + 1e-12), m), "the doubles differ, the floats do not");
        assert!(over_max_area(m * (1.0 - 1e-8), m), "a hair below is fuzzily equal: over");
        assert!(!over_max_area(m * 0.999, m));
        assert!(over_max_area(m * 1.001, m));
    }

    /// Rules (`RepairTargetCollector` under `restrictedToPathGroup`): `endpointSlack` is the
    /// group slack, INF off the group (`getCurrentEndpointSlack` keeps the timer's own);
    /// `worstSlack` is `groupWorst`, the group's FIRST end (its order, not the least of a later
    /// tie); `totalNegativeSlack` sums `groupEndpointSlacks(max, 0)` — ends fuzzily at or under
    /// zero — in float.
    #[test]
    fn a_group_snapshot_reads_the_group() {
        let p = |pin: &str, slack: f32| Point { pin: pin.into(), slack, wns_slack: slack };
        let snap = Snapshot {
            ends: vec![p("b", -2e-12), p("a", -2e-12), p("c", 1e-30), p("d", 1e-12)],
            starts: Vec::new(),
            paths: HashMap::new(),
            group: true,
            sta_slacks: [("b".to_string(), -5e-12), ("x".to_string(), -9e-12)].into_iter().collect(),
        };
        assert_eq!(snap.slack("b"), -2e-12);
        assert_eq!(snap.slack("x"), INF, "an endpoint with no path in the group");
        assert_eq!(snap.sta_slack("b"), -5e-12);
        assert_eq!(snap.worst(), (-2e-12, Some("b".to_string())));
        // PARALLEL_EVAL's pre-batch WNS (`sta_->worstSlack(max)`) is design wide under a group:
        // the least of every endpoint's own slack, not the group's first end.
        assert_eq!(snap.design_worst(), -9e-12);
        assert_eq!(snap.tns(), -4e-12 + 1e-30);
        let (wns, tns, worst) = snap.row(0.0);
        assert_eq!((wns, tns, worst.as_deref()), (-2e-12, -4e-12, Some("b")));
        let empty = Snapshot { ends: Vec::new(), starts: Vec::new(), paths: HashMap::new(), group: true, sta_slacks: HashMap::new() };
        assert_eq!(empty.worst(), (INF, None));
        assert_eq!(empty.design_worst(), INF);
        // TNS is summed in float, not double: two ends of half an ulp each are lost in float (the
        // timer's double sum would keep one ulp).
        let big = -(2f32.powi(-20));
        let half_ulp = -(2f32.powi(-44));
        let group = |ends: Vec<Point>| Snapshot { ends, starts: Vec::new(), paths: HashMap::new(), group: true, sta_slacks: HashMap::new() };
        let sum = group(vec![p("a", big), p("b", half_ulp), p("c", half_ulp)]);
        assert_eq!(sum.tns(), big);
        assert_ne!(total_negative_slack(&sum.ends), big, "the unrestricted sum keeps the ulp");
        // An end fuzzily at zero but above it counts toward the TNS (`groupEndpointSlacks(max, 0.0)`
        // keeps ends fuzzily at or under the bound).
        assert_eq!(group(vec![p("z", 5e-16)]).tns(), 5e-16);
        // None violating: the row reads the group's worst end and a TNS of 0, not the group's TNS.
        assert_eq!(snap.row(-1e-11), (-2e-12, 0.0, Some("b".to_string())));
    }

    // Rule (SetupLegacyPolicy::repairEndpoint, upstream 2494eb313a8): a pass loop that runs out
    // (max passes, max iterations, max area) with worsening passes pending restores the last
    // improved checkpoint; with none pending it accepts.
    #[test]
    fn a_loop_that_runs_out_restores_pending_worsening_passes() {
        assert!(restores_open_journal(1));
        assert!(!restores_open_journal(0));
    }

    // Rule (BufferGenerator::isApplicable, upstream 6fe943b1c8f): a single-load net is a
    // BufferMove target; no load, and the rebuffer fanout limit, are not.
    #[test]
    fn buffer_move_takes_a_fanout_of_one() {
        assert!(buffer_fanout_applicable(1));
        assert!(!buffer_fanout_applicable(0));
        assert!(buffer_fanout_applicable(rebuffer::REBUFFER_MAX_FANOUT - 1));
        assert!(!buffer_fanout_applicable(rebuffer::REBUFFER_MAX_FANOUT));
    }

    // Rule (dbNetwork::isScanEnable / isScanIn via getLibertyScanEnable / getLibertyScanIn, as
    // replacementPreservesMaxCap skips them at 4155ac3): a scan pin is the FIRST test-cell port of
    // a scan-enable type, or the first of a scan-in type; a later one of the same type is not.
    #[test]
    fn the_scan_pins_are_the_test_cells_first_enable_and_input() {
        let text = r#"library (l) { cell (c) {
            pin (D) { direction : input ; } pin (SCD) { direction : input ; } pin (SCE) { direction : input ; }
            pin (SCE2) { direction : input ; } pin (Q) { direction : output ; function : "D" ; }
            test_cell () { pin (D) { direction : input ; } pin (SCD) { direction : input ; signal_type : test_scan_in ; }
              pin (SCE) { direction : input ; signal_type : test_scan_enable_inverted ; }
              pin (SCE2) { direction : input ; signal_type : test_scan_enable ; }
              pin (Q) { direction : output ; signal_type : test_scan_out ; } } } }"#;
        let lib = vyges_sta::liberty::Library::read(&vyges_sta::liberty_parse::parse(text).unwrap()).unwrap();
        let c = &lib.cells["c"];
        assert!(is_scan_pin(c, "SCD") && is_scan_pin(c, "SCE"));
        assert!(!is_scan_pin(c, "SCE2"), "a second enable is not the scan enable");
        assert!(!is_scan_pin(c, "D") && !is_scan_pin(c, "Q"));
        let mut plain = c.clone();
        plain.test_cell = None;
        assert!(!is_scan_pin(&plain, "SCD"), "no test cell, no scan pin");
    }

    // Rule (Resizer::replacementPreservesMaxCap, upstream 21e78aafd40): a register clock pin is
    // skipped only when its clock is ideal in the target's mode; it is checked on a propagated
    // clock, and on a target with no mode (a crit-VT instance). Other pins are always checked.
    #[test]
    fn a_register_clock_pin_skips_max_cap_only_on_an_ideal_clock() {
        assert!(max_cap_skips_pin(true, Some(true)), "ideal clock");
        assert!(!max_cap_skips_pin(true, Some(false)), "propagated clock");
        assert!(!max_cap_skips_pin(true, None), "no mode: crit VT");
        assert!(!max_cap_skips_pin(false, Some(true)), "a data pin");
    }

    // Rules (SetupLegacyBase::repairBudget / RepairTargetCollector::repairsPerPass, upstream
    // 92dc2f20db2; its TestResizer cases): the interpolated budget is clamped to [1, max] — a
    // violation that improved below the initial least one gives 1, not 0 — and a max of 0 or less
    // gives 0 even when forced to one repair.
    #[test]
    fn the_repair_budget_is_clamped_to_one_through_max() {
        // min_viol 0.1, max_viol 0.5, max 9: slack -0.5 → 9, -0.3 → 5, -0.1 → 1.
        assert_eq!(repair_budget(9, -0.5, 0.1, 0.5, false), 9);
        assert_eq!(repair_budget(9, -0.3, 0.1, 0.5, false), 5);
        assert_eq!(repair_budget(9, -0.1, 0.1, 0.5, false), 1);
        assert_eq!(repair_budget(9, -0.02, 0.1, 0.5, false), 1, "below the least violation: 1, not 0");
        assert_eq!(repair_budget(9, 0.2, 0.1, 0.5, false), 1, "a positive slack: 1, not negative");
        assert_eq!(repair_budget(9, -0.9, 0.1, 0.5, false), 9, "past the worst: max");
        assert_eq!(repair_budget(9, -0.3, 0.1, 0.5, true), 1, "forced");
        assert_eq!(repair_budget(0, -0.3, 0.1, 0.5, true), 0, "a max of 0: none, even forced");
        assert_eq!(repair_budget(-2, -0.3, 0.1, 0.1, false), 0, "and with no span");
        assert_eq!(repair_budget(9, -0.3, 0.1, 0.1, false), 1, "no span: 1");
        assert_eq!(interpolated_repairs(9, -0.02, 0.1, 0.5), 1);
    }

    // Rule (RepairHold::mergeInit / mergeInto, upstream 2045c6ccbc4; its gtest TestRepairHold on
    // repair_hold_shared_driver): the hold-violating loads' setup slacks merge by min from INF, so
    // one tight load makes the setup guard refuse a buffer the loose loads could absorb.
    #[test]
    fn hold_loads_merge_setup_slacks_by_the_tightest() {
        let mut m = merge_init();
        merge_into(&[[-0.2, 0.5], [-0.1, 0.4]], &mut m);
        merge_into(&[[-0.3, 0.01], [-0.05, 0.9]], &mut m);
        assert_eq!(m, [[-0.3, 0.01], [-0.1, 0.4]]);
        assert_eq!(merge_init(), [[INF, INF], [INF, INF]], "no load leaves the setup side at INF");
    }

    // Rule (RepairHold::findClockTreePins, upstream 022bcd85d2b; its case
    // repair_hold_clock_as_data_clk_tree): the clock tree is the clock-network pins that reach a
    // clock sink (a register clock pin, a check's clock pin, an output port) backward through
    // non-check fanin. clk drives r1/CK (a register with no checks: a sink by its clock-to-Q arc
    // alone) through the gate i1 (enable en), the output port cko
    // through i3, and r2/D through dbuf: the gate's clock side, i3 and the sinks are in the tree;
    // dbuf (a clock used as data), r2/D and the enable are not, so a hold buffer may go after dbuf
    // but never on the clk net.
    #[test]
    fn the_clock_tree_is_the_clock_pins_that_reach_a_clock_sink() {
        // Every arc carries tables: an arc without them is not built.
        const D: &str = r#"cell_rise (t) { values ("0.01, 0.01", "0.01, 0.01"); } rise_transition (t) { values ("0.01, 0.01", "0.01, 0.01"); }
          cell_fall (t) { values ("0.01, 0.01", "0.01, 0.01"); } fall_transition (t) { values ("0.01, 0.01", "0.01, 0.01"); }"#;
        const C: &str = r#"rise_constraint (t) { values ("0.01, 0.01", "0.01, 0.01"); } fall_constraint (t) { values ("0.01, 0.01", "0.01, 0.01"); }"#;
        let lib = format!(
            r#"library (t) {{ time_unit : "1ns"; capacitive_load_unit (1, pf);
          lu_table_template (t) {{ variable_1 : input_net_transition; variable_2 : total_output_net_capacitance; index_1 ("0, 1"); index_2 ("0, 1"); }}
          cell (buf) {{ pin (A) {{ direction : input; capacitance : 0.001; }}
            pin (Z) {{ direction : output; function : "A"; timing () {{ related_pin : "A"; timing_sense : positive_unate; {D} }} }} }}
          cell (and2) {{ pin (A) {{ direction : input; capacitance : 0.001; }} pin (B) {{ direction : input; capacitance : 0.001; }}
            pin (Z) {{ direction : output; function : "A*B"; timing () {{ related_pin : "A"; timing_sense : positive_unate; {D} }}
              timing () {{ related_pin : "B"; timing_sense : positive_unate; {D} }} }} }}
          cell (dff) {{ ff (IQ, IQN) {{ clocked_on : "CK"; next_state : "D"; }}
            pin (D) {{ direction : input; capacitance : 0.001;
              timing () {{ related_pin : "CK"; timing_type : hold_rising; {C} }}
              timing () {{ related_pin : "CK"; timing_type : setup_rising; {C} }} }}
            pin (CK) {{ direction : input; clock : true; capacitance : 0.001; }}
            pin (Q) {{ direction : output; function : "IQ"; timing () {{ related_pin : "CK"; timing_type : rising_edge; {D} }} }} }}
          cell (dffnc) {{ ff (IQ, IQN) {{ clocked_on : "CK"; next_state : "D"; }}
            pin (D) {{ direction : input; capacitance : 0.001; }}
            pin (CK) {{ direction : input; clock : true; capacitance : 0.001; }}
            pin (Q) {{ direction : output; function : "IQ"; timing () {{ related_pin : "CK"; timing_type : rising_edge; {D} }} }} }} }}"#
        );
        use vyges_sta::netlist::{inst, Conn, Net, Netlist, PortDir};
        let libs = vec![vyges_sta::liberty::Library::read(&vyges_sta::liberty_parse::parse(&lib).unwrap()).unwrap()];
        let netlist = Netlist {
            insts: vec![inst("i1", "and2"), inst("dbuf", "buf"), inst("r1", "dffnc"), inst("r2", "dff"), inst("i3", "buf")],
            ports: vec![("clk".into(), PortDir::Input), ("clk2".into(), PortDir::Input), ("q1".into(), PortDir::Output), ("q2".into(), PortDir::Output), ("en".into(), PortDir::Input), ("cko".into(), PortDir::Output)],
            nets: vec![
                Net { name: "clk".into(), pins: vec![Conn::Port(0), Conn::Inst(0, "A".into()), Conn::Inst(1, "A".into()), Conn::Inst(4, "A".into())] }.into(),
                Net { name: "en".into(), pins: vec![Conn::Port(4), Conn::Inst(0, "B".into())] }.into(),
                Net { name: "cko".into(), pins: vec![Conn::Inst(4, "Z".into()), Conn::Port(5)] }.into(),
                Net { name: "ck1".into(), pins: vec![Conn::Inst(0, "Z".into()), Conn::Inst(2, "CK".into())] }.into(),
                Net { name: "dd".into(), pins: vec![Conn::Inst(1, "Z".into()), Conn::Inst(3, "D".into()), Conn::Inst(2, "D".into())] }.into(),
                Net { name: "clk2".into(), pins: vec![Conn::Port(1), Conn::Inst(3, "CK".into())] }.into(),
                Net { name: "q1".into(), pins: vec![Conn::Inst(2, "Q".into()), Conn::Port(2)] }.into(),
                Net { name: "q2".into(), pins: vec![Conn::Inst(3, "Q".into()), Conn::Port(3)] }.into(),
            ],
        };
        let g = Graph::build(&libs, &netlist).unwrap();
        let clocks = crate::timing::clock_pins(&g, &["clk".to_string()]);
        let name = |v: usize| g.vname(v);
        assert!(clocks.iter().any(|&v| name(v) == "dbuf/Z") && clocks.iter().any(|&v| name(v) == "r2/D"), "the clock is used as data: dbuf and r2/D are in its network: {:?}", clocks.iter().map(|&v| name(v)).collect::<Vec<_>>());
        let tree = clock_tree_pins(&g, &clocks);
        // i1/B (an enable, off the clock network) is fanin of the tree but not in it; i3 reaches
        // the clock output port cko.
        assert_eq!(tree, ["clk", "cko", "i1/A", "i1/Z", "i3/A", "i3/Z", "r1/CK"].iter().map(|s| s.to_string()).collect::<BTreeSet<_>>());
    }

    // Rule (OptimizationPolicyConfig, upstream c4fef946416): the tunables are config fields whose
    // defaults are the old unset-environment values — one estimation level each side, and the STA
    // slew bias ON (the field's default is true; an unset RSZ_MT_SLEW_BIAS used to read as off in
    // report_delay_estimator_accuracy only, which now takes the field).
    #[test]
    fn policy_config_defaults() {
        assert_eq!(PolicyConfig::default(), PolicyConfig { delay_estimation_levels: 1, sta_slew_bias: true });
    }

    // Rule (Rebuffer::collectImportedTreeBufferInstances): a pin is collected when its cell
    // `isBuffer()` — an inverter has buffer ports and is not one — and its input is not a load of
    // the unbuffered tree; the walk continues through each collected buffer's output net.
    #[test]
    fn imported_tree_buffers_skips_inverters_and_tree_loads() {
        const LIB: &str = r#"library (t) { time_unit : "1ns"; capacitive_load_unit (1, pf);
          cell (buf) { pin (A) { direction : input; capacitance : 0.001; } pin (X) { direction : output; function : "A"; } }
          cell (inv) { pin (A) { direction : input; capacitance : 0.001; } pin (ZN) { direction : output; function : "!A"; } } }"#;
        let lib = vyges_sta::liberty::Library::read(&vyges_sta::liberty_parse::parse(LIB).unwrap()).unwrap();
        use vyges_sta::netlist::{Conn, Net, Netlist};
        let net = |n: &str, pins: Vec<Conn>| Net { name: n.into(), pins }.into();
        let nl = Netlist {
            insts: vec![vyges_sta::netlist::inst("d", "inv"), vyges_sta::netlist::inst("b1", "buf"), vyges_sta::netlist::inst("i1", "inv"), vyges_sta::netlist::inst("b2", "buf"), vyges_sta::netlist::inst("b3", "buf")],
            ports: Vec::new(),
            nets: vec![
                net("n0", vec![Conn::Inst(0, "ZN".into()), Conn::Inst(1, "A".into()), Conn::Inst(2, "A".into()), Conn::Inst(4, "A".into())]),
                net("n1", vec![Conn::Inst(1, "X".into()), Conn::Inst(3, "A".into())]),
            ],
        };
        let link = |c: &str| lib.cells.get(c);
        let loads: BTreeSet<String> = ["b3/A".to_string()].into_iter().collect();
        let net_of = |p: &str| nl.nets.iter().position(|n| n.pins.iter().any(|c| nl.pin_name_is(c, p)));
        let got: Vec<String> = imported_tree_buffers(&nl, &link, &HashMap::new(), &net_of, "d/ZN", &loads).into_iter().map(|x| x.0).collect();
        assert_eq!(got, vec!["b1", "b2"]);
    }

    // Rule (Rebuffer::collectImportedTreeBufferInstances over `Network::connectedPinIterator`):
    // a net's pins are visited as a PinSet, in pin id order (ITerm id × 2, BTerm id × 2 + 1), not
    // in the net's terminal list order — the buffers are removed in that order, and the placer's
    // callbacks swap-pop its cells and nets in it.
    #[test]
    fn imported_tree_buffers_visit_a_net_in_pin_id_order() {
        const LIB: &str = r#"library (t) { time_unit : "1ns"; capacitive_load_unit (1, pf);
          cell (buf) { pin (A) { direction : input; capacitance : 0.001; } pin (X) { direction : output; function : "A"; } } }"#;
        let lib = vyges_sta::liberty::Library::read(&vyges_sta::liberty_parse::parse(LIB).unwrap()).unwrap();
        use vyges_sta::netlist::{Conn, Net, Netlist};
        let nl = Netlist {
            insts: vec![vyges_sta::netlist::inst("d", "buf"), vyges_sta::netlist::inst("b1", "buf"), vyges_sta::netlist::inst("b2", "buf")],
            ports: Vec::new(),
            nets: vec![Net { name: "n0".into(), pins: vec![Conn::Inst(0, "X".into()), Conn::Inst(2, "A".into()), Conn::Inst(1, "A".into())] }.into()],
        };
        let link = |c: &str| lib.cells.get(c);
        let ids: HashMap<String, u64> = [("d/X", 2), ("b1/A", 6), ("b2/A", 10)].into_iter().map(|(p, i)| (p.to_string(), i)).collect();
        let net_of = |p: &str| nl.nets.iter().position(|n| n.pins.iter().any(|c| nl.pin_name_is(c, p)));
        let got: Vec<String> = imported_tree_buffers(&nl, &link, &ids, &net_of, "d/X", &BTreeSet::new()).into_iter().map(|x| x.0).collect();
        assert_eq!(got, vec!["b1", "b2"]);
    }

    fn stage(pin: &str, is_driver: bool, top_port: bool, load_delay: f32) -> Stage {
        Stage {
            pin: pin.into(),
            is_driver,
            top_port,
            inst: None,
            cell: None,
            port: None,
            load_delay: Some(load_delay),
            arc_delay: None,
            in_wire_delay: None,
            in_port: None,
            fanout: 1,
            load_cap: 0.0,
            fanin_caps: Vec::new(),
            rf: 0,
            unbuffer: None,
            in_slews: Vec::new(),
            rebuffer: None,
            fanout_slacks: None,
            split_slacks: None,
        }
    }

    // Rule (rankPathDrivers): from the start index, drivers that are not top-level ports, by
    // load-dependent delay larger first; equal delays put the LATER path index first.
    #[test]
    fn drivers_rank_by_load_delay_then_later_index() {
        let view = PathView {
            stages: vec![
                stage("clk", true, true, 0.0),
                stage("r1/CK", false, false, 0.0),
                stage("r1/Q", true, false, 2.0),
                stage("u1/A", false, false, 0.0),
                stage("u1/Z", true, false, 5.0),
                stage("u2/A", false, false, 0.0),
                stage("u2/Z", true, false, 2.0),
            ],
            start: 2,
            scene: 0,
            latch_segments: Vec::new(),
            chain: Vec::new(),
        };
        assert_eq!(rank_path_drivers(&view), vec![(4, 5.0), (6, 2.0), (2, 2.0)]);
    }

    // Rule (SetupLegacyBase::repairPath: targets ranked once, `tryRepairPathTarget` on each with no
    // timing update between; a target holds `PathExpanded`'s raw `sta::Path` objects, which live in
    // their vertices' path arrays): a target after an accepted move reads the SAME pins and tags at
    // the values the timer has now, prev pointers included. A pin or tag gone is no path.
    #[test]
    fn a_later_target_rereads_its_pins_and_tags_on_the_changed_timer() {
        use vyges_sta::search::{Path, Prev, Tag, TagData};
        let tag = |rf| Tag::new(TagData { rf, mm: MAX, clk_edge: Some(0), is_clock: false, crpr: None, states: Default::default(), latency: 0, segment_start: false });
        let path = |rf, arrival: f32, prev: Option<Prev>| Path { tag: tag(rf), arrival, required: 1.0, prev };
        let keys = vec![
            ChainKey { pin: "r1/Q".into(), is_driver: true, tag: tag(0), crpr_pin: None },
            ChainKey { pin: "u1/A".into(), is_driver: false, tag: tag(1), crpr_pin: None },
        ];
        let names = [("buf/Z", true), ("r1/Q", true), ("u1/A", false)];
        let find = |pin: &str, d: bool| names.iter().position(|&(n, k)| n == pin && k == d);
        // After the move: u1/A now reached from an inserted buffer, later; r1/Q unchanged.
        let via_buf = Prev { vertex: 0, tag: tag(0), edge: 7, arc: 0 };
        let paths = vec![vec![path(0, 0.2, None)], vec![path(1, 0.9, None), path(0, 0.1, None)], vec![path(0, 0.5, None), path(1, 0.4, Some(via_buf))]];
        let chain = refind_chain(&keys, find, &paths).expect("every pin and tag still there");
        assert_eq!(chain.iter().map(|(v, _)| *v).collect::<Vec<_>>(), vec![1, 2]);
        assert_eq!((chain[0].1.arrival, chain[1].1.arrival), (0.1, 0.4), "each pin's path BY TAG, at its current value");
        assert_eq!(chain[1].1.prev, Some(via_buf), "the prev the timer has now, not the one ranked on");
        let gone = [("r1/Q", true)];
        assert!(refind_chain(&keys, |p: &str, d: bool| gone.iter().position(|&(n, k)| n == p && k == d), &paths).is_err(), "a pin removed");
        assert!(refind_chain(&keys, find, &[vec![], vec![path(0, 0.1, None)], vec![path(0, 0.5, None)]]).is_err(), "a tag gone");
        // A clock path's tag names its CRPR clock vertex: ranked when buf/Z was vertex 5, found
        // again now it is vertex 0 (the graph rebuilt after the edit).
        use vyges_sta::search::CrprPath;
        let ck = |vertex| Tag::new(TagData { crpr: Some(CrprPath { vertex, rf: 0, mm: MAX, clk_edge: 0 }), ..*tag(0) });
        let (ck_then, ck_now) = (ck(5), ck(0));
        let ck = vec![ChainKey { pin: "r1/Q".into(), is_driver: true, tag: ck_then, crpr_pin: Some(("buf/Z".into(), true)) }];
        let p_now = vec![vec![], vec![Path { tag: ck_now, arrival: 0.3, required: 1.0, prev: None }], vec![]];
        assert_eq!(refind_chain(&ck, find, &p_now).expect("the CRPR vertex matched by pin").first().map(|(_, p)| p.arrival), Some(0.3));
    }

    use crate::preamble::Master;
    use std::collections::BTreeMap;
    use vyges_sta::liberty::Library;
    use vyges_sta::liberty_parse::parse as lparse;

    /// A buffer: input cap `cin`, delay `d0 + (d1 − d0)·load` over a 0..1 load axis, and a fall
    /// slew of `r` at load 1 (its drive resistance, `r` over the unit load).
    fn buf(name: &str, cin: f32, d0: f32, d1: f32, r: f32) -> String {
        format!(
            r#"cell ({name}) {{ pin (A) {{ direction : input ; capacitance : {cin} ; }} pin (Z) {{ direction : output ; function : "A" ;
              timing () {{ related_pin : "A" ; timing_sense : positive_unate ;
                cell_rise (t) {{ values ("{d0}, {d1}", "{d0}, {d1}") ; }} cell_fall (t) {{ values ("{d0}, {d1}", "{d0}, {d1}") ; }}
                rise_transition (t) {{ values ("0, {r}", "0, {r}") ; }} fall_transition (t) {{ values ("0, {r}", "0, {r}") ; }} }} }} }}"#
        )
    }

    fn libs(cells: &[String]) -> Libs {
        let text = format!(
            r#"library (l) {{ lu_table_template (t) {{ variable_1 : input_net_transition ; variable_2 : total_output_net_capacitance ;
              index_1 ("0, 1") ; index_2 ("0, 1") ; }} {} }}"#,
            cells.join(" ")
        );
        Libs { libs: vec![Library::read(&lparse(&text).unwrap()).unwrap()], ..Default::default() }
    }

    fn with_sizing<R>(l: &Libs, f: impl FnOnce(&Sizing<'_>) -> R) -> R {
        let masters: BTreeMap<String, Master> = l.libs[0].cells.keys().map(|n| (n.clone(), Master { site: "s".into(), area: 1, width: 1, height: 1, is_core: true, logic_std: true, implant_obs: vec![] })).collect();
        let equiv = crate::sizing::make_equiv_cells(l);
        let (dont_use, loads) = (BTreeSet::new(), BTreeMap::new());
        f(&Sizing { libs: l, masters: &masters, dont_use: &dont_use, equiv: &equiv, target_loads: &loads, tgt_slews: [0.0; 2], tgt_scene: 0, limits: Default::default(), swappable_cache: Default::default(), clock_pattern: Default::default() })
    }

    /// An inverter of drive resistance `r` (as [`buf`]); liberty `dont_use` when `du`.
    fn inv(name: &str, r: f32, du: bool) -> String {
        let du = if du { "dont_use : true ;" } else { "" };
        format!(
            r#"cell ({name}) {{ {du} pin (A) {{ direction : input ; capacitance : 0.01 ; }} pin (ZN) {{ direction : output ; function : "!A" ;
              timing () {{ related_pin : "A" ; timing_sense : negative_unate ;
                cell_rise (t) {{ values ("0.1, 0.2", "0.1, 0.2") ; }} cell_fall (t) {{ values ("0.1, 0.2", "0.1, 0.2") ; }}
                rise_transition (t) {{ values ("0, {r}", "0, {r}") ; }} fall_transition (t) {{ values ("0, {r}", "0, {r}") ; }} }} }} }}"#
        )
    }

    // Rule (BufferToInvertersGenerator::generate): the inverter whose drive resistance is closest
    // to the buffer's, in library then name order, strict `<` — the first of equals wins; liberty
    // dont_use cells are not in `inverters()`, the resizer's dont_use cells are skipped.
    #[test]
    fn buffer_to_inverters_picks_the_closest_drive_resistance_first_of_equals() {
        let l = libs(&[buf("BUF", 0.01, 0.1, 0.2, 2.0), inv("I1", 4.0, false), inv("I2", 2.5, false), inv("I3", 2.5, false), inv("I4", 2.0, true)]);
        let none = BTreeSet::new();
        let b = &l.libs[0].cells["BUF"];
        // I2 and I3 tie exactly (the same tables): I2 is first by name. I4 matches exactly but is
        // liberty dont_use.
        assert_eq!(pick_inverter(&l, &none, b).map(|x| x.0).as_deref(), Some("I2"));
        assert_eq!(pick_inverter(&l, &none, b).map(|x| (x.1, x.2)), Some(("A".into(), "ZN".into())));
        let du: BTreeSet<String> = ["I2".to_string()].into();
        assert_eq!(pick_inverter(&l, &du, b).map(|x| x.0).as_deref(), Some("I3"));
        let all: BTreeSet<String> = ["I1", "I2", "I3"].iter().map(|s| s.to_string()).collect();
        assert_eq!(pick_inverter(&l, &all, b), None);
    }

    // Rule (BufferToInvertersCandidate::apply): the inverters at d + (c − d)/3 and d + 2(c − d)/3
    // in `int`, each division truncating toward zero; the centroid is the 64-bit sum over the count,
    // truncated, or the buffer's location with no loads. The first case is the reference's own
    // trace of repair_setup_buffer_to_inverters at 27288f5 (`rsz-b2i-patch.py`).
    #[test]
    fn buffer_to_inverters_points_truncate_toward_zero() {
        assert_eq!(inverter_points((106270, 5801390), (101780, 201230)), [(104774, 3934670), (103277, 2067950)]);
        // −4/3 is −1 and −8/3 is −2 (a floor would give −2 and −3).
        assert_eq!(inverter_points((0, 0), (-4, 4)), [(-1, 1), (-2, 2)]);
        assert_eq!(load_centroid(&[], (7, 9)), (7, 9));
        assert_eq!(load_centroid(&[(101780, 201230)], (7, 9)), (101780, 201230));
        assert_eq!(load_centroid(&[(-1, 0), (-2, 1)], (7, 9)), (-1, 0));
    }

    /// A buffer as [`buf`] with separate rise and fall drive (`rr`, `rf`) and a leakage.
    fn bufx(name: &str, d0: f32, d1: f32, rr: f32, rf: f32, leak: f32) -> String {
        format!(
            r#"cell ({name}) {{ cell_leakage_power : {leak} ; pin (A) {{ direction : input ; capacitance : 0.01 ; }} pin (Z) {{ direction : output ; function : "A" ;
              timing () {{ related_pin : "A" ; timing_sense : positive_unate ;
                cell_rise (t) {{ values ("{d0}, {d1}", "{d0}, {d1}") ; }} cell_fall (t) {{ values ("{d0}, {d1}", "{d0}, {d1}") ; }}
                rise_transition (t) {{ values ("0, {rr}", "0, {rr}") ; }} fall_transition (t) {{ values ("0, {rf}", "0, {rf}") ; }} }} }} }}"#
        )
    }

    // Rule (upsizeCell, upstream e8a60441a37 / 52952d39cca): of the cells that drive no weaker on
    // either edge and give a faster stage, the best delay gain per unit cost — gain over
    // max(1, new/old leakage) — not the first adequate one; the first on a tie; the source is
    // skipped. At half the unit load B1's stage is 0.30, B2's 0.20, B4's 0.15.
    #[test]
    fn size_up_takes_the_best_gain_per_unit_cost() {
        let unit = |l: &Libs| l.libs[0].cells["B1"].port("A").unwrap().capacitance[0][MAX] / 0.01;
        let pick = |cells: &[String], from: &str| {
            let l = libs(cells);
            let u = unit(&l);
            with_sizing(&l, |s| upsize_cell(s, 0, "A", 0, from, "Z", 0, 0.5 * u, 0.0).unwrap())
        };
        // Equal leakage: B4's larger gain beats the first adequate B2.
        let b = |b2: f32, b4: f32| vec![bufx("B1", 0.1, 0.5, 4.0, 4.0, 1.0), bufx("B2", 0.1, 0.3, 2.0, 2.0, b2), bufx("B4", 0.1, 0.2, 1.0, 1.0, b4)];
        assert_eq!(pick(&b(1.0, 1.0), "B1").as_deref(), Some("B4"));
        // B4 leaks 3x: 0.15/3 < 0.10, B2 wins; a cheaper cell is not rewarded (max(1, ratio)).
        assert_eq!(pick(&b(1.0, 3.0), "B1").as_deref(), Some("B2"));
        assert_eq!(pick(&b(0.1, 1.0), "B1").as_deref(), Some("B4"));
        // B4 drives weaker on the fall edge than B1: not eligible however fast.
        let weak_fall = vec![bufx("B1", 0.1, 0.5, 4.0, 4.0, 1.0), bufx("B2", 0.1, 0.3, 2.0, 2.0, 1.0), bufx("B4", 0.1, 0.2, 1.0, 5.0, 1.0)];
        assert_eq!(pick(&weak_fall, "B1").as_deref(), Some("B2"));
        // The strongest cell has nothing faster.
        assert_eq!(pick(&b(1.0, 1.0), "B4"), None);
        // Two identical best cells: the first in class order.
        let tie = vec![bufx("B1", 0.1, 0.5, 4.0, 4.0, 1.0), bufx("C4", 0.1, 0.2, 1.0, 1.0, 1.0), bufx("B4", 0.1, 0.2, 1.0, 1.0, 1.0)];
        let l = libs(&tie);
        let first = with_sizing(&l, |s| s.swappable_cells("B1").unwrap()).into_iter().find(|n| n != "B1");
        assert_eq!(pick(&tie, "B1"), first);
    }

    // Rule (upsizeCell): the stage delay adds the previous driver's resistance times the
    // candidate's input capacitance on the path's input edge, so a larger input cap can lose.
    #[test]
    fn size_up_charges_the_previous_driver_for_input_capacitance() {
        // B2: stage 0.20 ns, input 0.2; B4: 0.23 ns, input 0.01.
        let l = libs(&[buf("B1", 0.01, 0.1, 0.5, 4.0), buf("B2", 0.2, 0.1, 0.3, 2.0), buf("B4", 0.01, 0.1, 0.36, 1.0)]);
        let unit = l.libs[0].cells["B1"].port("A").unwrap().capacitance[0][MAX] / 0.01;
        with_sizing(&l, |s| {
            assert_eq!(upsize_cell(s, 0, "A", 0, "B1", "Z", 0, 0.5 * unit, 0.0).unwrap().as_deref(), Some("B2"));
            // 10 ns per input unit: B2 pays 2 ns, B4 0.1 ns.
            let r = 1e-9 / (0.1 * unit);
            assert_eq!(upsize_cell(s, 0, "A", 0, "B1", "Z", 0, 0.5 * unit, r).unwrap().as_deref(), Some("B4"));
        });
    }

    // Rule (replacementPreservesMaxCap → checkMaxCapOK): only an input whose capacitance GROWS is
    // checked; a driver already over its limit may not grow at all, else it must stay within it;
    // a driver with no limit passes. (In one scene "may not grow" and "must stay within" agree for
    // an over-limit driver — its load already exceeds the limit — so a mutant swapping them lives.)
    #[test]
    fn a_size_up_may_not_overload_a_fanin_driver() {
        let l = libs(&[buf("B1", 0.01, 0.1, 0.5, 4.0), buf("B2", 0.2, 0.12, 0.32, 2.0)]);
        let unit = l.libs[0].cells["B1"].port("A").unwrap().capacitance[0][MAX] / 0.01;
        let check = |cap: f32, max_cap: f32| CapCheck { cap: cap * unit, max_cap: max_cap * unit, slack: (max_cap - cap) * unit, limited: true };
        let fanin = |c: CapCheck| vec![("A".to_string(), vec![c])];
        assert!(replacement_preserves_max_cap(&l, "B1", "B2", &fanin(check(0.5, 1.0))));
        assert!(!replacement_preserves_max_cap(&l, "B1", "B2", &fanin(check(0.9, 1.0))), "0.9 + 0.19 > 1");
        assert!(!replacement_preserves_max_cap(&l, "B1", "B2", &fanin(check(1.1, 1.0))), "already over");
        assert!(replacement_preserves_max_cap(&l, "B2", "B1", &fanin(check(1.1, 1.0))), "the input shrinks");
        assert!(replacement_preserves_max_cap(&l, "B1", "B2", &fanin(CapCheck { cap: 0.9, max_cap: -1e30, slack: 1e30, limited: false })));
    }

    // Rule (pathImproved): a fuzzily better WNS wins; an equal WNS needs a better endpoint slack.
    #[test]
    fn a_pass_improves_on_wns_then_on_the_endpoint() {
        assert!(path_improved(-0.3, -0.1, -0.3, -0.2));
        assert!(!path_improved(-0.1, -0.3, -0.3, -0.2));
        assert!(path_improved(-0.1, -0.2, -0.3, -0.2));
        assert!(!path_improved(-0.3, -0.2, -0.3, -0.2));
    }

    /// Upstream f31077f4ab: STARTPOINT_FANOUT collects a violating startpoint itself only when it
    /// is no top-level port (an input port is skipped: its fanout is walked, it is not counted).
    #[test]
    fn a_top_port_startpoint_is_not_collected() {
        assert!(collects_startpoint(false, -1.0, 0.0));
        assert!(!collects_startpoint(true, -1.0, 0.0), "an input port");
        assert!(!collects_startpoint(false, 0.0, 0.0), "not violating");
    }

    /// Upstream e8a60441a3 (`selectBetterRfDriveVtCell`): the best VT cell is not the LAST
    /// equivalent but the walk's running best — a candidate is taken only when it weakens no
    /// drive against the running best (so a later one is compared with the last taken, not with
    /// the cell); the cell itself is no answer, nor is a cell missing from its equivalents.
    #[test]
    fn the_better_vt_cell_is_the_last_one_weakening_no_drive_against_the_running_best() {
        let eq: Vec<String> = ["H", "S", "L", "U"].iter().map(|s| s.to_string()).collect();
        // resistances: H 4, S 3, L 5 (weaker than S), U 2
        let r = |c: &str| match c { "H" => 4.0, "S" => 3.0, "L" => 5.0, _ => 2.0 };
        let weakens = |b: &str, c: &str| r(c) > r(b);
        assert_eq!(better_rf_drive_walk(&eq, "H", weakens).as_deref(), Some("U"), "L skipped, U against S");
        assert_eq!(better_rf_drive_walk(&eq, "L", weakens).as_deref(), Some("U"), "from the cell's own position");
        // U weakens only against L: once L is taken, U is compared with L and refused.
        let u_weaker_than_l = |b: &str, c: &str| c == "U" && b == "L";
        assert_eq!(better_rf_drive_walk(&eq, "S", u_weaker_than_l).as_deref(), Some("L"), "U against the running best L, not S");
        // L refused: U is compared with S, and taken.
        assert_eq!(better_rf_drive_walk(&eq, "S", |b, c| c == "L" || (c == "U" && b == "L")).as_deref(), Some("U"));
        assert_eq!(better_rf_drive_walk(&eq, "U", weakens), None, "the last: nothing after it");
        assert_eq!(better_rf_drive_walk(&eq, "H", |_, _| true), None, "every candidate weaker: none");
        assert_eq!(better_rf_drive_walk(&eq, "X", |_, _| false), None, "not among its equivalents");
    }

    /// `selectBetterRfDriveVtCell`'s test: at each scene's cell, every OUTPUT of the running best
    /// needs a same-named port on the candidate with rise AND fall drive resistance no larger.
    #[test]
    fn a_candidate_weakens_drive_when_either_transition_of_an_output_is_more_resistive() {
        use vyges_sta::liberty::Library;
        use vyges_sta::liberty_parse::parse;
        let cell = |name: &str, rise: f32, fall: f32, out: &str| {
            format!(
                r#"cell ({name}) {{ pin (A) {{ direction : input ; capacitance : 0.01 ; }} pin ({out}) {{ direction : output ; function : "A" ;
                  timing () {{ related_pin : "A" ; timing_sense : positive_unate ;
                    rise_transition (t) {{ values ("0, {rise}", "0, {rise}") ; }} fall_transition (t) {{ values ("0, {fall}", "0, {fall}") ; }} }} }} }}"#
            )
        };
        let text = format!(
            r#"library (l) {{ time_unit : "1ns" ; capacitive_load_unit (1, pf) ;
              lu_table_template (t) {{ variable_1 : input_net_transition ; variable_2 : total_output_net_capacitance ; index_1 ("0, 1") ; index_2 ("0, 1") ; }}
              {} {} {} {} }}"#,
            cell("B", 2.0, 2.0, "Z"),
            cell("FAST", 1.0, 1.0, "Z"),
            cell("FALLSLOW", 1.0, 3.0, "Z"),
            cell("OTHERPIN", 1.0, 1.0, "Y")
        );
        let libs = Libs { libs: vec![Library::read(&parse(&text).unwrap()).unwrap()], ..Default::default() };
        assert!(!weakens_drive(&libs, "B", "FAST"));
        assert!(!weakens_drive(&libs, "B", "B"), "equal is not weaker");
        assert!(weakens_drive(&libs, "B", "FALLSLOW"), "fall alone");
        assert!(weakens_drive(&libs, "FAST", "B"));
        assert!(weakens_drive(&libs, "B", "OTHERPIN"), "the output missing on the candidate");
    }

    /// Upstream d1c3ab4a914 (and the 3df123c405 family): the fix-rate exit is skipped only with a
    /// positive setup margin, and then when the initial or current TNS is not negative.
    #[test]
    fn the_fix_rate_exit_is_skipped_at_zero_tns_only_with_a_setup_margin() {
        assert!(fix_rate_unmeasurable(1e-12, 0.0, -1e-9), "initial TNS 0");
        assert!(fix_rate_unmeasurable(1e-12, -1e-9, 0.0), "current TNS 0");
        assert!(!fix_rate_unmeasurable(1e-12, -1e-9, -1e-10), "both violating: measured");
        assert!(!fix_rate_unmeasurable(0.0, 0.0, 0.0), "no margin: measured");
        assert!(!fix_rate_unmeasurable(-1e-12, 0.0, 0.0), "a negative margin is no margin");
    }

    /// Upstream 6c1ea36e45: `checkMaxCapOK(drvr, delta)` is `delta <= maxCapIncrease(drvr)` — 0
    /// for a violating driver, `max_cap - cap` within the limit, infinity without one — not `cap +
    /// delta <= max_cap`; the two differ where `cap + delta` rounds to `max_cap`.
    #[test]
    fn the_max_cap_check_compares_the_delta_with_the_headroom() {
        assert_eq!(max_cap_increase(1.0, 3.0, 2.0, true), 2.0);
        assert_eq!(max_cap_increase(4.0, 3.0, -1.0, true), 0.0, "violating: no growth");
        assert_eq!(max_cap_increase(1.0, 0.0, 0.0, true), f32::INFINITY, "no limit");
        assert_eq!(max_cap_increase(1.0, 3.0, 2.0, false), f32::INFINITY, "no scene");
        // The float boundary: cap + delta rounds down to max_cap (the old test passed), while
        // delta exceeds the headroom max_cap - cap (one ulp).
        let (cap, max_cap) = (1.0f32, 1.0f32 + f32::EPSILON);
        let delta = 1.4 * f32::EPSILON;
        assert!(cap + delta <= max_cap, "the old test: within");
        assert!(delta > max_cap_increase(cap, max_cap, max_cap - cap, true), "the headroom test: over");
    }

    /// Rule (`Graph::pinDrvrVertex`, one graph for every scene): a pin's vertex in another scene's
    /// graph is that pin on the same side. Graphs of one netlist share their ids; one whose ids
    /// have moved is asked by name, and gives what a pass over its vertices finds; a pin it does
    /// not have is none, never the vertex that has the id now.
    #[test]
    fn a_vertex_is_found_in_another_scenes_graph_by_its_pin_and_side() {
        use vyges_sta::liberty::{Cell, Direction, Library, Port};
        let port = |name: &str, direction: Direction| Port { name: name.into(), direction, ..Default::default() };
        let cell = Cell { name: "c".into(), ports: vec![port("A", Direction::Input), port("P", Direction::Bidirect), port("Y", Direction::Output)], ..Default::default() };
        let libs = vec![Library { cells: [("c".to_string(), cell)].into_iter().collect(), ..Default::default() }];
        let nl = |names: &[&str]| vyges_sta::netlist::Netlist { insts: names.iter().map(|n| vyges_sta::netlist::inst(*n, "c")).collect(), ports: Vec::new(), nets: Vec::new() };
        let (a, same, moved) = (nl(&["u1", "u2"]), nl(&["u1", "u2"]), nl(&["u0", "u2"]));
        let (a, same, moved) = (Graph::build(&libs, &a).unwrap(), Graph::build(&libs, &same).unwrap(), Graph::build(&libs, &moved).unwrap());
        for v in 0..a.vertices.len() {
            let pass = |g: &Graph<'_>| (0..g.vertices.len()).position(|x| g.vname(x) == a.vname(v) && g.vertices[x].is_driver == a.vertices[v].is_driver);
            assert_eq!(same_vertex(&a, &same, v), Some(v), "{}", a.vname(v));
            assert_eq!(same_vertex(&a, &moved, v), pass(&moved), "{}", a.vname(v));
            assert_eq!(same_vertex(&a, &moved, v).is_none(), a.vname(v).starts_with("u1/"));
        }
        // ids that have moved: u2 alone is where u1 was
        let short = nl(&["u2"]);
        let short = Graph::build(&libs, &short).unwrap();
        let found = (0..a.vertices.len()).filter(|&v| same_vertex(&a, &short, v).is_some_and(|u| u != v && short.vname(u) == a.vname(v))).count();
        assert_eq!(found, 4, "u2's four vertices, at other ids");
    }
}
