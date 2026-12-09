// SPDX-License-Identifier: Apache-2.0
//! `repair_design`, as the reference sequences it: `Resizer::repairDesign` (its preamble), then
//! `RepairDesign::repairDesign`. This file is only the sequence — each stage is one call, in the
//! reference's order, and does its work elsewhere — so a trace that diverges points at one line.
//!
//! A stage that is not implemented yet stops the run as `refused` with the stage named: a run
//! that did not do the repair never reports one.

use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::sync::Arc;

use vyges_sta::graph::{Graph, NetlistRef, SdcEnv};
use vyges_sta::liberty::{FALL, MAX, RISE};
use vyges_sta::netlist::Netlist;
use vyges_sta::incr::{EventCtx, IncTimer};

use crate::buffered_net::{self, WireRc};
use crate::design::Design;
use crate::driver_slew;
use crate::fanout;
use crate::preamble::{self, Libs, Master};
use crate::sizing::{self, Sizing};
use crate::timing::{self, Limits};
use crate::trace::{g9, Trace};
use crate::walk::{PreCheck, State, Walk};
use crate::Stop;

/// The `repair_design` arguments that reach the repair.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Args {
    /// `-max_wire_length`, meters; 0 for none.
    pub max_wire_length: f64,
    /// `-slew_margin`, `-cap_margin`, percent.
    pub slew_margin: f64,
    pub cap_margin: f64,
    /// `-pre_placement` (or the deprecated `-buffer_gain`): the early sizing round.
    pub pre_placement: bool,
    /// `Resizer::findResizeSlacks`' call (global placement's timing-driven mode): the max wire
    /// length is `resizeSlackPreamble`'s `findMaxWireLength1()` and no Tcl-level check runs.
    pub resize_slack: bool,
    /// `-reroute`: `tryRerouteNet` before the driver is resized or buffered (global-route
    /// parasitics only).
    pub reroute: bool,
    /// The search constraints `tryRerouteNet`'s `sta_->slack(drvr, max)` reads: set by the caller
    /// when `reroute` is on under global-route parasitics.
    pub search_sdc: Option<vyges_sta::sdc::Sdc>,
    /// The session's timer levels when the repair runs in a carried session (global placement's
    /// later reweights): the timer is levelized already, so `ensureLevelized` relevelizes from
    /// what the session's edits queued instead of levelizing afresh. `None`: the first timing.
    pub sta_levels: Option<BTreeMap<String, i32>>,
}

/// What the repair reads besides the arguments and the design it edits.
pub struct Inputs<'a> {
    pub libs: &'a Libs,
    pub masters: &'a BTreeMap<String, Master>,
    /// `dont_use_`: liberty `dont_use` cells plus `set_dont_use`.
    pub dont_use: &'a BTreeSet<String>,
    /// The constraints the slew limits read.
    pub limits: Limits,
    /// Every `create_clock`'s source pins (the clock network's roots).
    pub clock_sources: &'a [String],
    /// Database units per micron.
    pub dbu: i32,
    /// The signal wire RC (`wireSignal{H,V}{Resistance,Capacitance}`), per scene.
    pub wire_rc: Vec<WireRc>,
    /// The SDC loads and input slews the timer reads (net loads keyed by their driver pins).
    pub sdc: SdcEnv,
    /// The block's sizing restrictions.
    pub sizing_limits: crate::sizing::SizingLimits,
    /// Each master's signal terminals (the database's): the timer's pins are these.
    pub master_pins: HashMap<String, Vec<String>>,
    /// The session's clock-buffer pattern: which buffers `findBuffers` leaves out as clock buffers.
    pub clock_pattern: preamble::ClockPattern,
}

/// A run that reached its end.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Outcome {
    /// Drivers `repairNet` checked.
    pub nets_checked: usize,
    /// `repaired_net_count`: nets whose buffered net was walked or whose fanout was repaired.
    pub nets_repaired: usize,
    /// `inserted_buffer_count_`.
    pub inserted_buffers: usize,
    /// `reportViolationCounters`' counts: nets with a slew violation (driver, load, or one
    /// hidden by a forward-pass annotation), a capacitance violation, a fanout violation, a wire
    /// over the length limit; and drivers resized (`resize_count_`).
    pub slew_violations: usize,
    pub cap_violations: usize,
    pub fanout_violations: usize,
    pub length_violations: usize,
    pub resized: usize,
    /// `rerouted_nets_`: nets `tryRerouteNet` marked to be routed again, resistance-aware.
    pub rerouted: usize,
    /// Drivers `repairDriver` passed over: no net, dont_touch, connected by abutment, a clock.
    pub drivers_skipped: usize,
    /// Warnings the command writes before it repairs (`check_max_wire_length`: RSZ-0065).
    pub warnings: Vec<(&'static str, String)>,
    /// `check_max_wire_length`'s per-buffer lengths: (scene, buffer, meters), in computed order.
    pub max_wire_lengths: Vec<(usize, String, f64)>,
    /// The levelized drivers the repair walked (`driver_vertices.size()`: the progress table's
    /// "Remaining" at row 0).
    pub drivers: usize,
    /// The timer's levels once the repair's edits are relevelized (what the session's next
    /// `ensureLevelized` leaves): `None` without the incremental timer.
    pub levels: Option<BTreeMap<String, i32>>,
}

impl Outcome {
    /// The status word, settled in one place: `repaired` when the design changed (a buffer
    /// inserted, a driver resized, or a net rerouted); `up_to_date` when drivers were checked and
    /// none needed a change (the count is the evidence); `vacuous` when no driver was checked at all.
    pub fn settle(&self) -> &'static str {
        if self.inserted_buffers + self.resized + self.rerouted > 0 {
            "repaired"
        } else if self.nets_checked > 0 {
            "up_to_date"
        } else {
            "vacuous"
        }
    }

    /// `reportViolationCounters`: one line per non-zero count, in its order — `(code, text)`.
    pub fn summary(&self) -> Vec<(&'static str, String)> {
        let mut out = Vec::new();
        if self.slew_violations > 0 {
            out.push(("RSZ-0034", format!("Found {} slew violations.", self.slew_violations)));
        }
        if self.fanout_violations > 0 {
            out.push(("RSZ-0035", format!("Found {} fanout violations.", self.fanout_violations)));
        }
        if self.cap_violations > 0 {
            out.push(("RSZ-0036", format!("Found {} capacitance violations.", self.cap_violations)));
        }
        if self.length_violations > 0 {
            out.push(("RSZ-0037", format!("Found {} long wires.", self.length_violations)));
        }
        if self.resized > 0 {
            out.push(("RSZ-0039", format!("Resized {} instances.", self.resized)));
        }
        if self.rerouted > 0 {
            out.push(("RSZ-0044", format!("Rerouted {} nets.", self.rerouted)));
        }
        if self.inserted_buffers > 0 {
            out.push(("RSZ-0038", format!("Inserted {} buffers in {} nets.", self.inserted_buffers, self.nets_repaired)));
        }
        out
    }
}

/// `RepairDesign::init`'s `r_strongest_buffer_`: the least drive resistance over the buffers.
fn r_strongest_buffer(inputs: &Inputs<'_>, buffers: &[String]) -> f32 {
    buffers.iter().filter_map(|b| inputs.libs.link_cell(b)).map(preamble::buffer_drive_resistance).fold(f32::MAX, f32::min)
}

/// `Resizer::repairDesign` → `RepairDesign::repairDesign`.
pub fn repair_design(inputs: &Inputs<'_>, design: &mut dyn Design, args: &Args, trace: &mut Trace) -> Result<Outcome, Stop> {
    // The netlist's order held while the repair edits it (no index moves per repeater), then
    // put back in the database's.
    design.hold_netlist_order(true).map_err(|e| Stop::refused("RSZ-ORDER", e))?;
    crate::stage("rd:hold_order");
    let outcome = repair_design_held(inputs, design, args, trace);
    design.hold_netlist_order(false).map_err(|e| Stop::refused("RSZ-ORDER", e))?;
    outcome
}

/// [`repair_design`] with the netlist's order held.
fn repair_design_held(inputs: &Inputs<'_>, design: &mut dyn Design, args: &Args, trace: &mut Trace) -> Result<Outcome, Stop> {
    // Resizer::resizePreamble
    let lib = inputs.libs.default_library().ok_or_else(|| Stop::error("RSZ-LIB", "no liberty library read".into()))?;
    let equiv = sizing::make_equiv_cells(inputs.libs);
    let buffers = preamble::find_buffers_with(inputs.libs, inputs.masters, inputs.dont_use, true, &inputs.clock_pattern)?;
    let (tgt_slews, tgt_scene, target_loads) = preamble::find_target_loads(inputs.libs, &buffers.cells, inputs.dont_use);
    // check_max_wire_length (the command's Tcl, before repair_design_cmd): the same buffer list and
    // target slews (findMaxWireLength runs findBuffers and findTargetLoads too).
    let mwl = crate::max_wire_length::Ctx { libs: inputs.libs, buffers: &buffers.cells, tgt_slews, wire_rc: &inputs.wire_rc, master_pins: &inputs.master_pins };
    let (max_wire_length, warnings, max_wire_lengths) = if args.resize_slack {
        // `findMaxWireLength1()` (errors when no scene has a wire resistance: RSZ-0089)
        let mut lengths = Vec::new();
        let l = crate::max_wire_length::find_max_wire_length(&mwl, &mut lengths)?;
        if l == f64::NEG_INFINITY {
            return Err(Stop::error("RSZ-0089", "Could not find a resistance value for any corner. Cannot evaluate max wire length for buffer. Check over your `set_wire_rc` configuration".into()));
        }
        (l, Vec::new(), lengths)
    } else {
        let check = crate::max_wire_length::check_max_wire_length(&mwl, args.max_wire_length)?;
        (args.max_wire_length, check.warning.into_iter().collect::<Vec<(&'static str, String)>>(), check.lengths)
    };
    let slew_shape_factor = preamble::compute_slew_shape_factor(lib)?;
    crate::stage("rd:resizePreamble");

    // RepairDesign::repairDesign
    let r_strongest = r_strongest_buffer(inputs, &buffers.cells);
    crate::tpush!(trace, 
        "pre|shape={}|r_strongest={}|slew_margin={}|cap_margin={}|initial_sizing={}",
        g9(f64::from(slew_shape_factor)),
        g9(f64::from(r_strongest)),
        g9(args.slew_margin),
        g9(args.cap_margin),
        args.pre_placement
    );
    for (i, name) in buffers.cells.iter().enumerate() {
        let r = inputs.libs.link_cell(name).map_or(0.0, preamble::buffer_drive_resistance);
        let tl = target_loads.get(name).map_or(-1.0, |&l| f64::from(l));
        crate::tpush!(trace, "buf|{i}|{name}|{}|{}", g9(f64::from(r)), g9(tl));
    }
    crate::tpush!(trace, "lowest|{}", buffers.lowest);
    trace.ran(&["pre", "buf", "lowest"]);
    // checkSlewsPreamble, checkCapacitancesPreamble, checkFanoutPreamble, searchPreamble,
    // findAllArrivals: the timing graphs (one per scene), levelized, their delays found.
    let netlist = design.netlist_shared();
    let (mut graphs, fresh) = timer_preambles(inputs, &netlist)?;
    let level_names: Vec<String> = (0..graphs[0].vertices.len()).map(|v| graphs[0].vname(v)).collect();
    let level = session_levels(level_names.iter().map(String::as_str), fresh, args.sta_levels.as_ref());
    crate::stage("rd:preambles_findAllArrivals");
    if args.pre_placement {
        return Err(Stop::refused("RSZ-ABSENT", "the early sizing round (-pre_placement / -buffer_gain) is not modelled".into()));
    }
    // `checkSlewsPreamble` with a clock-scoped slew limit, then `findAllArrivals`: the pins' clock
    // domains, from this one search (nothing searches again during the repair).
    let pin_clocks = clock_domains_at_start(inputs, args, &graphs[0])?;
    // The forward pass: each load in order, each scene in order — a load over its limit in any
    // scene annotated in every scene of the mode at the smallest limit, kept, by pin name, for
    // the whole repair (`annotations_to_clean_up` is cleared only after it); its drivers remember
    // the last scene that violated.
    let loads = timing::ordered_load_pin_vertices(&graphs[0], &level);
    let items: Vec<Vec<(usize, usize, f32)>> = {
        let sc = timing::Scenes::new(&graphs);
        (0..graphs.len()).map(|k| loads.iter().filter_map(|&v| timing::load_limit(&sc, k, v, &inputs.limits, pin_clocks.as_ref()).map(|(vk, l)| (vk, v, l))).collect()).collect()
    };
    // The incremental timer from here: the design timed once, unannotated (`findAllArrivals`), then
    // the annotations re-timed from; every edit from the repair's start on is recorded for it.
    let hold = std::env::var_os("VYGES_RSZ_DCALC").is_none();
    let parasitics: Vec<_> = (0..graphs.len()).map(|k| design.parasitics(k)).collect();
    let mut incs = session_timers(&mut graphs, &netlist, &parasitics, args.sta_levels.as_ref()).map_err(|e| Stop::refused("RSZ-TIMER", e))?;
    crate::stage("rd:findDelays");
    let per_scene = timing::annotate_load_slews(&mut graphs, &mut incs, &items, &parasitics).map_err(|e| Stop::refused("RSZ-TIMER", e))?;
    let g0 = &graphs[0];
    let mut annotated: Vec<HashMap<String, f32>> = vec![HashMap::new(); graphs.len()];
    let mut drvr_with_load_slew_viol: HashMap<String, usize> = HashMap::new();
    let driver_index = timing::driver_index(g0);
    // Each scene's annotations by load, the first for a load as a scan of the list finds it: a
    // scan per load was O(loads x annotations) — on a large design (millions of loads, tens of
    // thousands annotated) longer than the whole repair.
    let by_load: Vec<HashMap<usize, &timing::Annotation>> = per_scene
        .iter()
        .map(|anns| {
            let mut m = HashMap::with_capacity(anns.len());
            for a in anns {
                m.entry(a.load).or_insert(a);
            }
            m
        })
        .collect();
    let mut net_drivers: HashMap<usize, Vec<usize>> = HashMap::new();
    let no_drivers: Vec<usize> = Vec::new();
    for &v in &loads {
        for (k, anns) in by_load.iter().enumerate() {
            if let Some(a) = anns.get(&v) {
                crate::tpush!(trace, "annot|{}|{}|{}", g0.vname(v), inputs.libs.scene_name(k), g9(f64::from(a.limit)));
                annotated[k].insert(g0.vname(v), a.limit);
                // only a scene whose own limit the load broke names its drivers
                if !a.violated {
                    continue;
                }
                // a net's drivers once per net, not once per annotated load on it (a pass over
                // every pin of the net each time: quadratic on a high-fanout net)
                let drivers = match g0.vertex_net[v] {
                    Some(n) => &*net_drivers.entry(n).or_insert_with(|| timing::net_drivers_in(g0, v, &driver_index)),
                    None => &no_drivers,
                };
                for &d in drivers.iter() {
                    drvr_with_load_slew_viol.insert(g0.vname(d), k);
                }
            }
        }
    }
    trace.ran(&["annot"]);
    crate::stage("rd:forward_pass");
    // Fix violations from outputs to inputs: the drivers, levelized ONCE, from the LAST.
    let drivers: Vec<String> = timing::levelized_drvr_vertices(g0, &level).into_iter().map(|d| g0.vname(d)).collect();
    crate::stage("rd:levelizedDrvrVertices");
    let timer = if hold {
        design.start_timer_edits().map_err(|e| Stop::refused("RSZ-TIMER", e))?;
        // the state by name: the repair's graphs are built under its own annotations
        for (inc, g) in incs.iter_mut().zip(graphs.iter_mut()) {
            inc.release(g).map_err(|e| Stop::refused("RSZ-TIMER", e))?;
        }
        Some(incs)
    } else {
        None
    };
    drop(graphs);
    // ⛔ not held into the repair: a second holder makes the design copy its netlist per edit
    drop(netlist);
    let sizing = Sizing { libs: inputs.libs, masters: inputs.masters, dont_use: inputs.dont_use, equiv: &equiv, target_loads: &target_loads, tgt_slews, tgt_scene, limits: inputs.sizing_limits, swappable_cache: Default::default(), clock_pattern: inputs.clock_pattern.clone() };
    let mut ctx = NetCtx {
        inputs,
        args,
        annotated: &annotated,
        drvr_with_load_slew_viol: &drvr_with_load_slew_viol,
        min_cap_load: timing::min_cap_load(&inputs.libs.libs),
        max_length: meters_to_dbu(max_wire_length, inputs.dbu),
        sizing: &sizing,
        slew_shape_factor,
        r_strongest_buffer: r_strongest,
        buffer_lowest_drive: &buffers.lowest,
        buffer_cells: &buffers.cells,
        vt_category_count: buffers.vt_category_count,
        pre: PreCheck::default(),
        checks: NetChecks { slew: true, cap: true, resize_drvr: true },
        timer,
        edit_log: EditLog { hold_values: hold && !design.route_slacks_possible() && std::env::var_os("VYGES_RSZ_TIMER_MAPS").is_none(), ..Default::default() },
        max_slacks: HashMap::new(),
        pin_clocks,
    };
    trace.ran(&["drv"]);
    crate::stage("rd:timer_export");
    let mut outcome = Outcome { warnings, max_wire_lengths, drivers: drivers.len(), ..Default::default() };
    // 🔑 **The graphs are HELD across drivers and rebuilt only after an edit.** `repairNet` times
    // its driver with `findDelays(drvr)` — that one driver, from the slews the graph holds — so
    // rebuilding the whole graph and re-timing every vertex for each driver is the same answer at
    // O(N) a driver: hours on a 10k-cell design (picorv32, 2026-10-15) where the reference takes
    // seconds. Drivers run from the outputs back, so what a driver reads (its instance's input
    // slews, upstream) is untouched by the nets already repaired (downstream); an edit changes the
    // netlist, and the held graphs are rebuilt and re-timed whole before the next driver.
    // ⚠️ `VYGES_RSZ_DCALC` (the delay-calculation dump) keeps the whole re-timing per driver.
    // ⛔ The netlist itself is held only by a design that keeps no change count: a second holder
    // makes the design copy its netlist for every edit.
    let held_copy = |d: &dyn Design| if d.netlist_generation().is_none() { Some(d.netlist_shared()) } else { None };
    let mut held_netlist = held_copy(&*design);
    let mut held_gen = design.netlist_generation();
    let mut held: Option<HeldGraphs<'_>> = None;
    // A debug-only switch (`VYGES_RSZ_DRIVER_WINDOW=start:count`): repair only that slice of the
    // drivers, in loop order, then report each driver's time and exit. Off when unset.
    let window = driver_window(drivers.len());
    let mut window_times: Vec<(usize, f64, usize)> = Vec::new();
    let mut window_rss: Option<u64> = None;
    let mut probed_start = false;
    for i in (0..drivers.len()).rev() {
        let started = window.map(|_| (std::time::Instant::now(), ctx.edit_log.end()));
        if let Some((from, to)) = window {
            let k = drivers.len() - 1 - i;
            if k < from {
                continue;
            }
            if window_rss.is_none() {
                window_rss = Some(rss_kb());
            }
            if k >= to {
                break;
            }
        }
        crate::tpush!(trace, "drv|{i}|{}", drivers[i]);
        // Changed since the graphs were made: the design's change count when it keeps one (equal
        // counts are equal netlists), else the netlists compared.
        let stale = match (held_gen, design.netlist_generation(), &held_netlist) {
            (Some(a), Some(b), _) => a != b,
            (_, _, Some(h)) => *design.netlist() != **h,
            _ => true,
        };
        if hold && (held.is_none() || stale) {
            // the index let go first, so the graphs' own can be taken over by the edit
            let old = held.take().map(|(g, index)| {
                drop(index);
                g
            });
            held_netlist = held_copy(&*design);
            held_gen = design.netlist_generation();
            held = Some(timer_held(inputs, design, &annotated, &mut ctx, old)?);
            if !probed_start {
                probed_start = true;
                if let Some((g, _)) = held.as_ref() {
                    probe_pins(g, None, "start");
                }
            }
        }
        held = repair_driver(design, &drivers[i], &mut ctx, &mut outcome, trace, held.take())?;
        if let Some((t, log0)) = started {
            window_times.push((i, t.elapsed().as_secs_f64() * 1e3, ctx.edit_log.end() - log0));
        }
    }
    crate::stage("rd:driver_loop");
    if window.is_some() {
        report_driver_window(&drivers, &window_times, &ctx.edit_log);
        let before = window_rss.unwrap_or(0);
        let after = rss_kb();
        let edits = window_times.iter().filter(|t| t.2 > 0).count().max(1);
        eprintln!("VYGWIN|rss|before {before} kB|after {after} kB|peak {} kB|retained {} kB|per driver that edited {:.1} kB", peak_rss_kb(), after as i64 - before as i64, (after as f64 - before as f64) / edits as f64);
        std::process::exit(0);
    }
    // The timers take each edit at the next graph build; the last driver's have none. With the
    // graph-edit trace on, they are applied here so the trace shows every edit the repair made.
    if std::env::var_os("VYGES_STA_GRAPH_TRACE").is_some() {
        if let Some(incs) = ctx.timer.as_mut() {
            let edits = design.take_timer_edits();
            let cx = EventCtx { libs: &inputs.libs.libs, ideal_clock_mode: false };
            for ev in &edits.events {
                incs[0].apply_event(&cx, ev).map_err(|e| Stop::refused("RSZ-TIMER", e))?;
            }
        }
    }
    // `ensureLevelized` at the session's next timing (`levelizedDrvrVertices` in fullyRebuffer, or
    // repair_timing's preamble): the edits the last drivers made relevelized on the final netlist.
    if let Some(incs) = ctx.timer.as_mut() {
        let old = held.take().map(|(g, index)| {
            drop(index);
            g
        });
        let g = timer_graphs(inputs, design, &annotated, incs, &mut ctx.edit_log, old)?;
        incs[0].relevelize(&g[0]).map_err(|e| Stop::refused("RSZ-TIMER", e))?;
        outcome.levels = Some(incs[0].levels.iter().map(|(k, v)| (k.to_string(), *v)).collect());
        held = Some((g, std::sync::Arc::new(HashMap::new())));
    }
    recycle_held(held);
    crate::stage("rd:final_relevelize");
    if std::env::var_os("VYGES_RSZ_EDIT_STATS").is_some() {
        let l = &ctx.edit_log;
        eprintln!("VYGEDIT|stats|in_place {}|fallback {}|built {}|events {}", l.in_place, l.fallback, l.built, l.end());
    }
    Ok(outcome)
}

/// A diagnostic (`VYGES_RSZ_PROBE_DRVR=pin[,pin...]:path`): the slews (max, rise/fall, per scene)
/// on every pin of each listed pin's instance, appended to `path` — for one driver when it is
/// checked (`check`), or for every listed instance (`start`, once the driver loop's graphs exist).
/// The pins' clock domains as `repairDesign`'s `findAllArrivals` leaves them, when a clock-scoped
/// slew limit is set (`haveClkSlewLimits`); `None` otherwise (no clock limit binds anything).
fn clock_domains_at_start(inputs: &Inputs<'_>, args: &Args, g: &Graph<'_>) -> Result<Option<timing::PinClockDomains>, Stop> {
    if inputs.limits.clock_slew_limits.is_empty() {
        return Ok(None);
    }
    let sdc = args.search_sdc.as_ref().ok_or_else(|| Stop::refused("RSZ-ABSENT", "a clock-scoped slew limit without search constraints".to_string()))?;
    let mut search = vyges_sta::search::Search::in_graph_order(g, sdc);
    search.find_arrivals().map_err(|e| Stop::refused("RSZ-TIMER", e))?;
    Ok(Some(timing::PinClockDomains::from_search(g, &search)))
}

fn probe_pins(gs: &[Graph<'_>], driver: Option<&str>, tag: &str) {
    use std::io::Write;
    let Some((pins, path)) = std::env::var("VYGES_RSZ_PROBE_DRVR").ok().and_then(|s| s.rsplit_once(':').map(|(a, b)| (a.to_string(), b.to_string()))) else {
        return;
    };
    let listed: Vec<&str> = pins.split(',').filter(|p| driver.is_none_or(|d| d == *p)).collect();
    if listed.is_empty() {
        return;
    }
    let insts: Vec<&str> = listed.iter().map(|p| p.rsplit_once('/').map_or("", |(i, _)| i)).collect();
    let Ok(mut f) = std::fs::OpenOptions::new().create(true).append(true).open(&path) else {
        return;
    };
    for (k, g) in gs.iter().enumerate() {
        for (v, x) in g.vertices.iter().enumerate() {
            if g.vname(v).rsplit_once('/').is_some_and(|(i, _)| insts.contains(&i)) {
                let _ = writeln!(f, "PROBE {tag} {} scene={k} {} drv={} slew_r={:e} slew_f={:e}", driver.unwrap_or("-"), g.vname(v), x.is_driver, g.slew[v][0][vyges_sta::liberty::MAX], g.slew[v][1][vyges_sta::liberty::MAX]);
            }
        }
    }
}

/// `VYGES_RSZ_DRIVER_WINDOW=start:count`: the half-open slice of loop positions to repair (position
/// 0 is the first driver the loop takes). None when unset or malformed.
fn driver_window(drivers: usize) -> Option<(usize, usize)> {
    let v = std::env::var("VYGES_RSZ_DRIVER_WINDOW").ok()?;
    let (a, b) = v.split_once(':')?;
    let start: usize = a.parse().ok()?;
    let count: usize = b.parse().ok()?;
    Some((start.min(drivers), start.saturating_add(count).min(drivers)))
}

/// This process's resident set (`VmRSS`, kB); 0 where `/proc` is absent.
fn rss_kb() -> u64 {
    proc_status_kb("VmRSS:")
}

/// This process's peak resident set (`VmHWM`, kB); 0 where `/proc` is absent.
fn peak_rss_kb() -> u64 {
    proc_status_kb("VmHWM:")
}

fn proc_status_kb(key: &str) -> u64 {
    let s = std::fs::read_to_string("/proc/self/status").unwrap_or_default();
    s.lines().find_map(|l| l.strip_prefix(key)).and_then(|v| v.trim().trim_end_matches("kB").trim().parse().ok()).unwrap_or(0)
}

/// The window's report on stderr: a log2 histogram of the per-driver times, the totals, and the
/// slowest drivers.
fn report_driver_window(drivers: &[String], times: &[(usize, f64, usize)], log: &EditLog<'_>) {
    let total: f64 = times.iter().map(|t| t.1).sum();
    let events: usize = times.iter().map(|t| t.2).sum();
    eprintln!("VYGWIN|drivers {}|ms {total:.1}|ms/driver {:.3}|log events {events}|graph calls in_place {} built {} fallback {}", times.len(), total / times.len().max(1) as f64, log.in_place, log.built, log.fallback);
    let mut hist = [0usize; 24];
    for t in times {
        let b = if t.1 < 0.001 { 0 } else { ((t.1 * 1e3).log2().max(0.0) as usize).min(23) };
        hist[b] += 1;
    }
    for (b, n) in hist.iter().enumerate().filter(|(_, n)| **n > 0) {
        eprintln!("VYGWIN|hist|<{:.3}ms|{n}", f64::from(1u32 << (b + 1)) / 1e3);
    }
    let mut slow: Vec<&(usize, f64, usize)> = times.iter().collect();
    slow.sort_by(|a, b| b.1.total_cmp(&a.1));
    for t in slow.iter().take(10) {
        eprintln!("VYGWIN|slow|{}|{}|{:.3}ms|{}", t.0, drivers[t.0], t.1, t.2);
    }
}

/// The graphs held across drivers and their pin index. Their clock pins are their own
/// (`ideal_clock`: set by the build ([`scene_graph`]), kept current by the edits ([`edit_graphs`])).
type HeldGraphs<'g> = (Vec<Graph<'g>>, std::sync::Arc<HashMap<String, usize>>);

/// Graphs done with: their allocations go to the next build (`Graph::recycle`) — a repair
/// rebuilds the graph after every edit, and most of a build is the pins it did not change.
fn recycle(graphs: Option<Vec<Graph<'_>>>) {
    graphs.into_iter().flatten().for_each(Graph::recycle);
}

/// [`recycle`] for held graphs: the index is let go first, so the next build can take it over.
fn recycle_held(held: Option<HeldGraphs<'_>>) {
    if let Some((graphs, index)) = held {
        drop(index);
        recycle(Some(graphs));
    }
}

/// `repairClkNets`' lines: RSZ-0047 / RSZ-0048, not `repairDesign`'s 0037 / 0038.
impl Outcome {
    pub fn clk_summary(&self) -> Vec<(&'static str, String)> {
        let mut out = Vec::new();
        if self.length_violations > 0 {
            out.push(("RSZ-0047", format!("Found {} long wires.", self.length_violations)));
        }
        if self.inserted_buffers > 0 {
            out.push(("RSZ-0048", format!("Inserted {} buffers in {} nets.", self.inserted_buffers, self.nets_repaired)));
        }
        out
    }
}

/// `Resizer::repairClkNets(max_wire_length)` → `RepairDesign::repairClkNets`: long wires in the
/// clock network, nothing else.
///
/// `resizePreamble` works on the ORDINARY buffers (lowest drive, target loads, equivalents), then
/// `buffer_cells_` is the CLOCK buffer list for the call — so `init`'s `r_strongest_buffer_` is
/// over the clock buffers. Sizing area / leakage limits are lifted, the margins are 0, and per
/// SDC clock (`clocks`: each clock's source pins, in SDC order), per pin of its clock NETWORK that
/// is a driver — the `PinSet` order, `pin_order` (dbNetwork's pin id) — `repairNet` with slew, cap
/// and fanout checks off and no driver resize. A special net (not in the timer) is passed over.
#[allow(clippy::too_many_arguments)]
pub fn repair_clk_nets(inputs: &Inputs<'_>, design: &mut dyn Design, clk_buffers: &[String], clocks: &[Vec<String>], pin_order: &dyn Fn(&str) -> u64, max_wire_length: f64, trace: &mut Trace) -> Result<Outcome, Stop> {
    repair_clk_nets_then(inputs, design, clk_buffers, clocks, pin_order, max_wire_length, trace, None)
}

/// `VYGES_RSZ_STAGES`: what the repair's timing state holds, counted (a memory probe's
/// attribution, not a measurement): per scene, the parasitics (nets, nodes, resistors, the bytes of
/// their node names) and the graph (vertices, edges, delay rows, whether its structure is shared
/// with the first scene's). One `VYGMEM` line each.
fn mem_footprint(design: &dyn Design, graphs: &[Graph<'_>]) {
    for (k, g) in graphs.iter().enumerate() {
        let p = design.parasitics(k);
        let (mut nodes, mut res, mut name_bytes, mut elmore) = (0usize, 0usize, 0usize, 0usize);
        for (net, np) in p {
            nodes += np.node_names.len();
            res += np.network.resistors.len();
            name_bytes += net.len() + np.node_names.iter().map(String::len).sum::<usize>();
            elmore += np.pi.as_ref().map_or(0, |pi| pi.elmore.len());
        }
        let rows: usize = g.delay.iter().map(Vec::len).sum();
        let shared = k > 0 && Arc::ptr_eq(&g.vertices, &graphs[0].vertices);
        eprintln!("VYGMEM|scene {k}|parasitics nets {}|nodes {nodes}|resistors {res}|name bytes {name_bytes}|elmore {elmore}|graph vertices {}|edges {}|delay rows {rows}|structure shared {shared}|netlist insts {}|nets {}", p.len(), g.vertices.len(), g.edges.len(), g.netlist.insts.len(), g.netlist.nets.len());
    }
}

/// What a caller reads from the repair's own first-scene timing graph once the repair is done:
/// the graph brought up to the repair's last edit, its parasitics updated and its delays found
/// ([`repair_clk_nets_then`]).
pub type AfterRepair<'c> = &'c mut dyn FnMut(&Graph<'_>) -> Result<(), String>;

/// [`repair_clk_nets`], then `after` on the repair's first-scene graph as the next timing query
/// sees it — the reference's next reader (the latency balancer's `ensureClkArrivals`) times the
/// one `Sta` the repair just updated. 🔑 Rule (OpenROAD: the repair loop's
/// `IncrementalParasiticsGuard` ends with `updateParasitics()`, every net the repair left invalid
/// estimated; then `Sta::searchPreamble` → `findDelays()` is INCREMENTAL on that graph — the
/// delays the edits invalidated, not a new graph timed whole). Not run when the repair held no
/// graphs (`VYGES_RSZ_DCALC`, no clock): the caller times afresh.
#[allow(clippy::too_many_arguments)]
pub fn repair_clk_nets_then(inputs: &Inputs<'_>, design: &mut dyn Design, clk_buffers: &[String], clocks: &[Vec<String>], pin_order: &dyn Fn(&str) -> u64, max_wire_length: f64, trace: &mut Trace, after: Option<AfterRepair<'_>>) -> Result<Outcome, Stop> {
    // Resizer::resizePreamble
    let lib = inputs.libs.default_library().ok_or_else(|| Stop::error("RSZ-LIB", "no liberty library read".into()))?;
    let equiv = sizing::make_equiv_cells(inputs.libs);
    let buffers = preamble::find_buffers_with(inputs.libs, inputs.masters, inputs.dont_use, true, &inputs.clock_pattern)?;
    let (tgt_slews, tgt_scene, target_loads) = preamble::find_target_loads(inputs.libs, &buffers.cells, inputs.dont_use);
    let slew_shape_factor = preamble::compute_slew_shape_factor(lib)?;
    // RepairDesign::repairClkNets: init over buffer_cells_ = clk_buffers_.
    let r_strongest = r_strongest_buffer(inputs, clk_buffers);
    let args = Args { max_wire_length, ..Args::default() };
    let lifted = crate::sizing::SizingLimits { area: None, leakage: None, ..inputs.sizing_limits };
    let sizing = Sizing { libs: inputs.libs, masters: inputs.masters, dont_use: inputs.dont_use, equiv: &equiv, target_loads: &target_loads, tgt_slews, tgt_scene, limits: lifted, swappable_cache: Default::default(), clock_pattern: inputs.clock_pattern.clone() };
    let annotated: Vec<HashMap<String, f32>> = vec![HashMap::new(); inputs.libs.scene_count()];
    let no_viol = HashMap::new();
    let mut ctx = NetCtx {
        inputs,
        args: &args,
        annotated: &annotated,
        drvr_with_load_slew_viol: &no_viol,
        min_cap_load: timing::min_cap_load(&inputs.libs.libs),
        max_length: meters_to_dbu(max_wire_length, inputs.dbu),
        sizing: &sizing,
        slew_shape_factor,
        r_strongest_buffer: r_strongest,
        buffer_lowest_drive: &buffers.lowest,
        buffer_cells: &buffers.cells,
        vt_category_count: buffers.vt_category_count,
        pre: PreCheck::default(),
        checks: NetChecks { slew: false, cap: false, resize_drvr: false },
        timer: None,
        edit_log: EditLog::default(),
        max_slacks: HashMap::new(),
        pin_clocks: None,
    };
    let mut outcome = Outcome::default();
    // 🔑 `sta_->findDelays()` once, then `repairNet`'s `findDelays(drvr)` per clock driver, on the
    // INCREMENTAL timer `repairDesign` runs on: the graphs are timed whole once, held across
    // drivers, and after an edit brought on by the edit (in place, the timer's state imported) —
    // not built and re-timed whole. Reference rule (OpenROAD `RepairDesign::repairClkNets` →
    // `repairNet` on the one `sta::Graph`, whose `GraphDelayCalc` takes each edit through the
    // network callbacks). Re-timing every scene's whole graph per inserted buffer was minutes per
    // edit on a large design.
    // ⚠️ `VYGES_RSZ_DCALC` (the delay-calculation dump) keeps the whole re-timing per driver.
    let hold = std::env::var_os("VYGES_RSZ_DCALC").is_none();
    let mut held: Option<HeldGraphs<'_>> = None;
    if hold {
        ctx.edit_log.hold_values = !design.route_slacks_possible() && std::env::var_os("VYGES_RSZ_TIMER_MAPS").is_none();
        let netlist = design.netlist_shared();
        let mut graphs = current_graphs(inputs, &netlist, &annotated)?;
        crate::stage("rcn_graphs");
        if crate::prof::enabled() {
            mem_footprint(&*design, &graphs);
        }
        find_all_delays(&mut graphs, &*design, "repair_clk_nets")?;
        crate::stage("rcn_find_delays");
        design.start_timer_edits().map_err(|e| Stop::refused("RSZ-TIMER", e))?;
        let mut incs: Vec<IncTimer> = Vec::with_capacity(graphs.len());
        // 🔑 The graphs just timed whole ARE the timer's graphs: each holds its scene's values as
        // timed and is handed to the first clock's repair as the held set (edited in place from
        // here), not written out by name, let go, built again and read back. Reference rule
        // (OpenROAD `repairClkNets`: `sta_->findDelays()` on the one `sta::Graph`, which every
        // `repairNet` then reads and edits). On a large design the copy, the rebuild and the read-back
        // were two minutes. Only with the values held by the graphs (`hold_values`); else by name.
        for g in graphs.iter_mut() {
            // as `repairDesign`: the first scene's timer keeps the levels, cells and net
            // drivers and takes each edit; the others follow it
            let mut t = IncTimer::default();
            if let Some(first) = incs.first() {
                t.follow(first);
            }
            t.trace_edits = incs.is_empty();
            t.track_netlist(&netlist);
            t.relevelize(g).map_err(|e| Stop::refused("RSZ-TIMER", e))?;
            if ctx.edit_log.hold_values {
                t.hold_timed(g).map_err(|e| Stop::refused("RSZ-TIMER", e))?;
            } else {
                t.export(g);
            }
            t.delays_exist = true;
            incs.push(t);
        }
        if ctx.edit_log.hold_values {
            // they stand at the log's start: the first `timer_held` takes them in place
            for g in graphs.iter_mut() {
                g.edit_seq = Some(ctx.edit_log.end());
            }
            held = Some((graphs, Arc::new(HashMap::new())));
            // the one graph set built (`VYGES_RSZ_EDIT_STATS`): every later call edits it in place
            ctx.edit_log.built += 1;
        } else {
            drop(graphs);
        }
        drop(netlist);
        crate::stage("rcn_export");
        ctx.timer = Some(incs);
    }
    // Each clock's network pins are taken BEFORE its repair ("make a copy in case the set of pins
    // is updated"); a later clock sees the buffers an earlier one inserted.
    for sources in clocks {
        let mut drivers: Vec<String> = if hold {
            let old = held.take().map(|(g, index)| {
                drop(index);
                g
            });
            let h = timer_held(inputs, design, &annotated, &mut ctx, old)?;
            crate::stage("rcn_timer_held");
            let g0 = &h.0[0];
            let d = timing::clock_pins(g0, sources).into_iter().filter(|&v| g0.vertices[v].is_driver).map(|v| g0.vname(v)).collect();
            held = Some(h);
            d
        } else {
            let netlist = design.netlist_shared();
            let graphs = current_graphs(inputs, &netlist, &annotated)?;
            let g0 = &graphs[0];
            timing::clock_pins(g0, sources).into_iter().filter(|&v| g0.vertices[v].is_driver).map(|v| g0.vname(v)).collect()
        };
        drivers.sort_by_key(|p| pin_order(p));
        // ⛔ the netlist itself is held only by a design that keeps no change count: a second
        // holder makes the design copy its netlist for every edit (as `repairDesign`)
        let held_copy = |d: &dyn Design| if d.netlist_generation().is_none() { Some(d.netlist_shared()) } else { None };
        let mut held_gen = design.netlist_generation();
        let mut held_netlist = held_copy(&*design);
        for name in drivers {
            if !hold {
                let netlist = design.netlist_shared();
                let graphs = current_graphs(inputs, &netlist, &annotated)?;
                let g0 = &graphs[0];
                let Some(drvr) = crate::timing::vertex_named(g0, &name, true) else { continue };
                let Some(n) = g0.vertex_net[drvr] else { continue };
                let net = netlist.nets[n].name.clone();
                outcome.nets_checked += 1;
                repair_net(design, graphs, drvr, &net, false, None, &mut ctx, &mut outcome, trace, None)?;
                continue;
            }
            let stale = match (held_gen, design.netlist_generation(), &held_netlist) {
                (Some(a), Some(b), _) => a != b,
                (_, _, Some(h)) => *design.netlist() != **h,
                _ => true,
            };
            if held.is_none() || stale {
                let old = held.take().map(|(g, index)| {
                    drop(index);
                    g
                });
                held = Some(timer_held(inputs, design, &annotated, &mut ctx, old)?);
                held_gen = design.netlist_generation();
                held_netlist = held_copy(&*design);
            }
            let (graphs, index) = held.take().expect("held graphs");
            let g0 = &graphs[0];
            // by the held index while it stands for these graphs (their vertex count is its build's)
            let by_index = (index.len() == g0.vertices.len()).then(|| index.get(&name).copied().filter(|&d| g0.vertices[d].is_driver)).flatten();
            let found = by_index.or_else(|| crate::timing::vertex_named(g0, &name, true)).and_then(|d| g0.vertex_net[d].map(|n| (d, n)));
            let Some((drvr, n)) = found else {
                held = Some((graphs, index));
                continue;
            };
            let net = g0.netlist.nets[n].name.clone();
            outcome.nets_checked += 1;
            // on the timer `repairNet` never reads the held index, and the graphs are edited in
            // place: holding it across the repair would make every edit copy the whole index
            drop(index);
            let graphs = repair_net(design, graphs, drvr, &net, false, None, &mut ctx, &mut outcome, trace, None)?;
            let index = graphs[0].pin_index();
            held = Some((graphs, index));
        }
    }
    let after_wanted = after.is_some();
    if let (Some(after), Some((graphs, index))) = (after, if after_wanted { held.take() } else { None }) {
        drop(index);
        // the guard's `updateParasitics()`: each net left invalid estimated, its delays invalid
        design.update_parasitics().map_err(|e| Stop::refused("RSZ-TIMER", e))?;
        // the graphs brought up to the last edit, then `findDelays()` on the first scene's
        let (mut graphs, index) = timer_held(inputs, design, &annotated, &mut ctx, Some(graphs))?;
        let incs = ctx.timer.as_mut().expect("held graphs run on the timer");
        incs[0].find_delays(&mut graphs[0], design.parasitics(0), None).map_err(|e| Stop::refused("RSZ-TIMER", e))?;
        crate::stage("rcn_after_delays");
        after(&graphs[0]).map_err(|e| Stop::refused("RSZ-TIMER", e))?;
        held = Some((graphs, index));
    }
    recycle_held(held);
    if std::env::var_os("VYGES_RSZ_EDIT_STATS").is_some() {
        let l = &ctx.edit_log;
        eprintln!("VYGEDIT|stats|in_place {}|fallback {}|built {}|events {}", l.in_place, l.fallback, l.built, l.end());
    }
    Ok(outcome)
}

/// `Resizer::metersToDbu`: rounded (`lround`), masked to a non-negative `int`.
fn meters_to_dbu(dist: f64, dbu: i32) -> i64 {
    ((dist * f64::from(dbu) * 1e6).round() as i64) & i64::from(i32::MAX)
}

/// What `repairNet` reads besides the design.
struct NetCtx<'a, 'b> {
    inputs: &'b Inputs<'a>,
    args: &'b Args,
    /// The forward pass's annotated load slews, per scene, by pin.
    annotated: &'b [HashMap<String, f32>],
    /// `drvr_with_load_slew_viol`: a driver of an annotated load, and the scene it was in.
    drvr_with_load_slew_viol: &'b HashMap<String, usize>,
    min_cap_load: f32,
    max_length: i64,
    sizing: &'b Sizing<'b>,
    slew_shape_factor: f32,
    r_strongest_buffer: f32,
    buffer_lowest_drive: &'b str,
    /// `buffer_cells_`, the pruned buffer list (the slew pre-check's input slews average it).
    buffer_cells: &'b [String],
    /// The buffer list's VT categories (`getVTEquivCells`: none below two).
    vt_category_count: usize,
    /// `PreChecks`, made once per `repairDesign` and kept across nets.
    pre: PreCheck,
    /// `repairNet`'s `check_slew`, `check_cap`, `resize_drvr`: on for `repairDesign`, off for
    /// `repairClkNets`. `makeFanoutRepeater` passes them on to the repeater's net unchanged.
    checks: NetChecks,
    /// The incremental timer (one per scene), held across drivers by `repairDesign`: the state
    /// every graph is built into, and the reference's two delay calls made on it —
    /// `findDelays(drvr)` (one vertex) and `Sta::findDelays(drvr)` (the queue up to its level).
    /// `None`: every edit re-times the graphs whole (`repairClkNets`, the `VYGES_RSZ_DCALC` dump).
    timer: Option<Vec<IncTimer>>,
    /// The edits the timers have taken, which a held graph replays to be edited in place.
    edit_log: EditLog<'a>,
    /// `tryRerouteNet`'s driver max slacks, by pin, from the last full search ([`driver_max_slack`]).
    max_slacks: HashMap<String, f32>,
    /// The pins' clock domains from the repair's one search, when a clock-scoped slew limit is set
    /// (`haveClkSlewLimits`): `maxInputSlew(pin)`, `checkSlew` / `checkLoadSlews` with clocks,
    /// `repairDriverSlew`'s and the repeaters' clock limits read them.
    pin_clocks: Option<timing::PinClockDomains>,
}

/// The `repairNet` switches a caller holds for a whole run.
#[derive(Debug, Clone, Copy)]
struct NetChecks {
    slew: bool,
    cap: bool,
    resize_drvr: bool,
}

/// The timer's graph over a netlist for scene `k` (its libraries' cells), with the SDC environment.
pub fn timer_graph<'n>(libs: &'n Libs, k: usize, netlist: &'n vyges_sta::netlist::Netlist, sdc: &SdcEnv, master_pins: &HashMap<String, Vec<String>>) -> Result<Graph<'n>, Stop> {
    let mut g = Graph::build_with_pins(libs.scene_slice(k), netlist, Some(master_pins)).map_err(|e| Stop::refused("RSZ-TIMER", e))?;
    g.sdc = sdc.clone();
    Ok(g)
}

/// [`timer_graph`] holding the netlist itself, so it outlives the caller's borrow of the design.
pub(crate) fn timer_graph_shared<'n>(libs: &'n Libs, k: usize, netlist: Arc<Netlist>, sdc: &SdcEnv, master_pins: &HashMap<String, Vec<String>>) -> Result<Graph<'n>, Stop> {
    let mut g = Graph::build_shared(libs.scene_slice(k), netlist, Some(master_pins)).map_err(|e| Stop::refused("RSZ-TIMER", e))?;
    g.sdc = sdc.clone();
    Ok(g)
}

/// Scene `k`'s graph as repair_design times it: its clocks are ideal (a propagated clock is
/// refused), so a register's clock-to-output arc reads the clock's own slew (`idealClkSlew`: its
/// `set_clock_transition`, else 0), not its pin's — which a clock wire's parasitics (global-route
/// ones) make non-zero.
fn scene_graph<'n>(inputs: &Inputs<'n>, k: usize, netlist: NetlistRef<'n>) -> Result<Graph<'n>, Stop> {
    let libs = inputs.libs.scene_slice(k);
    let mut g = match netlist {
        NetlistRef::Borrowed(nl) => Graph::build_with_pins(libs, nl, Some(&inputs.master_pins)),
        NetlistRef::Shared(nl) => Graph::build_shared(libs, nl, Some(&inputs.master_pins)),
    }
    .map_err(|e| Stop::refused("RSZ-TIMER", e))?;
    g.sdc = inputs.sdc.clone();
    timing::set_ideal_clock(&mut g, inputs.clock_sources);
    Ok(g)
}

/// The scene whose libraries are the link's (the first read): the structure every scene shares
/// is built over its cells ([`scene_graphs`]).
fn link_scene(inputs: &Inputs<'_>) -> usize {
    inputs.libs.link_scene.filter(|&k| k < inputs.libs.scene_count()).unwrap_or(0)
}

/// Every scene's graph as repair_design times it ([`scene_graph`]), as the reference holds them:
/// ONE structure over the LINK cells, each scene a view of it with its own libraries, arc-set map
/// and slews and delays ([`vyges_sta::scenes`]). Scenes whose libraries cannot share the link
/// structure (a cell missing, in another library position, or an arc set not found by key) are
/// each built on their own, as before (`VYGES_RSZ_EDIT_STATS` says why).
fn scene_graphs<'n>(inputs: &Inputs<'n>, netlist: NetlistRef<'n>) -> Result<Vec<Graph<'n>>, Stop> {
    let n = inputs.libs.scene_count();
    let link_k = link_scene(inputs);
    let link = scene_graph(inputs, link_k, netlist.clone())?;
    let slices: Vec<&'n [vyges_sta::liberty::Library]> = (0..n).map(|k| inputs.libs.scene_slice(k)).collect();
    match vyges_sta::scenes::scene_views(link, link_k, &slices) {
        Ok(mut views) => {
            for (k, g) in views.iter_mut().enumerate() {
                if k != link_k {
                    g.sdc = inputs.sdc.clone();
                    timing::set_ideal_clock(g, inputs.clock_sources);
                }
            }
            Ok(views)
        }
        Err((link, why)) => {
            if std::env::var_os("VYGES_RSZ_EDIT_STATS").is_some() {
                eprintln!("VYGEDIT|unshared|{why}");
            }
            let mut link = Some(link);
            (0..n).map(|k| if k == link_k { Ok(link.take().expect("the link scene once")) } else { scene_graph(inputs, k, netlist.clone()) }).collect()
        }
    }
}

/// The timing graphs (one per scene) over the design as it is NOW, each with its scene's
/// forward-pass annotations applied. They hold the netlist (shared), so they outlive the caller's
/// handle on it — a graph edited in place ([`timer_graphs`]) moves to the next one.
fn current_graphs<'n>(inputs: &Inputs<'n>, netlist: &Arc<Netlist>, annotated: &[HashMap<String, f32>]) -> Result<Vec<Graph<'n>>, Stop> {
    let mut graphs = scene_graphs(inputs, NetlistRef::Shared(netlist.clone()))?;
    for (k, g) in graphs.iter_mut().enumerate() {
        // each scene's max annotations, rise and fall, by pin name (a name shared by a bidirect
        // pin's two vertices annotates both: `vyges_sta::scenes::mode_slew_annotations`)
        let by_pin: HashMap<String, vyges_sta::graph::SlewAnnotation> = annotated[k].iter().map(|(name, &l)| (name.clone(), vyges_sta::graph::slew_annotation(&[RISE, FALL], &[MAX], l))).collect();
        g.slew_annotated = vyges_sta::scenes::mode_slew_annotations(g, &by_pin);
    }
    Ok(graphs)
}

/// The netlist edits the timers have taken, in order — what a graph made earlier replays to catch
/// up ([`Graph::edit_seq`]: how far into it the graph is) — and how often graphs were edited in
/// place, made again because an edit could not be (`fallback`), or made new.
#[derive(Default)]
struct EditLog<'n> {
    /// The timers' slews and delays are HELD by the one set of graphs edited in place (the
    /// reference's delay calculator keeps them in its one graph), not kept again by name
    /// ([`IncTimer::hold_in`]). Off when a second set may be timed beside it (a resistance-aware
    /// router's mid-update slacks) or with `VYGES_RSZ_TIMER_MAPS` set.
    hold_values: bool,
    /// The events from `base` on: those before it every graph still held has replayed
    /// ([`EditLog::trim`]). A place in the log (`Graph::edit_seq`) counts from the first event.
    events: Vec<String>,
    base: usize,
    in_place: usize,
    fallback: usize,
    built: usize,
    /// Graphs a caller let go (a net's own graphs once its held ones are handed back, a
    /// mid-update search's): edited forward from their place in the log for a caller that holds
    /// none. A fanout repeater's net is not one: it is repaired on the outer net's graphs.
    spare: Option<Vec<Graph<'n>>>,
    /// Per take of the design's edits, the events' length after it and the netlist slots it
    /// changed (`None`: slots moved or were not kept — the graphs compare the netlists whole).
    slots: Vec<(usize, Option<vyges_sta::graph::SlotDelta>)>,
}

impl<'n> EditLog<'n> {
    /// The log's end: the place of a graph that has replayed every event.
    fn end(&self) -> usize {
        self.base + self.events.len()
    }

    /// The events after place `seq`; `None` when they were trimmed (the graph is built again).
    fn since(&self, seq: usize) -> Option<&[String]> {
        self.events.get(seq.checked_sub(self.base)?..)
    }

    /// The events before `upto` (and the spare's place, when it lags) let go: every graph still
    /// held stands at or past it. An event lists the pins on its net, so a log kept whole grew
    /// O(fanout) per moved load — gigabytes over a high-fanout design. A graph behind the trim
    /// cannot replay and is built again (counted), never edited from a partial log.
    fn trim(&mut self, upto: usize) {
        let spare = self.spare.iter().flatten().filter_map(|g| g.edit_seq).min();
        let upto = spare.map_or(upto, |s| s.min(upto)).min(self.end());
        if upto > self.base {
            self.events.drain(..upto - self.base);
            self.base = upto;
            self.slots.retain(|(end, _)| *end >= upto);
        }
    }

    /// The slots changed by the takes after event `seq` (a graph's place in the log): `None` when
    /// one of them did not keep its slots.
    fn slots_since(&self, seq: usize) -> Option<vyges_sta::graph::SlotDelta> {
        // a take that lost its slots counts from its own end too: one with no events ends where a
        // graph made just before it stands
        let first = self.slots.partition_point(|(end, _)| *end < seq);
        let mut all = vyges_sta::graph::SlotDelta::default();
        for (end, d) in &self.slots[first..] {
            match d {
                Some(d) if *end > seq => all.extend(d),
                Some(_) => {}
                None => return None,
            }
        }
        Some(all)
    }

    /// Kept as the spare; the one it replaces is further behind in the log.
    fn keep(&mut self, gs: Vec<Graph<'n>>) {
        if gs.iter().all(|g| g.edit_seq.is_some()) {
            recycle(self.spare.replace(gs));
        } else {
            recycle(Some(gs));
        }
    }
}

/// [`current_graphs`] holding the incremental timer's state: the edits since the last call
/// replayed into each scene's timer (`dbStaCbk`), `delaysInvalidFromFanin` on every pin of each net
/// the estimator updated, then the state imported. Clock-pin swaps and clock nets are invalidated
/// as any other (the reference spares them in ideal-clock mode; more invalid is only more work).
///
/// 🔑 `old`, the graphs the caller holds, are EDITED IN PLACE by the same edits rather than built
/// again (the reference's graph takes every edit through the same callbacks): each replays the log
/// from its own place in it. An edit not made in place (a deletion, a port), or a graph whose place
/// is not known, is built again. ⚠️ `VYGES_RSZ_GRAPH_REBUILD` builds every time;
/// `VYGES_STA_CHECK_EDIT` checks each edited graph against a fresh build.
#[allow(clippy::too_many_arguments)]
fn timer_graphs<'n>(inputs: &Inputs<'n>, design: &mut dyn Design, annotated: &[HashMap<String, f32>], incs: &mut [IncTimer], log: &mut EditLog<'n>, old: Option<Vec<Graph<'n>>>) -> Result<Vec<Graph<'n>>, Stop> {
    let _p = crate::prof::Span::new(2);
    let mut edits = design.take_timer_edits();
    crate::prof::items(2, edits.events.len() as u64);
    // moved, not copied: a connect event lists its net's pins, so a copy is O(fanout) per event
    let first = log.end();
    let evented = !edits.events.is_empty();
    log.events.append(&mut edits.events);
    // a take with slots changed and no event to place it by is not known to the graphs
    let slots = edits.slots.clone().filter(|d| evented || (d.insts.is_empty() && d.nets.is_empty()));
    log.slots.push((log.end(), slots));
    // the design's netlist, held only while the graphs are brought on (see `repair_design`)
    let netlist = &design.netlist_shared();
    // a caller holding none takes the spare
    let old = old.or_else(|| log.spare.take()).filter(|_| std::env::var_os("VYGES_RSZ_GRAPH_REBUILD").is_none());
    // `VYGES_RSZ_EDIT_STATS`: one line per call — how the graphs were brought on, the events
    // replayed, and the time it took (a rebuild is O(design), an edit in place is not)
    let started = std::time::Instant::now();
    let (mut graphs, how) = match old.map(|gs| edit_graphs(inputs, gs, netlist, log)) {
        Some(Ok(gs)) => {
            log.in_place += 1;
            (gs, "in_place")
        }
        Some(Err(mut gs)) => {
            // the values the failed graphs held, back by name before they go
            for (inc, g) in incs.iter_mut().zip(gs.iter_mut()) {
                if inc.holds(g) {
                    inc.release(g).map_err(|e| Stop::refused("RSZ-TIMER", e))?;
                }
            }
            log.fallback += 1;
            recycle(Some(gs));
            (current_graphs(inputs, netlist, annotated)?, "fallback")
        }
        None => {
            log.built += 1;
            (current_graphs(inputs, netlist, annotated)?, "built")
        }
    };
    if std::env::var_os("VYGES_RSZ_EDIT_STATS").is_some() {
        eprintln!("VYGEDIT|call|{how}|{}|{}|{:.3}ms", log.end() - first, log.end(), started.elapsed().as_secs_f64() * 1e3);
    }
    let cx = EventCtx { libs: &inputs.libs.libs, ideal_clock_mode: false };
    let new_events = log.since(first).expect("the log is trimmed only at a held refresh, never inside a call");
    // each edit taken ONCE for every scene's timer (the first leads, the others follow)
    for ev in new_events {
        vyges_sta::incr::apply_event_scenes(incs, &cx, ev).map_err(|e| Stop::refused("RSZ-TIMER", e))?;
    }
    for (g, inc) in graphs.iter_mut().zip(incs.iter_mut()) {
        g.edit_seq = Some(log.end());
        for net in &edits.updated_nets {
            // by the design's name map when this is its netlist, not a pass over every net
            let slot = if std::ptr::eq(design.netlist(), &**netlist) { design.net_slot(net) } else { netlist.nets.iter().position(|n| &n.name == net) };
            let Some(n) = slot.map(|k| &netlist.nets[k]) else { continue };
            crate::prof::items(8, n.pins.len() as u64);
            let mut buf = String::new();
            for c in &n.pins {
                inc.delays_invalid_from(netlist.pin_name_into(c, &mut buf));
            }
        }
        inc.import(g);
        if log.hold_values {
            g.hold_failed = true;
            inc.hold_in(g).map_err(|e| Stop::refused("RSZ-TIMER", e))?;
        }
    }
    if std::env::var_os("VYGES_STA_CHECK_EDIT").is_some() {
        let mut fresh = current_graphs(inputs, netlist, annotated)?;
        for (k, (g, f)) in graphs.iter_mut().zip(fresh.iter_mut()).enumerate() {
            // held values: lent to the check by name, then held again
            let held = incs[k].holds(g);
            if held {
                incs[k].release(g).map_err(|e| Stop::refused("RSZ-TIMER", e))?;
            }
            incs[k].import(f);
            if let Some(why) = edited_differs(g, f, &incs[k], &incs[0].delay_queue) {
                return Err(Stop::refused("RSZ-EDIT", format!("scene {k}, edit {}: {why}", log.end())));
            }
            if held {
                incs[k].hold_in(g).map_err(|e| Stop::refused("RSZ-TIMER", e))?;
            }
        }
    }
    Ok(graphs)
}

/// The edits `old` has not seen made on it in place — ONCE, through the link scene, when the
/// scenes share one structure ([`vyges_sta::scenes::apply_edits`]) — each graph then on `netlist`,
/// its clock pins walked again (`ideal_clock`: the existing vertices keep their indices, so its
/// annotations stand). `Err`: the graphs handed back, unusable — an edit was not made in place.
fn edit_graphs<'n>(inputs: &Inputs<'n>, mut gs: Vec<Graph<'n>>, netlist: &Arc<Netlist>, log: &EditLog<'_>) -> Result<Vec<Graph<'n>>, Vec<Graph<'n>>> {
    // every scene stands at one place in the log (they are brought on together)
    let Some(seq) = gs[0].edit_seq.filter(|&s| s <= log.end()) else { return Err(gs) };
    if gs.iter().any(|g| g.edit_seq != Some(seq)) {
        return Err(gs);
    }
    // behind the trim: its events are gone, so it is built again
    let Some(events) = log.since(seq) else { return Err(gs) };
    // the slots the takes since changed, when they kept them: the graph's own netlist patched
    // there (O(edit)); else the two netlists compared and the design's taken (O(design))
    let slots = log.slots_since(seq);
    let done = vyges_sta::scenes::apply_edits(&mut gs, link_scene(inputs), |g| match &slots {
        Some(slots) => g.apply_edits_held(events, netlist, slots, Some(&inputs.master_pins)),
        None => g.apply_edits(events, netlist.clone(), Some(&inputs.master_pins)),
    });
    if let Err(why) = done {
        if std::env::var_os("VYGES_RSZ_EDIT_STATS").is_some() {
            eprintln!("VYGEDIT|fallback|{why}");
        }
        return Err(gs);
    }
    for g in gs.iter_mut() {
        if clock_touched(g, events) {
            g.ideal_clock = timing::clock_pins(g, inputs.clock_sources).into_iter().collect();
        }
    }
    Ok(gs)
}

/// Can these edits change the graph's clock pins (`findClkPins` from the clock sources)? Only
/// through an edge into or out of one (an instance pin's or a port's), or a swap of an instance with one: each names a clock pin
/// — the pin itself, a pin on its net, a pin of the swapped instance. An instance made has no
/// edges to anything yet. Read before the edits are made (the set and indices are the old
/// graph's; an old vertex keeps its index). An event not known here: yes.
fn clock_touched(g: &Graph<'_>, events: &[String]) -> bool {
    if g.ideal_clock.is_empty() {
        return events.iter().any(|ev| !ev.starts_with("inst_create|") && !ev.starts_with("net_create|"));
    }
    let index = g.index();
    let clock = |p: &str| index.get(p).is_some_and(|v| g.ideal_clock.contains(v));
    // A net's pins are looked at once: the pins on it at a later event are the ones listed then
    // or ones connected since, each looked at as its own event's pin (a pass per event was
    // O(fanout²) over a fanout repair).
    let mut nets_seen: std::collections::HashSet<&str> = std::collections::HashSet::new();
    events.iter().any(|ev| {
        let f: Vec<&str> = ev.split('|').collect();
        match f.as_slice() {
            ["inst_create", ..] | ["net_create", ..] => false,
            // a port's pin is named by the port, as an instance pin by inst/term
            ["iterm_connect" | "iterm_disconnect" | "bterm_connect" | "bterm_disconnect", pin, net, pins] => clock(pin) || ((net.is_empty() || nets_seen.insert(net)) && pins.split(',').any(clock)),
            // a swap changes the instance's own arcs only: the clock pins move only through one of
            // its pins that is a clock pin (a pin on a clock net is one itself), and not at all
            // between cells with the same arcs (`replaceEquivCell*` leaves the clock network
            // valid) — a register's resize walked the clock network again, per resize. Its
            // `swap_before` names both cells and decides for the pair.
            ["swap_before", inst, from, to, terms] => {
                let cell = |name: &str| g.libs.iter().find_map(|l| l.cells.get(name));
                let equiv = matches!((cell(from), cell(to)), (Some(a), Some(b)) if vyges_sta::incr::equiv_cells_arcs(a, b));
                !equiv
                    && terms.split(';').any(|t| {
                        let term = t.split('=').next().unwrap_or("");
                        clock(&format!("{inst}/{term}"))
                    })
            }
            ["swap_after", ..] => false,
            _ => true,
        }
    })
}

/// An edited graph against a fresh one with the same state imported: the structure modulo ids
/// ([`Graph::differs_from_build`]), and by name the clock pins, annotations, slews and the delays
/// the timer holds VALID. An edge at an invalid or queued vertex is left out: its delays are made
/// again before they are read, and the two sides hold different stale ones by design — the edited
/// graph the reference's (an equivalent swap keeps the edge and its delays, a new edge has 0), a
/// fresh build whatever the timer stored under the edge's name. `queued` is the first scene's queue,
/// which every scene's delays are made from.
pub(crate) fn edited_differs(g: &Graph<'_>, f: &Graph<'_>, inc: &IncTimer, queued: &vyges_sta::incr::LevelQueue) -> Option<String> {
    if let Some(why) = g.differs_from_build(f) {
        return Some(why);
    }
    let names = |gr: &Graph<'_>, s: &mut dyn Iterator<Item = usize>| -> BTreeSet<String> { s.map(|v| gr.vname(v)).collect() };
    if names(g, &mut g.ideal_clock.iter().copied()) != names(f, &mut f.ideal_clock.iter().copied()) {
        return Some("ideal clock pins".into());
    }
    let annot = |gr: &Graph<'_>| -> BTreeMap<String, [[Option<u32>; 2]; 2]> { gr.slew_annotated.iter().map(|(&v, l)| (gr.vname(v), l.map(|r| r.map(|x| x.map(f32::to_bits))))).collect() };
    if annot(g) != annot(f) {
        return Some("annotated slews".into());
    }
    let fix: HashMap<(String, bool), usize> = f.vertices.iter().enumerate().map(|(i, v)| ((f.vname(i), v.is_driver), i)).collect();
    // a deleted vertex's id has no name in a fresh build
    for (v, x) in g.vertices.iter().enumerate().filter(|&(v, _)| !g.is_free_vertex(v)) {
        let w = fix[&(g.vname(v), x.is_driver)];
        if g.slew[v] != f.slew[w] {
            return Some(format!("{}: slew {:?}, a fresh build {:?}", g.vname(v), g.slew[v], f.slew[w]));
        }
    }
    let pending = |name: &str| inc.invalid_delays.contains(name) || queued.contains(name);
    let delays = |gr: &Graph<'_>| -> BTreeMap<(String, String, String), Vec<[u32; 2]>> {
        (0..gr.vertices.len())
            .flat_map(|v| gr.out_edges[v].iter().copied())
            .filter(|&e| !pending(&gr.vname(gr.edges[e].from)) && !pending(&gr.vname(gr.edges[e].to)))
            .map(|e| {
                let ed = &gr.edges[e];
                ((gr.vname(ed.from), gr.vname(ed.to), format!("{:?}", ed.kind)), gr.delay[e].iter().map(|d| [d[0].to_bits(), d[1].to_bits()]).collect())
            })
            .collect()
    };
    let (dg, df) = (delays(g), delays(f));
    if dg != df {
        let k = dg.iter().find(|(k, d)| df.get(*k) != Some(d)).map(|(k, _)| k.clone());
        return Some(format!("edge delays differ first at {k:?}"));
    }
    None
}

/// Delay calculation in every scene, each on its own parasitics. A diagnostic: with
/// `VYGES_RSZ_DCALC=<file>`, scene 0's delay-calculation trace is appended to it, headed by the
/// driver it was made for.
fn find_all_delays(graphs: &mut [Graph<'_>], design: &dyn Design, label: &str) -> Result<(), Stop> {
    let dump = std::env::var("VYGES_RSZ_DCALC").ok();
    for (k, g) in graphs.iter_mut().enumerate() {
        let mut lines = Vec::new();
        let trace = (k == 0 && dump.is_some()).then_some(&mut lines);
        g.find_delays(design.parasitics(k), trace).map_err(|e| Stop::refused("RSZ-TIMER", e))?;
        if let (0, Some(path)) = (k, &dump) {
            use std::io::Write;
            if let Ok(mut f) = std::fs::OpenOptions::new().create(true).append(true).open(path) {
                let _ = writeln!(f, "find|{label}");
                for l in &lines {
                    let _ = writeln!(f, "{l}");
                }
            }
        }
    }
    Ok(())
}

/// `GraphDelayCalc::findDelays(drvr)` on a graph timed whole before: the driver's own vertex, then
/// each load its wires reach — as the whole pass would time them, since nothing upstream of the
/// driver has changed (see the held graphs in [`repair_design`]).
fn find_driver_delays(g: &mut Graph<'_>, drvr: usize, parasitics: &HashMap<String, vyges_sta::graph::NetParasitics>, index: &HashMap<String, usize>) -> Result<(), String> {
    g.find_vertex_delays(drvr, parasitics, index, None)?;
    let loads: Vec<usize> = g.out_edges[drvr].iter().map(|&e| g.edges[e].to).filter(|&l| !g.vertices[l].is_driver).collect();
    for l in loads {
        g.find_vertex_delays(l, parasitics, index, None)?;
    }
    Ok(())
}

/// `RepairDesign::repairDriver`: the driver's flat net, unless it is dont_touch, connected by
/// abutment, a clock pin or a constant (constants are refused upstream).
fn repair_driver<'g>(design: &mut dyn Design, drvr_name: &str, ctx: &mut NetCtx<'g, '_>, outcome: &mut Outcome, trace: &mut Trace, held: Option<HeldGraphs<'g>>) -> Result<Option<HeldGraphs<'g>>, Stop> {
    // The held graphs (timed whole after the last edit) are lent and handed back, else the
    // design's own, timed later.
    match held {
        Some((graphs, index)) => {
            // the index is lent by value: an in-place edit takes over the graph's own only when
            // nothing else holds it, so it comes back from the graphs (the same one unless edited)
            let graphs = repair_driver_net(design, drvr_name, ctx, outcome, trace, graphs, Some(index))?;
            let index = graphs[0].pin_index();
            Ok(Some((graphs, index)))
        }
        None => {
            let netlist = design.netlist_shared();
            let graphs = current_graphs(ctx.inputs, &netlist, ctx.annotated)?;
            repair_driver_net(design, drvr_name, ctx, outcome, trace, graphs, None)?;
            Ok(None)
        }
    }
}

/// The graphs over the edited design, holding the timer's state — nothing is re-timed between
/// drivers (the reference times only what each driver's repair asks for) — with their pin index;
/// the edit log and each timer's written names trimmed to where the graphs held now stand.
fn timer_held<'g>(inputs: &Inputs<'g>, design: &mut dyn Design, annotated: &[HashMap<String, f32>], ctx: &mut NetCtx<'g, '_>, old: Option<Vec<Graph<'g>>>) -> Result<HeldGraphs<'g>, Stop> {
    let g = timer_graphs(inputs, design, annotated, ctx.timer.as_mut().expect("held graphs run on the timer"), &mut ctx.edit_log, old)?;
    let index = g[0].pin_index();
    // every graph held stands at the log's end now: what came before is let go
    ctx.edit_log.trim(ctx.edit_log.end());
    // and each timer's written names, to the oldest place a graph that imports it (this set, or
    // the spare set) stands at
    if let Some(incs) = ctx.timer.as_mut() {
        for (k, inc) in incs.iter_mut().enumerate() {
            let spare = ctx.edit_log.spare.as_ref().and_then(|gs| gs.get(k)).map(|sg| inc.written_place(sg));
            let here = g.get(k).and_then(|hg| inc.written_place(hg));
            // a spare graph that never imported this state imports it whole: it holds no place
            let place = match (here, spare) {
                (Some(h), Some(Some(s))) => Some(h.min(s)),
                (Some(h), Some(None) | None) => Some(h),
                _ => None,
            };
            if let Some(p) = place {
                inc.trim_written(p);
            }
        }
    }
    Ok((g, index))
}

/// The held graphs' pin index, lent by value.
type LentIndex = std::sync::Arc<HashMap<String, usize>>;

/// [`repair_driver`] on the graphs it was given, which it hands back.
fn repair_driver_net<'g>(design: &mut dyn Design, drvr_name: &str, ctx: &mut NetCtx<'g, '_>, outcome: &mut Outcome, trace: &mut Trace, graphs: Vec<Graph<'g>>, held: Option<LentIndex>) -> Result<Vec<Graph<'g>>, Stop> {
    let g0 = &graphs[0];
    // the held index stands for these graphs while their vertex count is the build's
    let built = held.as_ref().filter(|ix| ix.len() == g0.vertices.len()).map(|ix| &**ix);
    // by the held index when every name is its vertex's alone (the first match, as the scan)
    let found = match built {
        Some(ix) => ix.get(drvr_name).copied().filter(|&v| g0.vertices[v].is_driver),
        _ => crate::timing::vertex_named(g0, drvr_name, true),
    };
    let Some(drvr) = found else {
        outcome.drivers_skipped += 1;
        return Ok(graphs);
    };
    // Special nets are not in the timer's netlist: a driver of one has no net here, and the
    // reference's repairNet passes it over.
    let Some(n) = g0.vertex_net[drvr] else {
        outcome.drivers_skipped += 1;
        return Ok(graphs);
    };
    let net = g0.netlist.nets[n].name.clone();
    // the graphs' kept clock pins (`isClock`); `VYGES_RSZ_CHECK_CLOCKS=1`: against a fresh walk,
    // every driver
    if std::env::var_os("VYGES_RSZ_CHECK_CLOCKS").is_some() {
        assert_eq!(g0.ideal_clock, timing::clock_pins(g0, ctx.inputs.clock_sources).into_iter().collect(), "held clock pins stale at {drvr_name}");
    }
    let info = design.net_info();
    // `!sta_->isConstant(drvr_pin)` — "Exclude tie hi/low cells and supply nets": a driver the
    // simulator holds constant (a tie cell's output) is passed over like a clock driver.
    let constant = ctx.inputs.sdc.constants.contains_key(drvr_name);
    // `resizer_->isPlacedNet(net_db)`: under the placer's predicate (the reweight) a net global
    // placement does not place (SCAN …) is passed over.
    let unplaced = !timing::is_placed_net(info, &net, ctx.args.resize_slack);
    if info.dont_touch.contains(&net) || info.abutment.contains(&net) || unplaced || g0.ideal_clock.contains(&drvr) || constant {
        outcome.drivers_skipped += 1;
        return Ok(graphs);
    }
    outcome.nets_checked += 1;
    let viol = ctx.drvr_with_load_slew_viol.get(drvr_name).copied();
    // On the timer `repairNet` never reads the held index, and the graphs are edited in place:
    // holding it across the repair would make every edit copy the graph's whole pin index.
    // ⛔ Dropped here: an `if` arm that leaves `held` alone keeps it to the end of the function.
    let held_index = if ctx.timer.is_some() {
        drop(held);
        None
    } else {
        held
    };
    repair_net(design, graphs, drvr, &net, true, viol, ctx, outcome, trace, held_index.as_deref())
}

/// `makeFanoutRepeater`'s `repairNet(out_net, repeater_out_pin, …)`: the new repeater's net, with
/// the fanout check off and no annotated violation — straight to `repairNet`, none of
/// `repairDriver`'s skips. Its violation and repaired-net counts are its own (discarded); its
/// buffers and resizes count.
///
/// `repairNet` times its driver with `GraphDelayCalc::findDelays(drvr)` — that ONE driver, from
/// the input slews the graph holds — and nothing has timed the new repeater's input pin yet: its
/// slew is the vertex's initial 0 (its driver is timed again only by the outer `repairNet`).
///
/// 🔑 On the timer it is repaired on the OUTER net's graphs (`graphs`), edited in place by the
/// repeater's edits and handed back as the inner repair left them. Reference rule (OpenROAD
/// 4155ac31 `RepairDesign::makeFanoutRepeater` → `repairNet(out_net, …)`): the nested repair
/// runs on the one `sta::Graph` and `GraphDelayCalc` the outer `repairNet` uses — the instrumented
/// trace (P3 notes, 2026-11-17 step 0) prints the same graph and delay calculator at both depths
/// — so there is no second graph. A spare set of graphs built for it held a design-size copy of
/// every scene graph (14 GB on a 1.6 M instance design) for no decision.
/// Pinned by `tests/fanout_repeater_graphs.rs`.
#[allow(clippy::too_many_arguments)]
fn repair_repeater_net<'g>(design: &mut dyn Design, in_pin: &str, out_pin: &str, out_net: &str, graphs: &mut Vec<Graph<'g>>, ctx: &mut NetCtx<'g, '_>, outcome: &mut Outcome, trace: &mut Trace) -> Result<(), Stop> {
    if let Some(incs) = ctx.timer.as_mut() {
        // On the timer the new input pin has no state: its slew reads 0 until a queue reaches it.
        debug_assert!(!graphs.is_empty(), "the outer net's graphs");
        let outer = std::mem::take(graphs);
        let edited = timer_graphs(ctx.inputs, design, ctx.annotated, incs, &mut ctx.edit_log, Some(outer))?;
        let drvr = crate::timing::vertex_named(&edited[0], out_pin, true).ok_or_else(|| Stop::error("RSZ-INSERT", format!("{out_pin}: not in the timing graph")))?;
        let mut own = Outcome::default();
        // no index held across the repair: `repairNet` on the timer never reads it, and the graphs
        // are edited in place (an edit takes over their index only when nothing else holds it)
        let r = repair_net(design, edited, drvr, out_net, false, None, ctx, &mut own, trace, None);
        outcome.inserted_buffers += own.inserted_buffers;
        outcome.resized += own.resized;
        *graphs = r?;
        return Ok(());
    }
    let mut graphs = current_graphs(ctx.inputs, &design.netlist_shared(), ctx.annotated)?;
    // Only the repeater's input is timed ahead of `repairNet`'s `findDelays(drvr)` — to its 0 —
    // so that call times the driver and its loads alone, as the held graphs' drivers are.
    let index = graphs[0].pin_index();
    for (k, g) in graphs.iter_mut().enumerate() {
        if let Some(v) = crate::timing::vertex_named(g, in_pin, false) {
            g.slew_annotated.insert(v, vyges_sta::graph::slew_annotation(&[RISE, FALL], &[MAX], 0.0));
            g.find_vertex_delays(v, design.parasitics(k), &index, None).map_err(|e| Stop::refused("RSZ-TIMER", e))?;
        }
    }
    let drvr = crate::timing::vertex_named(&graphs[0], out_pin, true).ok_or_else(|| Stop::error("RSZ-INSERT", format!("{out_pin}: not in the timing graph")))?;
    let mut own = Outcome::default();
    let r = repair_net(design, graphs, drvr, out_net, false, None, ctx, &mut own, trace, Some(&index));
    drop(index);
    let r = r.map(|g| recycle(Some(g)));
    // `inserted_buffer_count_` and `resize_count_` are members — they count across the nested
    // repair; its violation and repaired-net counts are its own locals.
    outcome.inserted_buffers += own.inserted_buffers;
    outcome.resized += own.resized;
    r
}

/// `RepairDesign::makeRegionRepeaters(region, max_fanout, level, drvr, …)`: a leaf region is left
/// for its parent; otherwise its sub-regions first (bottom up), then their pins and its own, each
/// taken from the BACK, into groups of `max_fanout` each buffered as it fills; a remainder of at
/// least `max_fanout / 2` (int) is buffered too, else it stays the region's pins; the repeaters'
/// inputs join them. `graphs` are the outer net's, lent to each repeater's net repair and handed
/// back edited ([`repair_repeater_net`]).
#[allow(clippy::too_many_arguments)]
fn make_region_repeaters<'g>(region: &mut fanout::LoadRegion, max_fanout: i32, drvr_pin: &str, graphs: &mut Vec<Graph<'g>>, design: &mut dyn Design, ctx: &mut NetCtx<'g, '_>, outcome: &mut Outcome, trace: &mut Trace) -> Result<(), Stop> {
    if region.regions.is_empty() {
        return Ok(());
    }
    for k in 0..region.regions.len() {
        make_region_repeaters(&mut region.regions[k], max_fanout, drvr_pin, graphs, design, ctx, outcome, trace)?;
    }
    let mut repeater_inputs: Vec<String> = Vec::new();
    let mut repeater_loads: Vec<String> = Vec::new();
    let full = |n: usize| n as i64 == i64::from(max_fanout);
    for k in 0..region.regions.len() {
        while let Some(p) = region.regions[k].pins.pop() {
            repeater_loads.push(p);
            if full(repeater_loads.len()) {
                make_fanout_repeater(&mut repeater_loads, &mut repeater_inputs, drvr_pin, graphs, design, ctx, outcome, trace)?;
            }
        }
    }
    while let Some(p) = region.pins.pop() {
        repeater_loads.push(p);
        if full(repeater_loads.len()) {
            make_fanout_repeater(&mut repeater_loads, &mut repeater_inputs, drvr_pin, graphs, design, ctx, outcome, trace)?;
        }
    }
    if !repeater_loads.is_empty() && repeater_loads.len() as i64 >= i64::from(max_fanout / 2) {
        make_fanout_repeater(&mut repeater_loads, &mut repeater_inputs, drvr_pin, graphs, design, ctx, outcome, trace)?;
    } else {
        region.pins = repeater_loads;
    }
    region.pins.extend(repeater_inputs);
    Ok(())
}

/// `RepairDesign::makeFanoutRepeater`: the lowest-drive buffer, NOT resized, at the load nearest
/// the driver (`findClosedPinLoc`), level 1, reason `fanout`; then its net repaired; its input
/// joins the repeater inputs.
#[allow(clippy::too_many_arguments)]
fn make_fanout_repeater<'g>(repeater_loads: &mut Vec<String>, repeater_inputs: &mut Vec<String>, drvr_pin: &str, graphs: &mut Vec<Graph<'g>>, design: &mut dyn Design, ctx: &mut NetCtx<'g, '_>, outcome: &mut Outcome, trace: &mut Trace) -> Result<(), Stop> {
    let inputs = ctx.inputs;
    let (x, y) = {
        let d: &dyn Design = &*design;
        fanout::find_closed_pin_loc(d.pin_location(drvr_pin), repeater_loads, &|p| d.pin_location(p))
    };
    // `corner_` is the command scene here (set just before makeRegionRepeaters). An unresized
    // repeater (`resize` false) reads nothing off the graph: the outer graphs stand in.
    let bctx = buffered_net::Ctx { graph: &graphs[0], libs: inputs.libs, sdc: &inputs.sdc, limits: &inputs.limits, dbu: inputs.dbu, rc: inputs.wire_rc[0], search: None, pin_clocks: ctx.pin_clocks.as_ref() };
    let walk = Walk {
        ctx: &bctx,
        sizing: ctx.sizing,
        drvr: 0,
        max_cap: timing::INF,
        max_length: ctx.max_length,
        slew_margin: ctx.args.slew_margin,
        slew_shape_factor: ctx.slew_shape_factor,
        r_strongest_buffer: ctx.r_strongest_buffer,
        buffer_lowest_drive: ctx.buffer_lowest_drive,
        buffer_cells: ctx.buffer_cells,
        sdc: &inputs.sdc,
        master_pins: &inputs.master_pins,
        corner: 0,
        // `makeFanoutRepeater` ignores the repeater's max slew (the member is the last net's)
        net_clk_slew_limit: timing::INF,
    };
    let mut loads = repeater_loads.clone();
    let mut st = State { design, pre: std::mem::take(&mut ctx.pre), inserted: 0, last: None };
    let made = walk.make_repeater("fanout", x, y, ctx.buffer_lowest_drive, false, 1, &mut loads, None, &mut st, trace);
    ctx.pre = st.pre;
    outcome.inserted_buffers += st.inserted;
    made?;
    let r = st.last.expect("a repeater was made");
    repair_repeater_net(design, &r.input, &r.output, &r.out_net, graphs, ctx, outcome, trace)?;
    repeater_inputs.push(r.input);
    repeater_loads.clear();
    Ok(())
}

/// `RepairDesign::repairNet(net, drvr_pin, …)`: check_slew, check_cap and resize_drvr from the
/// run (`ctx.checks`), check_fanout per call. `drvr` is scene 0's vertex. With every check off
/// (`repairClkNets`) it is: the wire parasitic, the driver's delays, the buffered net at the
/// command scene, and the length test.
#[allow(clippy::too_many_arguments)]
fn repair_net<'g>(design: &mut dyn Design, graphs: Vec<Graph<'g>>, drvr: usize, net: &str, check_fanout: bool, corner_w_load_slew_viol: Option<usize>, ctx: &mut NetCtx<'g, '_>, outcome: &mut Outcome, trace: &mut Trace, held_index: Option<&HashMap<String, usize>>) -> Result<Vec<Graph<'g>>, Stop> {
    let inputs = ctx.inputs;
    let name = graphs[0].vname(drvr);
    let checks = ctx.checks;
    crate::tpush!(trace, "net|{name}|{}|{}|{check_fanout}|{}|{}", checks.slew, checks.cap, ctx.max_length, checks.resize_drvr);
    trace.ran(&["net", "fo", "fanloads", "dslew", "lslew", "cap"]);
    // `corner`: the command scene, until a violation names one.
    let mut corner = 0usize;
    let mut repaired_net = false;
    // ⛔ No netlist is held across an edit here: a second holder makes the design copy its
    // netlist for every edit (O(design) per repeater). The clock pins are read off the graphs in
    // hand (`ideal_clock`, kept by every edit — `ClkNetwork::isClock`), never copied: a copy per
    // retiming was O(clock pins) per repeater.
    if std::env::var_os("VYGES_RSZ_CHECK_CLOCKS").is_some() {
        assert_eq!(graphs[0].ideal_clock, timing::clock_pins(&graphs[0], inputs.clock_sources).into_iter().collect(), "kept clock pins stale at {net}");
    }
    // The graphs it was given are handed back; after an edit it reads its own (`gs!`).
    let mut held_graphs = graphs;
    let mut own_graphs: Option<Vec<Graph<'_>>> = None;
    macro_rules! gs {
        () => {
            own_graphs.as_deref().unwrap_or(&held_graphs[..])
        };
    }
    // The graphs read now, taken to be edited in place: the own ones, else the held ones — which
    // leaves none held, and the own ones are handed back instead.
    macro_rules! take_current {
        () => {
            own_graphs.take().unwrap_or_else(|| std::mem::take(&mut held_graphs))
        };
    }
    // What is handed back: the held graphs, or the own ones they became.
    macro_rules! hand_back {
        () => {
            if held_graphs.is_empty() {
                own_graphs.take().expect("the held graphs, edited")
            } else {
                if let Some(own) = own_graphs.take() {
                    ctx.edit_log.keep(own);
                }
                held_graphs
            }
        };
    }
    let mut drvr = drvr;
    let mut net_name = net.to_string();
    // The fanout repair below (or a mid-update timing before the ensure) rebuilds the graphs from
    // the edited design: no longer the held ones.
    let mut fanout_edited = false;
    // After an edit to the driver's net (a resize, a reroute), its parasitic ensured: the graphs
    // again, then `GraphDelayCalc::findDelays(drvr)` — the driver alone (`findVertexDelay`) from
    // the slews the graphs hold, nothing levelized or drained. (Upstream fff622d066: before it,
    // `updateParasitics()` + `Sta::findDelays(drvr)`, the queue up to the driver's level, so a
    // resized driver read its inputs' slews re-timed for its new input caps; now they stay as
    // they were.)
    macro_rules! retime_driver {
        ($what:literal) => {
            own_graphs = Some(match ctx.timer.as_mut() {
                Some(incs) => timer_graphs(inputs, design, ctx.annotated, incs, &mut ctx.edit_log, Some(take_current!()))?,
                None => current_graphs(inputs, &design.netlist_shared(), ctx.annotated)?,
            });
            drvr = crate::timing::vertex_named(&gs!()[0], &name, true).expect($what);
            match ctx.timer.as_mut() {
                Some(incs) => {
                    let own = own_graphs.as_mut().expect("just built");
                    for (inc, g) in incs.iter_mut().zip(own.iter()) {
                        inc.relevelize(g).map_err(|e| Stop::refused("RSZ-TIMER", e))?;
                    }
                    let pars: Vec<&HashMap<String, vyges_sta::graph::NetParasitics>> = (0..incs.len()).map(|k| design.parasitics(k)).collect();
                    let _p = crate::prof::Span::new(3);
                    vyges_sta::incr::find_vertex_delay_scenes(incs, own, &pars, &name).map_err(|e| Stop::refused("RSZ-TIMER", e))?;
                }
                None => find_all_delays(own_graphs.as_mut().expect("just built"), &*design, &name)?,
            }
        };
    }
    // `ensureWireParasitic(drvr_pin, net)`: the driver's net alone (upstream fff622d066; was
    // `updateParasitics()`, every invalid net). A route update it makes under a resistance-aware
    // router reads the timer's net slacks first (`set_mid_update_slacks`).
    macro_rules! ensure_driver_net {
        () => {
            if design.ensure_routes(&net_name) && design.route_slacks_wanted() {
                set_mid_update_slacks(inputs, design, ctx)?;
            }
            design.ensure_wire_parasitic(&net_name).map_err(|e| Stop::error("RSZ-EST", e))?;
        };
    }
    // `rerouteEnabled() && tryRerouteNet(drvr_pin)` on the current graphs.
    macro_rules! try_reroute {
        () => {
            ctx.args.reroute
                && match own_graphs.as_mut() {
                    Some(own) => try_reroute_net(design, own, &name, ctx, trace)?,
                    None => try_reroute_net(design, &mut held_graphs, &name, ctx, trace)?,
                }
        };
    }

    // Fanout is addressed by creating region repeaters.
    if check_fanout {
        let (fanout, max_fanout, fanout_slack) = timing::check_fanout(&gs!()[0], design.net_info(), drvr, &inputs.limits, &gs!()[0].ideal_clock);
        crate::tpush!(trace, "fo|{}|{}|{}", g9(f64::from(fanout)), g9(f64::from(max_fanout)), g9(f64::from(fanout_slack)));
        if max_fanout > 0.0 && fanout_slack < 0.0 {
            outcome.fanout_violations += 1;
            repaired_net = true;
            // findLoadRegions(net, drvr_pin, max_fanout): the limit as an int.
            let max_fanout = max_fanout as i32;
            let loads: Vec<String> = design.visit_connected_pins(&name).into_iter().filter(|p| gs!()[0].index().get(p.as_str()).is_some_and(|&v| !gs!()[0].vertices[v].is_driver)).collect();
            crate::tpush!(trace, "fanloads|{name}|{max_fanout}|{}", loads.iter().map(|p| format!("{p},")).collect::<String>());
            let mut region = {
                let d: &dyn Design = &*design;
                fanout::find_load_regions(loads, max_fanout, inputs.dbu, &|p| d.pin_location(p))
            };
            // The graphs in hand (the held ones: nothing has taken them yet) are lent to the
            // region repeaters, whose nets are repaired on them, and come back edited.
            debug_assert!(own_graphs.is_none(), "the fanout repair is repairNet's first edit");
            let mut lent = take_current!();
            make_region_repeaters(&mut region, max_fanout, &name, &mut lent, design, ctx, outcome, trace)?;
            fanout_edited = true;
            // The design changed under the driver: its graphs again.
            own_graphs = Some(match ctx.timer.as_mut() {
                Some(incs) => timer_graphs(inputs, design, ctx.annotated, incs, &mut ctx.edit_log, Some(lent))?,
                None => {
                    // off the timer the repeaters' nets were repaired on graphs of their own
                    held_graphs = lent;
                    current_graphs(inputs, &design.netlist_shared(), ctx.annotated)?
                }
            });
            drvr = crate::timing::vertex_named(&gs!()[0], &name, true).expect("the driver");
            // The reference holds the net OBJECT: a repeater before a port load renames it, so
            // its name is read again from the driver.
            if let Some(n) = gs!()[0].vertex_net[drvr] {
                net_name = gs!()[0].netlist.nets[n].name.clone();
            }
        }
    }

    // ensureWireParasitic(drvr_pin, net), then findDelays(drvr). A route update it makes under a
    // resistance-aware router reads the timer's net slacks first, timing the whole design: the
    // graphs are made again from that state after.
    let mid_update = design.ensure_routes(&net_name) && design.route_slacks_wanted();
    if mid_update {
        set_mid_update_slacks(inputs, design, ctx)?;
    }
    design.ensure_wire_parasitic(&net_name).map_err(|e| Stop::error("RSZ-EST", e))?;
    if mid_update {
        own_graphs = Some(match ctx.timer.as_mut() {
            Some(incs) => timer_graphs(inputs, design, ctx.annotated, incs, &mut ctx.edit_log, Some(take_current!()))?,
            None => current_graphs(inputs, &design.netlist_shared(), ctx.annotated)?,
        });
        drvr = crate::timing::vertex_named(&gs!()[0], &name, true).expect("the driver");
        // As after the fanout repair: the held graphs are no longer the ones the timer is at.
        fanout_edited = true;
    }
    match (ctx.timer.as_mut(), held_index) {
        // On the timer: `findDelays(drvr)` — the driver alone (`findVertexDelay`), from the slews
        // the graphs hold; the loads whose slews it changed stay queued.
        (Some(incs), _) => {
            let pars: Vec<&HashMap<String, vyges_sta::graph::NetParasitics>> = (0..incs.len()).map(|k| design.parasitics(k)).collect();
            match own_graphs.as_mut() {
                Some(own) => {
                    let _p = crate::prof::Span::new(3);
                    vyges_sta::incr::find_vertex_delay_scenes(incs, own, &pars, &name)
                }
                None => {
                    let _p = crate::prof::Span::new(3);
                    vyges_sta::incr::find_vertex_delay_scenes(incs, &mut held_graphs, &pars, &name)
                }
            }
            .map_err(|e| Stop::refused("RSZ-TIMER", e))?;
        }
        // Graphs held since the last edit and nothing changed here since: `findDelays(drvr)` —
        // the driver, then its loads (an annotated load slew is applied at the load), from the
        // slews the graphs hold.
        (None, Some(index)) if !fanout_edited => {
            for (k, g) in held_graphs.iter_mut().enumerate() {
                find_driver_delays(g, drvr, design.parasitics(k), index).map_err(|e| Stop::refused("RSZ-TIMER", e))?;
            }
        }
        (None, _) => match own_graphs.as_mut() {
            Some(own) => find_all_delays(own, &*design, &name)?,
            None => find_all_delays(&mut held_graphs, &*design, &name)?,
        },
    }

    let mut max_cap = timing::INF;
    let mut repair_cap = false;
    let mut repair_load_slew = false;
    if checks.slew {
    // First the driver's slew: resize the driver, and if that does not fix it, derive the load
    // cap that would, which then caps the buffered net.
    let (mut slew1, mut max_slew1, mut slack1, mut corner1) = timing::repair_check_slew(&timing::Scenes::new(gs!()), drvr, &inputs.limits, &gs!()[0].ideal_clock, ctx.args.slew_margin, ctx.pin_clocks.as_ref());
    probe_pins(gs!(), Some(&name), "check");
    crate::tpush!(trace, "dslew|{}|{}|{}", g9(f64::from(slew1.unwrap_or(0.0))), g9(f64::from(max_slew1)), g9(f64::from(slack1)));
    trace.ran(&["rds", "rdsc", "rdsel", "dresize", "dslew2", "slewcap", "slc0", "slc"]);
    if ctx.args.reroute {
        trace.ran(&["rr", "rrs", "rrg", "rrr", "rrok", "dslewr"]);
    }
    let mut slew_violation = false;
    if slack1 < 0.0 {
        slew_violation = true;
        // First a reroute to a less resistive layer: it may fix the slew without a resize or a
        // buffer.
        if try_reroute!() {
            outcome.rerouted += 1;
            ensure_driver_net!();
            retime_driver!("the rerouted driver");
            (slew1, max_slew1, slack1, corner1) = timing::repair_check_slew(&timing::Scenes::new(gs!()), drvr, &inputs.limits, &gs!()[0].ideal_clock, ctx.args.slew_margin, ctx.pin_clocks.as_ref());
            crate::tpush!(trace, "dslewr|{}|{}|{}", g9(f64::from(slew1.unwrap_or(0.0))), g9(f64::from(max_slew1)), g9(f64::from(slack1)));
        }
        // Still violating: the driver resized, and if that does not fix it, the load cap that
        // would.
        if slack1 < 0.0 {
            let c1 = corner1.expect("a violation has a scene");
            if let Some(cell) = repair_driver_slew(&*design, gs!(), c1, drvr, ctx, trace)? {
                design.swap_master(&inst_of(&name), &cell).map_err(|e| Stop::error("RSZ-RESIZE", e))?;
                outcome.resized += 1;
                crate::tpush!(trace, "dresize|{cell}");
                ensure_driver_net!();
                retime_driver!("the resized driver");
                (slew1, max_slew1, slack1, corner1) = timing::repair_check_slew(&timing::Scenes::new(gs!()), drvr, &inputs.limits, &gs!()[0].ideal_clock, ctx.args.slew_margin, ctx.pin_clocks.as_ref());
                crate::tpush!(trace, "dslew2|{}|{}|{}", g9(f64::from(slew1.unwrap_or(0.0))), g9(f64::from(max_slew1)), g9(f64::from(slack1)));
            }
            // Still violating: the max cap that removes it, from the driver's (resized) LINK port, its
            // models at the violation's corner.
            if slack1 < 0.0 {
                let c1 = corner1.expect("a violation has a scene");
                if let (Some(cell), Some(port)) = (gs!()[0].vertices[drvr].cell.as_deref(), gs!()[0].vertices[drvr].port()) {
                    let link = inputs.libs.link_cell(cell).expect("a link cell");
                    let scene_cell = inputs.libs.scene_cell(c1, cell).expect("a scene cell");
                    max_cap = driver_slew::find_slew_load_cap(link, scene_cell, port, f64::from(max_slew1), ctx.sizing.tgt_slews, trace) as f32;
                    crate::tpush!(trace, "slewcap|{}|{}", g9(f64::from(max_cap)), g9(f64::from(max_slew1)));
                    corner = c1;
                    repair_cap = true;
                }
            }
        }
    }

    // Then the load slews (not a tristate driver: those are refused upstream). checkLoadSlews
    // writes the slew only when a load sets it; otherwise the driver check's stays.
    let sc = timing::Scenes::new(gs!());
    // `check_clks` (`haveClkSlewLimits`): each load's clock-scoped data-path limit too.
    let ls = {
        let clk_limit = ctx.pin_clocks.as_ref().map(|pc| pc.check_clks(&inputs.limits, &sc));
        timing::check_load_slews_with(&sc, design.net_info(), drvr, &inputs.limits, &gs!()[0].ideal_clock, ctx.args.slew_margin, clk_limit.as_deref())
    };
    let viol_scene = corner_w_load_slew_viol;
    let annotated = viol_scene.is_some();
    let shown_slew = ls.slew.or(slew1).unwrap_or(0.0);
    crate::tpush!(trace, "lslew|{}|{}|{}|annot={annotated}", g9(f64::from(shown_slew)), g9(f64::from(ls.limit)), g9(f64::from(ls.slack)));
    // A violation the annotation hides (the load slew clamped to its limit, slack 0): a reroute
    // before the buffering — unverifiable while the annotation stands, but a better parasitic
    // needs fewer buffers.
    // The reference's `else if`: not a violation (NaN included), and annotated.
    #[allow(clippy::neg_cmp_op_on_partial_ord)]
    let hidden = !(ls.slack < 0.0) && annotated;
    if hidden && try_reroute!() {
        outcome.rerouted += 1;
        ensure_driver_net!();
        retime_driver!("the rerouted driver");
    }
    repair_load_slew = ls.slack < 0.0 || annotated;
    if repair_load_slew {
        slew_violation = true;
    }
    if slew_violation {
        outcome.slew_violations += 1;
    }
    if !repair_cap {
        if ls.slack < 0.0 {
            corner = ls.scene.expect("a violation has a scene");
        } else if let Some(k) = viol_scene {
            corner = k;
        }
    }
    }

    // Then the capacitance: the pre-check first (an unreasonably small limit is an error).
    let sc = timing::Scenes::new(gs!());
    if checks.cap {
    let parasitics: Vec<&HashMap<String, vyges_sta::graph::NetParasitics>> = (0..gs!().len()).map(|k| design.parasitics(k)).collect();
    let (cap1, max_cap1, _cap_slack1, has_corner, cap_scene) = timing::check_capacitance(&sc, drvr, &parasitics, &gs!()[0].ideal_clock, &inputs.limits);
    if max_cap1 > 0.0 && max_cap1 < ctx.min_cap_load {
        return Err(Stop::error("RSZ-0169", format!("Max cap for driver {name} is unreasonably small {max_cap1:e}F. Min buffer or inverter input cap is {:e}F", ctx.min_cap_load)));
    }
    crate::tpush!(trace, "cap|{}|{}|{}|{has_corner}", g9(f64::from(cap1)), g9(f64::from(max_cap1)), g9(ctx.args.cap_margin));
    // needRepairCap: the limit margined; a violation sets max_cap and the corner to its.
    if max_cap1 > 0.0 && has_corner {
        let margined = (f64::from(max_cap1) * (1.0 - ctx.args.cap_margin / 100.0)) as f32;
        if cap1 > margined {
            max_cap = margined;
            corner = cap_scene.expect("a check has a scene");
            outcome.cap_violations += 1;
            repair_cap = true;
        }
    }
    }

    // makeBufferedNet(drvr_pin, corner) (the Steiner tree under placement parasitics, the route
    // under global-route ones); with none, makeBufferedNetSteiner. The rest runs at `corner`'s timer.
    trace.ran(&["stdrvr", "st", "flags", "bn"]);
    let g = &gs!()[corner];
    let dk = sc.at(corner, drvr);
    let bnet = match make_buffered_net(&*design, g, dk, &net_name, corner, ctx, trace).map_err(|e| Stop::error("RSZ-0074", e))? {
        Some(b) => Some(b),
        None => make_buffered_net_steiner(&*design, g, dk, &net_name, corner, ctx, trace),
    };
    let Some((mut bn, root)) = bnet else {
        if repaired_net {
            outcome.nets_repaired += 1;
        }
        return Ok(hand_back!());
    };
    let wire_length = bn.max_load_wire_length(root);
    let repair_wire = ctx.max_length > 0 && i64::from(wire_length) > ctx.max_length;
    if repair_wire {
        outcome.length_violations += 1;
    }
    crate::tpush!(trace, "flags|wl={wire_length}|max_length={}|repair_cap={repair_cap}|repair_load_slew={repair_load_slew}|repair_wire={repair_wire}|max_cap={}", ctx.max_length, g9(f64::from(max_cap)));
    if !trace.off {
    buffered_net::trace_tree(&bn, root, 0, g, &mut trace.lines);
    }
    if repair_cap || repair_load_slew || repair_wire {
        // RepairDesign::repairNet(bnet, drvr_pin, max_cap, max_length, corner).
        trace.ran(&["w", "wsplit", "wquad", "wbuf", "wexit", "j", "jexit", "l", "wpost", "rep", "rtsd", "rts", "repd"]);
        repaired_net = true;
        let bctx = buffered_net::Ctx { graph: g, libs: inputs.libs, sdc: &inputs.sdc, limits: &inputs.limits, dbu: inputs.dbu, rc: inputs.wire_rc[corner], search: None, pin_clocks: ctx.pin_clocks.as_ref() };
        let walk = Walk {
            ctx: &bctx,
            sizing: ctx.sizing,
            drvr: dk,
            max_cap,
            max_length: ctx.max_length,
            slew_margin: ctx.args.slew_margin,
            slew_shape_factor: ctx.slew_shape_factor,
            r_strongest_buffer: ctx.r_strongest_buffer,
            buffer_lowest_drive: ctx.buffer_lowest_drive,
            buffer_cells: ctx.buffer_cells,
            sdc: &inputs.sdc,
            master_pins: &inputs.master_pins,
            corner,
            net_clk_slew_limit: bctx.load_clock_slew_limit(dk),
        };
        let mut st = State { design, pre: std::mem::take(&mut ctx.pre), inserted: 0, last: None };
        let r = walk.repair_net(&mut bn, root, 0, &mut st, trace);
        ctx.pre = st.pre;
        outcome.inserted_buffers += st.inserted;
        r?;
    }
    if repaired_net {
        outcome.nets_repaired += 1;
    }
    Ok(hand_back!())
}

/// `kShortNetGCellThreshold`: a route at most this many gcells long is not rerouted.
const SHORT_NET_GCELLS: i32 = 3;
/// `kMinResistanceReduction`: the least fraction of its resistance a reroute must save.
const MIN_RESISTANCE_REDUCTION: f32 = 0.50;

/// `Resizer::tryRerouteNet(drvr_pin)`, in its order: global-route parasitics only; the driver's
/// net present, neither it nor the driver's instance dont_touch, the net not special and not
/// already resistance-aware; the driver constrained (max slack not INF); its route longer than
/// [`SHORT_NET_GCELLS`]; the least resistive layer saving at least [`MIN_RESISTANCE_REDUCTION`];
/// then the net marked to be routed again, resistance-aware, at the next `updateParasitics`.
/// `graphs` are the current ones.
fn try_reroute_net(design: &mut dyn Design, graphs: &mut [Graph<'_>], drvr_pin: &str, ctx: &mut NetCtx<'_, '_>, trace: &mut Trace) -> Result<bool, Stop> {
    crate::tpush!(trace, "rr|{drvr_pin}");
    if !design.global_routing_parasitics() {
        return Ok(false);
    }
    // `network_->net(drvr_pin)`: none for a top-level port (`dbNetwork::net` answers nothing for
    // a BTerm), so a port's net is never rerouted.
    if is_top_port(design.netlist(), drvr_pin) {
        return Ok(false);
    }
    let Some((net, special)) = design.pin_net(drvr_pin) else { return Ok(false) };
    // `dontTouch(pin)`: its instance (a port has none) or its net.
    let info = design.net_info();
    if drvr_pin.rsplit_once('/').is_some_and(|(inst, _)| info.dont_touch_insts.contains(inst)) || info.dont_touch.contains(&net) {
        return Ok(false);
    }
    if special || design.net_res_aware(&net) {
        return Ok(false);
    }
    let slack = driver_max_slack(design, graphs, drvr_pin, ctx)?;
    crate::tpush!(trace, "rrs|{}", if slack >= timing::INF { "inf" } else { "finite" });
    if slack >= timing::INF {
        return Ok(false);
    }
    if let Some((gcells, tile_size)) = design.net_route_gcells(&net) {
        crate::tpush!(trace, "rrg|{gcells}|{tile_size}");
        if short_route(gcells) {
            return Ok(false);
        }
    }
    let (resistance, estimated) = design.net_resistances(&net);
    let ratio = resistance_reduction(resistance, estimated);
    crate::tpush!(trace, "rrr|{}|{}|{}", g9(f64::from(resistance)), g9(f64::from(estimated)), g9(f64::from(ratio)));
    if !saves_enough(ratio) {
        return Ok(false);
    }
    design.reroute_net(&net).map_err(|e| Stop::refused("RSZ-GR", e))?;
    crate::tpush!(trace, "rrok|{net}");
    Ok(true)
}

/// `gcell_length <= kShortNetGCellThreshold`: too short for its resistance to matter.
fn short_route(gcells: i32) -> bool {
    gcells <= SHORT_NET_GCELLS
}

/// `!(reduction_ratio < kMinResistanceReduction)`: exactly half is enough.
#[allow(clippy::neg_cmp_op_on_partial_ord)]
fn saves_enough(ratio: f32) -> bool {
    !(ratio < MIN_RESISTANCE_REDUCTION)
}

/// A top-level port of the netlist (not an instance pin).
fn is_top_port(netlist: &vyges_sta::netlist::Netlist, pin: &str) -> bool {
    netlist.ports.iter().any(|p| p.0 == pin)
}

/// `tryRerouteNet`'s reduction ratio: `(R − R_min_layer) / R`, 0 for a net with no resistance.
fn resistance_reduction(resistance: f32, estimated: f32) -> f32 {
    if resistance > 0.0 {
        (resistance - estimated) / resistance
    } else {
        0.0
    }
}

/// The global route's length in gcells, as `tryRerouteNet` sums it: each segment that is not a
/// via (same start and end point) contributes `length / tile_size` — an int division EACH, so
/// two 1.5-gcell segments are 2, not 3. Segments are `(init_x, init_y, final_x, final_y)`.
pub fn route_gcell_length(segments: &[(i32, i32, i32, i32)], tile_size: i32) -> i32 {
    segments.iter().filter(|&&(x0, y0, x1, y1)| !(x0 == x1 && y0 == y1)).map(|&(x0, y0, x1, y1)| ((x0 - x1).abs() + (y0 - y1).abs()) / tile_size).sum()
}

/// `sta_->slack(graph_->pinDrvrVertex(drvr_pin), max_)`, over every scene.
///
/// 🔑 **The call times the whole design first**: `Sta::slack` → `findRequired` →
/// `searchPreamble` → `findDelays()`, to the last level. So every pending delay is computed here
/// (the incremental queue emptied), and what the repair reads after this — reroute or not — is
/// fully timed. Only that side effect and whether the slack is INF are used.
///
/// Whether a driver's max slack is INF depends on the constraint topology alone (a path from a
/// constrained start to a constrained end through it), which buffering and resizing keep. So the
/// answer for every driver is taken from ONE full search and cached; a pin the cache has not seen
/// (a repeater made since) runs the search again on the current graphs.
fn driver_max_slack(design: &dyn Design, graphs: &mut [Graph<'_>], drvr_pin: &str, ctx: &mut NetCtx<'_, '_>) -> Result<f32, Stop> {
    if let Some(incs) = ctx.timer.as_mut() {
        let pars: Vec<&HashMap<String, vyges_sta::graph::NetParasitics>> = (0..incs.len()).map(|k| design.parasitics(k)).collect();
        vyges_sta::incr::find_delays_scenes(incs, graphs, &pars, None).map_err(|e| Stop::refused("RSZ-TIMER", e))?;
    }
    if let Some(&s) = ctx.max_slacks.get(drvr_pin) {
        return Ok(s);
    }
    let sdc = ctx.args.search_sdc.as_ref().ok_or_else(|| Stop::error("RSZ-REROUTE", "repair_design -reroute: no search constraints".to_string()))?;
    let mut slacks: HashMap<String, f32> = HashMap::new();
    for g in graphs.iter() {
        let mut search = vyges_sta::search::Search::in_graph_order(g, sdc);
        search.find_arrivals().map_err(|e| Stop::refused("RSZ-TIMER", e))?;
        search.find_requireds().map_err(|e| Stop::refused("RSZ-TIMER", e))?;
        for (v, _) in g.vertices.iter().enumerate().filter(|(_, vx)| vx.is_driver) {
            let s = search.slack_of(v, vyges_sta::liberty::MAX, None);
            slacks.entry(g.vname(v)).and_modify(|m| *m = m.min(s)).or_insert(s);
        }
    }
    ctx.max_slacks = slacks;
    Ok(ctx.max_slacks.get(drvr_pin).copied().unwrap_or(timing::INF))
}

/// What a resistance-aware router's `updateSlacks` reads when the next route update runs:
/// `sta_->slack(net, max)` of each net, which times the design first (`searchPreamble` →
/// `findDelays()`) on the edits so far and the parasitics as they stand — the invalid nets marked,
/// none estimated yet. Per net the fuzzily least max slack over its loads, the least over the
/// scenes; INF unconstrained. Handed to the router for that update only. The timer keeps the
/// full update: graphs built after this read it.
fn set_mid_update_slacks<'n>(inputs: &Inputs<'n>, design: &mut dyn Design, ctx: &mut NetCtx<'n, '_>) -> Result<(), Stop> {
    let gs = match ctx.timer.as_mut() {
        Some(incs) => {
            let mut gs = timer_graphs(inputs, design, ctx.annotated, incs, &mut ctx.edit_log, None)?;
            let pars: Vec<&HashMap<String, vyges_sta::graph::NetParasitics>> = (0..incs.len()).map(|k| design.parasitics(k)).collect();
            vyges_sta::incr::find_delays_scenes(incs, &mut gs, &pars, None).map_err(|e| Stop::refused("RSZ-TIMER", e))?;
            gs
        }
        None => {
            let mut gs = current_graphs(inputs, &design.netlist_shared(), ctx.annotated)?;
            find_all_delays(&mut gs, &*design, "mid-update")?;
            gs
        }
    };
    let sdc = ctx.args.search_sdc.as_ref().ok_or_else(|| Stop::error("RSZ-REROUTE", "a resistance-aware route update: no search constraints".to_string()))?;
    let mut slacks: HashMap<String, f32> = HashMap::new();
    for g in &gs {
        let mut search = vyges_sta::search::Search::in_graph_order(g, sdc);
        search.find_arrivals().map_err(|e| Stop::refused("RSZ-TIMER", e))?;
        search.find_requireds().map_err(|e| Stop::refused("RSZ-TIMER", e))?;
        let names: Vec<String> = (0..g.vertices.len()).map(|v| g.vname(v)).collect();
        let index: HashMap<&str, usize> = names.iter().enumerate().map(|(i, n)| (n.as_str(), i)).collect();
        for n in &g.netlist.nets {
            let loads: Vec<usize> = n.pins.iter().filter_map(|c| index.get(g.netlist.pin_name(c).as_str()).copied()).filter(|&v| !g.vertices[v].is_driver).collect();
            let s = search.net_slack(&loads);
            slacks.entry(n.name.clone()).and_modify(|x| if vyges_sta::fuzzy::less(s, *x) { *x = s }).or_insert(s);
        }
        mid_update_pins_dump(g, &search);
    }
    if ctx.timer.is_some() {
        ctx.edit_log.keep(gs);
    }
    design.set_route_slacks(slacks);
    Ok(())
}

/// A diagnostic: with `VYGES_RSZ_RRT_PINS=<net>` and `VYGES_RSZ_RRT_TRACE=<file>`, that net's pins
/// and its driver instance's, as a mid-update search has them (arrival, slew, required, slack:
/// the worst over rise/fall at max), in the shape of the reference's instrumented `VYGP` lines.
fn mid_update_pins_dump(g: &Graph<'_>, search: &vyges_sta::search::Search<'_, '_>) {
    let (Ok(want), Ok(path)) = (std::env::var("VYGES_RSZ_RRT_PINS"), std::env::var("VYGES_RSZ_RRT_TRACE")) else { return };
    let Some(n) = g.netlist.nets.iter().find(|n| n.name == want) else { return };
    let mut pins: Vec<String> = n.pins.iter().map(|c| g.netlist.pin_name(c)).collect();
    if let Some(d) = pins.iter().find(|p| (0..g.vertices.len()).any(|v| g.vertices[v].is_driver && g.vname(v) == **p)).cloned() {
        if let Some((inst, _)) = d.rsplit_once('/') {
            let prefix = format!("{inst}/");
            for (vi, v) in g.vertices.iter().enumerate().filter(|(vi, _)| { let n = g.vname(*vi); n.starts_with(&prefix) && n != d }) {
                pins.push(g.vname(vi));
                // ...and the driver of that input's net, one level upstream.
                if !v.is_driver {
                    if let Some(up) = g.netlist.nets.iter().find(|m| m.pins.iter().any(|c| g.netlist.pin_name(c) == g.vname(vi))) {
                        pins.extend(up.pins.iter().map(|c| g.netlist.pin_name(c)).filter(|p| (0..g.vertices.len()).any(|x| g.vertices[x].is_driver && g.vname(x) == *p)));
                    }
                }
            }
        }
    }
    let mut out = String::new();
    for p in pins {
        let Some(v) = (0..g.vertices.len()).position(|x| g.vname(x) == p) else { continue };
        let (mut arr, mut req) = (-timing::INF, timing::INF);
        for path in search.paths[v].iter().filter(|x| x.tag.mm == vyges_sta::liberty::MAX) {
            arr = arr.max(path.arrival);
            req = req.min(path.required);
        }
        let slew = g.slew[v].iter().map(|s| s[vyges_sta::liberty::MAX]).fold(f32::MIN, f32::max);
        out.push_str(&format!("VYGP|{p}|arr={}|slew={}|req={}|slack={}\n", crate::trace::c_hex(f64::from(arr)), crate::trace::c_hex(f64::from(slew)), crate::trace::c_hex(f64::from(req)), crate::trace::c_hex(f64::from(search.vertex_slack(v)))));
    }
    if let Ok(mut f) = std::fs::OpenOptions::new().create(true).append(true).open(path) {
        let _ = std::io::Write::write_all(&mut f, out.as_bytes());
    }
}

/// The instance of an instance pin (`inst/port`).
fn inst_of(pin: &str) -> String {
    pin.rsplit_once('/').map_or(pin, |(i, _)| i).to_string()
}

/// `RepairDesign::repairDriverSlew(corner, drvr_pin)`: `ensureWireParasitic` (the driver's net is
/// ensured already) and `loadCap` at the corner, then — for an instance pin — the size to swap to.
fn repair_driver_slew(design: &dyn Design, graphs: &[Graph<'_>], corner: usize, drvr: usize, ctx: &NetCtx<'_, '_>, trace: &mut Trace) -> Result<Option<String>, Stop> {
    let sc = timing::Scenes::new(graphs);
    let g = &graphs[corner];
    let dk = sc.at(corner, drvr);
    let load_cap = g.load_cap(dk, design.parasitics(corner));
    let vx = &g.vertices[dk];
    crate::tpush!(trace, "rds|{}|{}|{}", g.vname(dk), vx.cell.as_deref().unwrap_or("-"), g9(f64::from(load_cap)));
    let (Some(cell), Some(port), true) = (vx.cell.as_deref(), vx.port(), g.vname(dk).contains('/')) else { return Ok(None) };
    let inst = inst_of(&g.vname(dk));
    let d = driver_slew::Driver {
        inst: &inst,
        cell,
        port,
        dont_touch: design.net_info().dont_touch_insts.contains(&inst),
        fixed: design.net_info().fixed_insts.contains(&inst),
        logic_std_cell: ctx.inputs.masters.get(cell).is_some_and(|m| m.logic_std),
        clk_limit: ctx.pin_clocks.as_ref().map_or(timing::INF, |pc| pc.clock_slew_limit_both(&ctx.inputs.limits, &g.vname(dk), g.ideal_clock.contains(&dk))),
    };
    // the graph's clock pins, kept by every edit (`edit_graphs`), not walked again: a walk per
    // call was O(design) (`findClkPins`' set is likewise kept by the reference's clock network)
    if std::env::var_os("VYGES_RSZ_CHECK_CLOCKS").is_some() {
        assert_eq!(g.ideal_clock, timing::clock_pins(g, ctx.inputs.clock_sources).into_iter().collect(), "kept clock pins stale at {}", g.vname(dk));
    }
    driver_slew::repair_driver_slew(g, corner, &d, load_cap, ctx.sizing, ctx.vt_category_count, &ctx.inputs.limits, ctx.args.slew_margin, &g.ideal_clock, trace)
}

/// `Resizer::makeBufferedNet(drvr_pin, corner)`: by the parasitics source — the Steiner tree
/// (`makeBufferedNetSteiner`, printed) or the global route (`makeBufferedNetGroute`; none for a
/// one-terminal net, an error for a route that misses a load).
fn make_buffered_net(design: &dyn Design, g: &Graph<'_>, drvr: usize, net: &str, corner: usize, ctx: &NetCtx<'_, '_>, trace: &mut Trace) -> Result<Option<(buffered_net::BufferedNet, usize)>, String> {
    let shape = design.net_shape(net, &g.vname(drvr));
    match (builder_of(shape.as_ref()), shape) {
        (Builder::Groute, Some(buffered_net::NetShape::Groute(route))) => {
            let bctx = buffered_net::Ctx { graph: g, libs: ctx.inputs.libs, sdc: &ctx.inputs.sdc, limits: &ctx.inputs.limits, dbu: ctx.inputs.dbu, rc: ctx.inputs.wire_rc[corner], search: None, pin_clocks: ctx.pin_clocks.as_ref() };
            buffered_net::make_buffered_net_groute(&bctx, &route)
        }
        (Builder::Steiner, Some(buffered_net::NetShape::Steiner(tree))) => Ok(steiner_buffered_net(&tree, g, drvr, corner, ctx, trace)),
        _ => Ok(None),
    }
}

/// Which builder `Resizer::makeBufferedNet` takes for a net's shape.
#[derive(Debug, PartialEq, Eq)]
enum Builder {
    /// `makeBufferedNetSteiner` (placement parasitics).
    Steiner,
    /// `makeBufferedNetGroute` (global-route parasitics) — never the Steiner tree.
    Groute,
    /// Nothing to build from.
    None,
}

fn builder_of(shape: Option<&buffered_net::NetShape>) -> Builder {
    match shape {
        Some(buffered_net::NetShape::Steiner(_)) => Builder::Steiner,
        Some(buffered_net::NetShape::Groute(_)) => Builder::Groute,
        None => Builder::None,
    }
}

/// `Resizer::makeBufferedNetSteiner(drvr_pin, corner)`: the driver net's Steiner tree, printed,
/// then the buffered net built from it at the corner (`g` is its timer).
fn make_buffered_net_steiner(design: &dyn Design, g: &Graph<'_>, drvr: usize, net: &str, corner: usize, ctx: &NetCtx<'_, '_>, trace: &mut Trace) -> Option<(buffered_net::BufferedNet, usize)> {
    let tree = design.steiner(net, &g.vname(drvr))?;
    steiner_buffered_net(&tree, g, drvr, corner, ctx, trace)
}

/// A Steiner tree, printed, as a buffered net at the corner (`g` is its timer).
fn steiner_buffered_net(tree: &buffered_net::Tree, g: &Graph<'_>, drvr: usize, corner: usize, ctx: &NetCtx<'_, '_>, trace: &mut Trace) -> Option<(buffered_net::BufferedNet, usize)> {
    if !trace.off {
    buffered_net::trace_steiner(tree, &g.vname(drvr), &mut trace.lines);
    }
    let bctx = buffered_net::Ctx { graph: g, libs: ctx.inputs.libs, sdc: &ctx.inputs.sdc, limits: &ctx.inputs.limits, dbu: ctx.inputs.dbu, rc: ctx.inputs.wire_rc[corner], search: None, pin_clocks: ctx.pin_clocks.as_ref() };
    buffered_net::make_buffered_net_steiner(&bctx, tree)
}

/// `Levelize::ensureLevelized` at the repair's preamble: a session levelized before (`levelized_`)
/// keeps its levels — `relevelize` only raises what the queued edits reach (levels never fall), so
/// they are not a fresh `findLevels` of the netlist as it stands — and only the first timing
/// levelizes afresh. Each vertex by name; a vertex the session never levelized reads 0
/// (`makeVertex`). OpenSTA cc9027d6; e67ee8b3c (#554, after the pin) adds an arrival
/// invalidation when a loop cut moves, not a level rule.
fn session_levels<'v>(names: impl Iterator<Item = &'v str>, fresh: Vec<i32>, carried: Option<&BTreeMap<String, i32>>) -> Vec<i32> {
    match carried {
        None => fresh,
        Some(l) => names.map(|n| l.get(n).copied().unwrap_or(0)).collect(),
    }
}

/// The scenes' incremental timers over `graphs`, timed whole and holding the values: the first
/// scene's keeps the levels, cells and net drivers and takes each edit (the reference has ONE
/// graph); the others follow it, with one set of names.
fn session_timers(graphs: &mut [Graph<'_>], netlist: &Netlist, parasitics: &[&HashMap<String, vyges_sta::graph::NetParasitics>], carried: Option<&BTreeMap<String, i32>>) -> Result<Vec<IncTimer>, String> {
    let mut incs: Vec<IncTimer> = Vec::with_capacity(graphs.len());
    for (g, par) in graphs.iter_mut().zip(parasitics) {
        let mut t = IncTimer::default();
        if let Some(first) = incs.first() {
            t.follow(first);
        }
        // scene 0's timer prints the graph-edit trace (`VYGES_STA_GRAPH_TRACE`)
        t.trace_edits = incs.is_empty();
        t.track_netlist(netlist);
        // a carried session: its levels stand until an edit relevelizes them
        if let (Some(l), true) = (carried, incs.is_empty()) {
            t.levels = l.iter().map(|(k, v)| (t.intern(k), *v)).collect();
        }
        t.relevelize(g)?;
        g.find_delays(par, None)?;
        t.hold_timed(g)?;
        t.delays_exist = true;
        incs.push(t);
    }
    Ok(incs)
}

/// The timer's preambles: the graph over the netlist, its levels (`ensureLevelized`), refused
/// where this timer would level it differently from the reference.
fn timer_preambles<'n>(inputs: &'n Inputs<'_>, netlist: &'n vyges_sta::netlist::Netlist) -> Result<(Vec<Graph<'n>>, Vec<i32>), Stop> {
    if let Some(why) = timing::unlevelable(&inputs.libs.libs, netlist) {
        return Err(Stop::refused("RSZ-LEVELS", why));
    }
    let graphs = scene_graphs(inputs, NetlistRef::Borrowed(netlist))?;
    let level = graphs[0].levels().map_err(|e| Stop::refused("RSZ-TIMER", e))?;
    Ok((graphs, level))
}

#[cfg(test)]
mod edit_log_tests {
    use super::*;
    use vyges_sta::graph::SlotDelta;

    /// The log trimmed to the place every held graph stands at (and no further than a lagging
    /// spare's) answers every place at or past the trim as the whole log did; a place before it
    /// has no events left, so its graph is built again rather than edited from part of the log.
    #[test]
    fn a_trimmed_log_answers_every_place_past_the_trim_as_the_whole_log() {
        let d = |n: usize| Some(SlotDelta { insts: vec![], nets: vec![n] });
        let mut log = EditLog { events: (0..5).map(|k| format!("e{k}")).collect(), slots: vec![(2, d(1)), (3, d(2)), (5, d(3))], ..Default::default() };
        let whole: Vec<_> = (0..=5).map(|s| (log.since(s).map(<[String]>::to_vec), log.slots_since(s))).collect();
        let empty = vyges_sta::netlist::Netlist::default();
        let mut spare = Graph::build(&[], &empty).unwrap();
        spare.edit_seq = Some(3);
        log.spare = Some(vec![spare]);
        log.trim(4);
        assert_eq!((log.base, log.end()), (3, 5), "not past the spare's place");
        log.spare = None;
        log.trim(4);
        assert_eq!((log.base, log.end()), (4, 5));
        for (s, was) in whole.iter().enumerate() {
            let now = (log.since(s).map(<[String]>::to_vec), log.slots_since(s));
            if s < 4 {
                assert_eq!(now.0, None, "place {s} is behind the trim");
            } else {
                assert_eq!(&now, was, "place {s}");
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Upstream rule (OpenSTA cc9027d6 `Levelize::ensureLevelized`): once a session is levelized,
    /// a later timing only `relevelize`s from the vertices its edits queued, raising and never
    /// lowering, so repair_design in global placement's later reweights orders its drivers and
    /// loads on the session's levels, not a fresh `findLevels`; a vertex the session never
    /// levelized reads 0. The first timing of a session levelizes afresh.
    #[test]
    fn a_carried_session_keeps_its_levels() {
        let names = ["a/Z", "b/Z", "new/Z"];
        let fresh = vec![1, 2, 3];
        assert_eq!(session_levels(names.iter().copied(), fresh.clone(), None), fresh, "the first timing: fresh levels");
        let carried: BTreeMap<String, i32> = [("a/Z".to_string(), 50), ("b/Z".to_string(), 20)].into_iter().collect();
        assert_eq!(session_levels(names.iter().copied(), fresh, Some(&carried)), [50, 20, 0], "carried, raised levels kept; unseen 0");
    }

    // Rule (Resizer::makeBufferedNet): the buffered net is built from the parasitics' own source
    // — a Steiner tree under placement, the global route under global-route parasitics (no
    // Steiner tree is made or printed then).
    #[test]
    fn the_buffered_net_is_built_from_the_parasitics_source() {
        let route = buffered_net::GrouteNet { pins: Vec::new(), drvr: "u/Z".into(), segments: Vec::new(), term_count: 2, layers: Default::default() };
        assert_eq!(builder_of(Some(&buffered_net::NetShape::Groute(route))), Builder::Groute);
        let tree = buffered_net::Tree { deg: 0, branch: Vec::new(), pinlocs: Vec::new(), drvr_pt: None };
        assert_eq!(builder_of(Some(&buffered_net::NetShape::Steiner(tree))), Builder::Steiner);
        assert_eq!(builder_of(None), Builder::None);
    }

    // Rule (ClkNetwork::isIdealClock, GraphDelayCalc): repair_design's clocks are ideal (it refuses
    // a propagated one), so every graph it times holds the clock network's pins as ideal — the
    // register then reads the clock's slew, 0, not its CK pin's wire slew (non-zero once the clock
    // net has global-route parasitics).
    #[test]
    fn every_repair_design_graph_holds_its_clock_pins_ideal() {
        const LIB: &str = r#"library (t) { time_unit : "1ns"; capacitive_load_unit (1, pf);
          cell (dff) { ff (IQ, IQN) { clocked_on : "CK"; next_state : "D"; }
            pin (D) { direction : input; capacitance : 0.001; }
            pin (CK) { direction : input; clock : true; capacitance : 0.001; }
            pin (Q) { direction : output; function : "IQ"; } } }"#;
        use vyges_sta::netlist::{Conn, Net, Netlist, PortDir};
        let libs = Libs { libs: vec![vyges_sta::liberty::Library::read(&vyges_sta::liberty_parse::parse(LIB).unwrap()).unwrap()], ..Default::default() };
        let netlist = Netlist {
            insts: vec![vyges_sta::netlist::inst("r", "dff")],
            ports: vec![("clk".into(), PortDir::Input), ("d".into(), PortDir::Input), ("q".into(), PortDir::Output)],
            nets: vec![
                Net { name: "clk".into(), pins: vec![Conn::Port(0), Conn::Inst(0, "CK".into())] }.into(),
                Net { name: "d".into(), pins: vec![Conn::Port(1), Conn::Inst(0, "D".into())] }.into(),
                Net { name: "q".into(), pins: vec![Conn::Inst(0, "Q".into()), Conn::Port(2)] }.into(),
            ],
        };
        let (masters, dont_use) = (BTreeMap::new(), BTreeSet::new());
        let sources = ["clk".to_string()];
        let master_pins: HashMap<String, Vec<String>> = [("dff".to_string(), vec!["D".into(), "CK".into(), "Q".into()])].into();
        let inputs = Inputs { libs: &libs, masters: &masters, dont_use: &dont_use, limits: Limits::default(), clock_sources: &sources, dbu: 1000, wire_rc: vec![WireRc::default()], sdc: SdcEnv::default(), sizing_limits: Default::default(), master_pins, clock_pattern: Default::default() };
        let (graphs, _) = timer_preambles(&inputs, &netlist).unwrap();
        let ck = (0..graphs[0].vertices.len()).position(|v| graphs[0].vname(v) == "r/CK").unwrap();
        let d = (0..graphs[0].vertices.len()).position(|v| graphs[0].vname(v) == "r/D").unwrap();
        assert!(graphs[0].ideal_clock.contains(&ck), "the register's clock pin is ideal");
        assert!(!graphs[0].ideal_clock.contains(&d), "a data pin is not");
        let again = current_graphs(&inputs, &Arc::new(netlist.clone()), &[HashMap::new()]).unwrap();
        assert!(again[0].ideal_clock.contains(&ck), "and in every graph rebuilt during the repair");
    }

    // The clock pins are walked again only after an edit that can change them: one naming a clock
    // pin — itself, on its net, or of a swapped instance; an edit on data nets alone leaves them.
    #[test]
    fn the_clock_pins_are_walked_again_only_after_a_clock_edit() {
        const LIB: &str = r#"library (t) { time_unit : "1ns"; capacitive_load_unit (1, pf);
          cell (dff) { ff (IQ, IQN) { clocked_on : "CK"; next_state : "D"; }
            pin (D) { direction : input; capacitance : 0.001; }
            pin (CK) { direction : input; clock : true; capacitance : 0.001; }
            pin (Q) { direction : output; function : "IQ"; } } }"#;
        use vyges_sta::netlist::{Conn, Net, Netlist, PortDir};
        let libs = vec![vyges_sta::liberty::Library::read(&vyges_sta::liberty_parse::parse(LIB).unwrap()).unwrap()];
        let netlist = Netlist {
            insts: vec![vyges_sta::netlist::inst("r", "dff")],
            ports: vec![("clk".into(), PortDir::Input), ("d".into(), PortDir::Input), ("q".into(), PortDir::Output)],
            nets: vec![
                Net { name: "clk".into(), pins: vec![Conn::Port(0), Conn::Inst(0, "CK".into())] }.into(),
                Net { name: "d".into(), pins: vec![Conn::Port(1), Conn::Inst(0, "D".into())] }.into(),
                Net { name: "q".into(), pins: vec![Conn::Inst(0, "Q".into()), Conn::Port(2)] }.into(),
            ],
        };
        let mut g = Graph::build(&libs, &netlist).unwrap();
        g.ideal_clock = timing::clock_pins(&g, &["clk".to_string()]).into_iter().collect();
        let ev = |s: &[&str]| s.iter().map(|e| e.to_string()).collect::<Vec<_>>();
        assert!(!clock_touched(&g, &ev(&["inst_create|b|buf", "net_create|n1", "iterm_connect|b/A|d|d,r/D,b/A"])), "a data net");
        assert!(clock_touched(&g, &ev(&["iterm_connect|b/A|clk|clk,r/CK,b/A"])), "a pin onto the clock net");
        assert!(clock_touched(&g, &ev(&["iterm_disconnect|r/CK|clk|clk,r/CK"])), "a clock pin off its net");
        assert!(clock_touched(&g, &ev(&["swap_before|r|dff|dffq|D=d=d;CK=clk=clk;Q=q=r/Q"])), "a register swapped to other arcs");
        assert!(!clock_touched(&g, &ev(&["swap_before|r|dff|dff|D=d=d;CK=clk=clk;Q=q=r/Q", "swap_after|r|D=d=d;CK=clk=clk;Q=q=r/Q"])), "an equivalent swap of a register");
        assert!(!clock_touched(&g, &ev(&["swap_before|u|dff|dffq|A=d=d;Y=y=u/Y"])), "a swap on data nets only");
        // its own pins decide: a pin listed on its net is never read (u/A is no clock pin here)
        assert!(!clock_touched(&g, &ev(&["swap_before|u|dff|dffq|A=clk=clk,r/CK"])), "a swap names its own pins only");
        assert!(!clock_touched(&g, &ev(&["bterm_disconnect|q|q|r/Q,q"])), "a port off a data net");
        assert!(clock_touched(&g, &ev(&["bterm_disconnect|clk|clk|clk,r/CK"])), "the clock port off its net");
        assert!(clock_touched(&g, &ev(&["bterm_connect|d|clk|clk,r/CK,d"])), "a port onto the clock net");
        assert!(clock_touched(&g, &ev(&["net_merge|a|b"])), "an edit not known");
    }

    // Rules (the status word): a changed design is `repaired`; checked drivers with nothing to
    // change are `up_to_date`; nothing checked is `vacuous` — never a pass word.
    #[test]
    fn the_status_word_is_settled_in_one_place() {
        let o = |checked, inserted, resized| Outcome { nets_checked: checked, inserted_buffers: inserted, resized, ..Default::default() };
        assert_eq!(o(0, 0, 0).settle(), "vacuous");
        assert_eq!(o(3, 0, 0).settle(), "up_to_date");
        assert_eq!(o(3, 2, 0).settle(), "repaired");
        assert_eq!(o(3, 0, 1).settle(), "repaired");
    }

    // Rule (reportViolationCounters): only non-zero counts, in the order slew, fanout, cap, long
    // wires, resized, inserted — the last naming the repaired-net count.
    #[test]
    fn the_summary_reports_non_zero_counts_in_order() {
        let o = Outcome { nets_repaired: 1, inserted_buffers: 3, slew_violations: 1, length_violations: 1, ..Default::default() };
        let codes: Vec<&str> = o.summary().iter().map(|(c, _)| *c).collect();
        assert_eq!(codes, ["RSZ-0034", "RSZ-0037", "RSZ-0038"]);
        assert_eq!(o.summary()[2].1, "Inserted 3 buffers in 1 nets.");
    }

    // Rule (Resizer::metersToDbu): meters × dbu × 1e6, ROUNDED (lround — RepairDesign's own
    // metersToDbu truncates instead), masked to a non-negative int.
    #[test]
    fn meters_to_dbu_rounds() {
        let m = 600.0 * f64::from(1e-6f32);
        assert_eq!(meters_to_dbu(m, 2000), 1_200_000);
        assert_eq!(meters_to_dbu(0.0, 2000), 0);
        assert_eq!(meters_to_dbu(2.5e-10, 2000), 1, "0.5 dbu rounds up");
    }

    // Rule (`tryRerouteNet`): the route's gcell length sums `seg.length() / tile_size` over its
    // non-via segments, an int division per segment; a via (same start and end) adds nothing.
    #[test]
    fn a_route_is_measured_in_whole_gcells_per_segment() {
        let segs = [(0, 0, 15, 0), (15, 0, 15, 15), (15, 15, 15, 15), (15, 15, 55, 15)];
        assert_eq!(route_gcell_length(&segs, 10), 1 + 1 + 4, "not 70 / 10 = 7");
        assert_eq!(route_gcell_length(&[(30, 0, 0, 0)], 10), 3, "a segment drawn backwards");
    }

    // Rule (`tryRerouteNet` → `network_->net(drvr_pin)`): `dbNetwork::net` gives no net for a
    // top-level port, so an input port driving a long net is never rerouted; an instance pin is.
    #[test]
    fn a_port_driver_has_no_net_to_reroute() {
        use vyges_sta::netlist::{Conn, Net, Netlist, PortDir};
        let netlist = Netlist {
            insts: vec![vyges_sta::netlist::inst("u", "buf")],
            ports: vec![("in".into(), PortDir::Input)],
            nets: vec![Net { name: "in".into(), pins: vec![Conn::Port(0), Conn::Inst(0, "A".into())] }.into()],
        };
        assert!(is_top_port(&netlist, "in"));
        assert!(!is_top_port(&netlist, "u/Y"));
    }

    // Rule (`tryRerouteNet`): a route of at most `kShortNetGCellThreshold` = 3 gcells is too
    // short to reroute; one of 4 is not.
    #[test]
    fn a_route_of_three_gcells_is_short() {
        assert!(short_route(3));
        assert!(!short_route(4));
    }

    // Rule (`tryRerouteNet`): `(R − R_min) / R`, 0 when R is 0, must not be below
    // `kMinResistanceReduction` = 0.50f — exactly half is enough.
    #[test]
    fn a_reroute_must_save_half_the_resistance() {
        assert_eq!(resistance_reduction(10.0, 4.0), 0.6);
        assert_eq!(resistance_reduction(0.0, 4.0), 0.0);
        assert!(saves_enough(resistance_reduction(10.0, 5.0)));
        assert!(!saves_enough(resistance_reduction(10.0, 5.001)));
        assert!(!saves_enough(resistance_reduction(0.0, 0.0)));
    }
}
