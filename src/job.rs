// SPDX-License-Identifier: Apache-2.0
//! The resizer's job runner: the steps of a session (libraries, the design, constraints, RC,
//! estimates) and its commands (`repair_design`, `buffer_ports`, `repair_timing`,
//! `fully_rebuffer`, …) run in order over a database, the JSON report built from them. The
//! `vyges-rsz` command reads a job file and calls [`run`]; an engine that repairs its own design
//! mid-command calls [`run_owned`] (or [`run_levels`], which keeps the timer's levels out of JSON).
#![allow(clippy::too_many_lines)]

use std::collections::{BTreeMap, BTreeSet, HashMap};

use serde_json::{json, Value};
use vyges_opendb::Db;
use crate::buffer_ports;
use crate::preamble::Libs;
use crate::repair_design::{self, Args, Inputs};
use crate::trace::Trace;
use crate::env::{master_pins, masters, no_signal_cap, port_caps_at, sdc_env, search_sdc_on};
use crate::Stop;
use crate::odb_design::{clamp_loc_to_core, gr_layer_rc, grt_flutes, grt_stt, net_info, sdc_cap_pins, sdc_port_cap_limits, sizing_limits, CliDesign, GrLive};
use crate::timing::{user_time_to_sta, Limits};
use vyges_sta::graph::NetParasitics;
use vyges_sta::liberty::Library;



/// The estimator's `set_layer_rc` table as the global router's parasitics read it: per routing
/// level (ohm/m, F/m), and per cut layer name its resistance — only the entries the table has.
pub fn grt_layer_rc(db: &Db, rc: &vyges_est::rc::Rc) -> (BTreeMap<i32, (f64, f64)>, BTreeMap<String, f64>) {
    let (mut layers, mut vias) = (BTreeMap::new(), BTreeMap::new());
    for name in db.tech_get_layers() {
        let number = db.layer_get_number(&name);
        if !rc.layer_res.contains_key(&number) && !rc.layer_cap.contains_key(&number) {
            continue;
        }
        let (res, cap) = rc.layer_rc(number, 0);
        let level = db.layer_get_routing_level(&name);
        if level > 0 {
            layers.insert(level, (res, cap));
        } else {
            vias.insert(name, res);
        }
    }
    (layers, vias)
}







/// `dbPlacementStatus::isPlaced`.
pub fn is_placed(status: &str) -> bool {
    matches!(status, "PLACED" | "LOCKED" | "FIRM" | "COVER" | "FIXED")
}

/// `Resizer::metersToDbu(separation)` as `repairTieFanout` calls it: `-separation` is microns
/// (`distance_ui_sta` makes meters), then `lround(m · dbu_ · 1e6)` masked to a non-negative int.
///
/// ⛔ The call comes BEFORE `initDesignArea()`, and `dbu_` is 0 until some resizer command has run
/// `initBlock` — so as the session's first resizer command the separation is 0 and ties land on
/// their loads' pins (upstream's repair_tie2 golden shows exactly that). After `repair_design`, as
/// LibreLane runs it, the database's units apply.
pub fn separation_dbu(separation_um: f64, dbu: f64) -> i32 {
    ((separation_um * 1e-6 * dbu * 1e6).round() as i64 & i64::from(i32::MAX)) as i32
}

/// `Resizer::tieLocation` for an instance pin at `(x, y)` on an instance with bounding box `b`
/// (`[x_min, y_min, x_max, y_max]`): moved `separation` out through the side STRICTLY nearest the
/// pin; a pin equally near two sides is not moved. A port's location is used as is.
pub fn tie_location((x, y): (i32, i32), b: [i32; 4], separation: i32) -> (i32, i32) {
    let (l, r, bo, t) = ((x - b[0]).abs(), (x - b[2]).abs(), (y - b[1]).abs(), (y - b[3]).abs());
    let (mut tx, mut ty) = (x, y);
    if l < r && l < bo && l < t {
        tx -= separation;
    }
    if r < l && r < bo && r < t {
        tx += separation;
    }
    if bo < l && bo < r && bo < t {
        ty -= separation;
    }
    if t < l && t < r && t < bo {
        ty += separation;
    }
    (tx, ty)
}

/// `repair_tie_fanout lib_port [-separation dist] [-max_fanout n] [-verbose]` —
/// `Resizer::repairTieFanout`: every load of a tie cell's output gets a tie cell of its own.
///
/// The call sequence, as the reference makes it:
///  1. the tie instances (`findCellInstances`): every instance of the port's cell, sorted by name;
///  2. per tie, skipped when it is dont_touch, its pin has no net, or the net is dont_touch;
///  3. its loads: every other pin on the net, sorted by path name — a dont_touch load stays on the
///     original tie (`keep_tie`) and is not given one;
///  4. per load (`createNewTieCellForLoadPin`): a tie named after the load's instance (the block's
///     name for a port), uniquified `IF_NEEDED_WITH_UNDERSCORE`, source TIMING, placed at
///     `tieLocation` clamped to the core, UNPLACED when the load is not placed; an instance pin is
///     disconnected and hierarchically connected (connection "net"), a port is moved onto a new net
///     "net" (uniquified `IF_NEEDED`) with the tie's output;
///  5. unless kept (`deleteTieCellAndNet`): the original net destroyed, then the tie instance too
///     when none of its other pins is on a signal net (a cell with both HI and LO keeps the other);
///  6. `RSZ-0042` when any tie was inserted.
///
/// `-max_fanout` and `-verbose` are parsed and unused, as upstream's are. `block_inited`: whether an
/// earlier resizer command in the session ran `initBlock` (see [`separation_dbu`]).
pub fn repair_tie_fanout(db: &mut Db, libs: &Libs, args: &[String], block_inited: bool) -> Result<Value, String> {
    let e = |x: vyges_opendb::Error| x.to_string();
    let mut separation = 0.0f64;
    let mut positional = Vec::new();
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "-separation" | "-max_fanout" => {
                let v = args.get(i + 1).ok_or_else(|| format!("repair_tie_fanout {} needs a value", args[i]))?;
                if args[i] == "-separation" {
                    // `check_positive_float`: a double, and >= 0 (STA-0572 otherwise).
                    separation = v.parse::<f64>().ok().filter(|x| *x >= 0.0).ok_or_else(|| format!("STA-0572: -separation '{v}' is not a positive float."))?;
                }
                i += 2;
            }
            "-verbose" => i += 1,
            f if f.starts_with('-') => return Err(format!("repair_tie_fanout {f}: not modelled")),
            _ => {
                positional.push(args[i].clone());
                i += 1;
            }
        }
    }
    let [lib_port] = positional.as_slice() else { return Err("repair_tie_fanout takes one lib_port".into()) };
    let (cell, port) = lib_port.rsplit_once('/').ok_or_else(|| format!("repair_tie_fanout {lib_port}: not a cell/port (not modelled)"))?;
    if [cell, port].iter().any(|x| x.contains(['*', '?'])) {
        return Err(format!("repair_tie_fanout {lib_port}: a pattern (not modelled)"));
    }
    if !libs.link_cell(cell).is_some_and(|c| c.port(port).is_some()) {
        return Err(format!("repair_tie_fanout {lib_port}: no such liberty pin (not modelled)"));
    }
    if !db.block_get_mod_insts().is_empty() {
        return Err("repair_tie_fanout on a hierarchical design: not modelled".into());
    }
    let separation_dbu = separation_dbu(separation, if block_inited { f64::from(db.tech_get_db_units_per_micron()) } else { 0.0 });
    let core = (db.block_get_core_area_x_min(), db.block_get_core_area_y_min(), db.block_get_core_area_x_max(), db.block_get_core_area_y_max());
    let core = (core != (0, 0, 0, 0)).then_some(core);
    let core_rects = crate::odb_design::core_rects(db);
    let size = (db.master_get_width(cell) as i32, db.master_get_height(cell) as i32);
    let block = db.block_name();

    let mut insts: Vec<String> = db.block_get_insts().into_iter().filter(|i| db.inst_master(i) == cell).collect();
    insts.sort();
    let (mut tie_count, mut ties_checked) = (0usize, 0usize);
    for tie in &insts {
        if db.inst_is_do_not_touch(tie) {
            continue;
        }
        let net = db.net_of(tie, port);
        if net.is_empty() || db.net_is_do_not_touch(&net) {
            continue;
        }
        ties_checked += 1;
        let mut keep_tie = false;
        let mut loads: Vec<(String, Option<(String, String)>)> = Vec::new();
        for it in db.net_iterms(&net) {
            let (inst, pin) = it.rsplit_once('/').ok_or("an instance pin")?;
            if db.inst_is_do_not_touch(inst) {
                keep_tie = true;
                continue;
            }
            if inst == tie && pin == port {
                continue;
            }
            loads.push((it.clone(), Some((inst.to_string(), pin.to_string()))));
        }
        for bt in db.net_bterms(&net) {
            loads.push((bt, None));
        }
        loads.sort_by(|a, b| a.0.cmp(&b.0));
        for (path, iterm) in &loads {
            // `tieLocation`: the load pin's location, moved `separation` out of the nearest side
            // of its instance (strictly nearest: a tie between two sides is not moved).
            let (base, (lx, ly), placed) = match iterm {
                Some((inst, pin)) => {
                    let loc = db.iterm_avg_xy(inst, pin).unwrap_or((db.inst_get_origin_x(inst), db.inst_get_origin_y(inst)));
                    (inst.clone(), loc, is_placed(&db.inst_get_placement_status(inst)))
                }
                None => (block.clone(), db.bterm_first_pin_location(path).unwrap_or((0, 0)), is_placed(&db.bterm_get_first_pin_placement_status(path))),
            };
            let (tx, ty) = match iterm {
                Some((inst, _)) => {
                    let b = db.inst_bbox(inst).map_err(e)?;
                    tie_location((lx, ly), [b[0], b[1], b[2], b[3]], separation_dbu)
                }
                None => (lx, ly),
            };
            // `makeInstance`: named, TIMING, `setLocation` (clamped to the core, PLACED).
            let name = db.make_new_inst_name(&base, "IF_NEEDED_WITH_UNDERSCORE").map_err(e)?;
            db.create_inst(cell, &name).map_err(e)?;
            db.inst_set_source_type(&name, "TIMING").map_err(e)?;
            let at = clamp_loc_to_core(core, &core_rects, size, (tx, ty));
            db.set_inst_location(&name, at.0, at.1).map_err(e)?;
            if !placed {
                db.inst_set_placement_status(&name, "UNPLACED").map_err(e)?;
            }
            match iterm {
                Some((inst, pin)) => {
                    db.disconnect(inst, pin).map_err(e)?;
                    db.hierarchical_connect(&name, port, inst, pin, "net").map_err(e)?;
                }
                None => {
                    let n = db.make_new_net_name("net", "IF_NEEDED").map_err(e)?;
                    db.create_net(&n).map_err(e)?;
                    db.connect(&name, port, &n).map_err(e)?;
                    db.bterm_connect(path, &n).map_err(e)?;
                }
            }
            tie_count += 1;
        }
        if !keep_tie {
            db.destroy_net(&net).map_err(e)?;
            let other = db.master_mterms(cell).map_err(e)?.into_iter().any(|(t, _)| {
                let n = db.net_of(tie, &t);
                t != port && !n.is_empty() && !matches!(db.net_get_sig_type(&n).as_str(), "POWER" | "GROUND")
            });
            if !other {
                db.destroy_inst(tie).map_err(e)?;
            }
        }
    }
    let lines: Vec<Value> = if tie_count > 0 { vec![json!({ "code": "RSZ-0042", "message": format!("Inserted {tie_count} tie {cell} instances.") })] } else { Vec::new() };
    Ok(json!({ "lib_port": lib_port, "tie_instances": insts.len(), "ties_checked": ties_checked, "inserted": tie_count, "lines": lines }))
}

/// `PatternMatch` without regexp: `*` matches any run of characters, `?` any one; the rest exactly.
/// `get_lib_cells1` over every library (`find_liberty_cells_matching`), a pattern without a
/// library part: each library's cells the pattern matches, libraries in read order. A
/// library-qualified pattern (`lib/cell`) matches nothing here.
pub fn lib_cells_matching(libs: &[vyges_sta::liberty::Library], pattern: &str) -> Vec<String> {
    if pattern.contains('/') {
        return Vec::new();
    }
    let mut out = Vec::new();
    for l in libs {
        out.extend(l.cells.keys().filter(|c| glob_match(pattern, c)).cloned());
    }
    out
}

pub fn glob_match(pat: &str, s: &str) -> bool {
    let (p, t): (Vec<char>, Vec<char>) = (pat.chars().collect(), s.chars().collect());
    let (mut pi, mut ti, mut star, mut mark) = (0usize, 0usize, None::<usize>, 0usize);
    while ti < t.len() {
        if pi < p.len() && (p[pi] == '?' || p[pi] == t[ti]) {
            pi += 1;
            ti += 1;
        } else if pi < p.len() && p[pi] == '*' {
            star = Some(pi);
            mark = ti;
            pi += 1;
        } else if let Some(sp) = star {
            pi = sp + 1;
            mark += 1;
            ti = mark;
        } else {
            return false;
        }
    }
    while pi < p.len() && p[pi] == '*' {
        pi += 1;
    }
    pi == p.len()
}






/// `Resizer::initBlock`'s sizing restrictions from the block's properties (`set_opt_config`
/// writes them before the repair): a limit absent is the default; `keep_sizing_site` absent is
/// off, as is `keep_sizing_vt`.
/// `Resizer::initBlock`'s global sizing knobs: the block's `gs_*` properties (written by
/// `set_global_sizing_config`, so a captured database carries them) over the defaults.
pub fn global_sizing_config(db: &Db) -> Result<crate::repair_setup::GlobalSizingConfig, String> {
    let mut c = crate::repair_setup::GlobalSizingConfig::default();
    if let Some(v) = db.block_string_property("gs_presize_mode").map_err(|e| e.to_string())? {
        c.presize_mode = match v.as_str() {
            "disabled" => 0,
            "min_size_max_vt" => 1,
            "max_size_min_vt" => 2,
            other => return Err(format!("gs_presize_mode '{other}' (an invalid value, which the reference warns about and ignores): not modelled")),
        };
    }
    if let Some(v) = db.block_bool_property("gs_include_clock_network").map_err(|e| e.to_string())? {
        c.include_clock_network = v;
    }
    let f = |name: &str| -> Result<Option<f32>, String> { Ok(db.block_double_property(name).map_err(|x| x.to_string())?.map(|v| v as f32)) };
    if let Some(v) = f("gs_setup_slack_margin")? {
        c.setup_slack_margin = v;
    }
    if let Some(v) = db.block_int_property("gs_max_iterations").map_err(|e| e.to_string())? {
        c.max_iterations = v;
    }
    if let Some(v) = f("gs_beta")? {
        c.beta = v;
    }
    if let Some(v) = f("gs_mu_exponent")? {
        c.mu_exponent = v;
    }
    if let Some(v) = f("gs_lambda_floor")? {
        c.lambda_floor = v;
    }
    if let Some(v) = f("gs_timing_bias")? {
        c.timing_bias = v;
    }
    if let Some(v) = f("gs_budget_safety_factor")? {
        c.budget_safety_factor = v;
    }
    Ok(c)
}

/// `global_route` (no options) after its congestion loop: overflow left is the reference's own
/// error — GRT-0116 unless `-allow_congestion` (refused here as an option), so the run stops.
pub fn global_route_verdict(total_overflow: i32) -> Result<(), String> {
    let mut log = Vec::new();
    if vyges_grt::congestion_verdict(total_overflow > 0, false, false, &mut log) {
        return Ok(());
    }
    Err("GRT-0116: Global routing finished with congestion. Check the congestion regions in the DRC Viewer.".into())
}

/// The checks of repair_design / buffer_ports read the LINK library through scene 0: a first
/// library read for another corner is refused there.
pub fn link_corner_is_first(libs: &Libs) -> Result<(), String> {
    if libs.link_scene.is_some_and(|k| k != 0) {
        return Err("the first liberty library read is not for the first corner: the link library's corner is not modelled".into());
    }
    Ok(())
}


pub fn read_text(path: &str) -> Result<String, String> {
    if path.ends_with(".gz") {
        use std::io::Read;
        let mut s = String::new();
        flate2::read::MultiGzDecoder::new(std::fs::File::open(path).map_err(|e| format!("{path}: {e}"))?)
            .read_to_string(&mut s)
            .map_err(|e| format!("{path}: {e}"))?;
        Ok(s)
    } else {
        std::fs::read_to_string(path).map_err(|e| format!("{path}: {e}"))
    }
}



/// `set_max_capacitance V <objects>` beyond the design: on ports (`set_port_capacitance_limit`) and
/// on instance pins (`set_pin_capacitance_limit`), the two forms `write_sdc` writes besides the
/// design's. A cell — named bare, `find_cells_matching` — or any other form is refused, as is a
/// value that is not a number.
/// The SDC commands the job reads beyond its first (`read_sdc`'s refusal list): the logic
/// simulation's constraint values and the clock transitions. Each timing command applies them as
/// the reference does (the simulation's constants, the ideal clocks' slews); a command that does
/// not model them refuses where it runs.
pub const SIM_AND_CLOCK_SLEW: [&str; 5] = ["set_case_analysis", "set_logic_zero", "set_logic_one", "set_logic_dc", "set_clock_transition"];

/// Whether the constraints carry what [`SIM_AND_CLOCK_SLEW`] names: a command whose timer does not
/// apply them refuses on this.
pub fn sdc_has_sim_or_clock_slew(s: &vyges_loom::sdc::Sdc) -> bool {
    !s.case_values.is_empty() || !s.logic_values.is_empty() || !s.clock_transitions.is_empty()
}

/// SDC commands the timer reads that cannot move any value a repair reads, in the form given
/// (upstream rules at 4155ac3, read in Sdc.tcl, Sdc.cc, Sta.cc and every consumer):
/// - `set_wire_load_mode`: `Sdc::wireload_mode_` is read by `WriteSdc` alone (no delay
///   calculator, wire-load selection or search reads it); `Sta::setWireloadMode` only
///   invalidates delays.
/// - `set_clock_gating_check` at design level (no objects, hence no -high/-low: error 398) with
///   every margin 0: `Sdc::clk_gating_check_` is read only by `VisitPathEnds::clockGatingMargin`,
///   as its last fallback, which returns 0.0 when no margin exists: the same value.
///   `Sta::setClockGatingCheck` only invalidates arrivals. Any other form (a margin, objects,
///   -high/-low) changes gated-clock check slacks and stays refused.
/// - `set_drive 0` with no `set_input_transition` and no `set_driving_cell`:
///   `GraphDelayCalc::seedNoDrvrCellSlew` seeds the port at `load × 0` (no delay, a zero slew) and
///   `Resizer::driveResistance` reads 0 — an undriven port's values. A drive resistance replaces
///   an input transition's slew, so beside one, or with any other value, it stays refused.
fn sdc_inert_for_repair(s: &vyges_loom::sdc::Sdc, cmd: &str) -> bool {
    match cmd {
        "set_wire_load_mode" => true,
        "set_drive" => s.driving_cells.is_empty() && !s.env.iter().any(|e| e.cmd == "set_input_transition") && s.kept.iter().filter(|k| k.cmd == cmd).all(|k| k.number(0) == Some(0.0)),
        "set_clock_gating_check" => {
            let uses: Vec<_> = s.kept.iter().filter(|k| k.cmd == cmd).collect();
            !uses.is_empty()
                && uses.iter().all(|k| {
                    k.args.is_empty()
                        && !k.has("-high")
                        && !k.has("-low")
                        && k.keys.iter().all(|(n, v)| matches!(n.as_str(), "-setup" | "-hold") && v.word().and_then(|w| w.parse::<f64>().ok()) == Some(0.0))
                })
        }
        _ => false,
    }
}

/// `set_max_transition` on clocks, as `Sdc.tcl` applies it: neither `-clock_path` nor
/// `-data_path` sets both path kinds; `-rise` / `-fall` one edge, neither both; every clock named
/// takes the value for those kinds and edges (`Clock::setSlewLimit`, a `RiseFallMinMax`), so a
/// later command replaces an earlier one only where they overlap. Times in the first library's
/// unit, as the design's limit. Ports and cells (the per-object limits) are refused.
pub fn sdc_clock_slew_limits(s: &vyges_loom::sdc::Sdc, time_scale: f32) -> Result<crate::timing::ClockSlewLimits, String> {
    use crate::timing::{CLK_PATH, DATA_PATH};
    let mut out = crate::timing::ClockSlewLimits::new();
    for d in &s.max_transition_objects {
        if d.value.is_nan() || d.objects.accessor != "get_clocks" || !d.objects.flags.is_empty() {
            return Err(format!("set_max_transition {} on [{} {}]: not modelled (the design and clocks are)", d.value, d.objects.accessor, d.objects.names.join(" ")));
        }
        let has = |f: &str| d.flags.iter().any(|x| x == f);
        let kinds: Vec<usize> = match (has("-clock_path"), has("-data_path")) {
            (false, false) | (true, true) => vec![CLK_PATH, DATA_PATH],
            (true, false) => vec![CLK_PATH],
            (false, true) => vec![DATA_PATH],
        };
        let edges: Vec<usize> = match (has("-rise"), has("-fall")) {
            (true, false) => vec![vyges_sta::liberty::RISE],
            (false, true) => vec![vyges_sta::liberty::FALL],
            _ => vec![vyges_sta::liberty::RISE, vyges_sta::liberty::FALL],
        };
        let value = user_time_to_sta(d.value, time_scale);
        for clk in &d.objects.names {
            let l = out.entry(clk.clone()).or_default();
            for &k in &kinds {
                for &rf in &edges {
                    l[k][rf] = Some(value);
                }
            }
        }
    }
    Ok(out)
}

/// Whether every `set_max_transition` on objects names clocks (see [`sdc_clock_slew_limits`]).
fn sdc_max_transition_on_clocks_only(s: &vyges_loom::sdc::Sdc) -> bool {
    !s.max_transition_objects.is_empty() && s.max_transition_objects.iter().all(|d| d.objects.accessor == "get_clocks")
}

pub fn sdc_cap_objects_modelled(s: &vyges_loom::sdc::Sdc) -> Result<(), String> {
    for (v, o) in &s.max_capacitance_objects {
        if v.is_nan() || !matches!(o.accessor.as_str(), "get_ports" | "get_pins") {
            return Err(format!("set_max_capacitance {v} on [{} {}]: not modelled (the design, ports and pins are)", o.accessor, o.names.join(" ")));
        }
    }
    Ok(())
}

/// `repair_design`'s Tcl arguments. `-max_wire_length` is in microns (the default distance
/// unit) and reaches the repair in meters.
pub fn parse_args(args: &[String]) -> Result<Args, String> {
    let mut a = Args::default();
    let mut i = 0;
    let num = |v: Option<&String>, flag: &str| -> Result<f64, String> {
        v.ok_or(format!("{flag} needs a value"))?.parse::<f64>().map_err(|_| format!("{flag}: not a number"))
    };
    while i < args.len() {
        match args[i].as_str() {
            // `sta::distance_ui_sta`: microns times the distance unit's FLOAT scale, in double.
            // `parse_max_wire_length`: `sta::check_positive_float` first, a double >= 0 else STA-0572.
            "-max_wire_length" => {
                let v = num(args.get(i + 1), "-max_wire_length")?;
                if v.is_nan() || v < 0.0 {
                    return Err(format!("STA-0572: -max_wire_length '{}' is not a positive float.", args[i + 1]));
                }
                a.max_wire_length = v * f64::from(1e-6f32);
                i += 1;
            }
            "-slew_margin" => {
                a.slew_margin = num(args.get(i + 1), "-slew_margin")?;
                i += 1;
            }
            "-cap_margin" => {
                a.cap_margin = num(args.get(i + 1), "-cap_margin")?;
                i += 1;
            }
            // Deprecated: it only turns the early sizing round on.
            "-buffer_gain" => {
                // `parse_key_args`: a key that is the last word is STA-0560.
                if i + 1 >= args.len() {
                    return Err("STA-0560: repair_design -buffer_gain missing value.".into());
                }
                a.pre_placement = true;
                i += 1;
            }
            "-pre_placement" => a.pre_placement = true,
            // internal: `findResizeSlacks`' repair (global placement's timing-driven mode)
            "-vyges_resize_slack" => a.resize_slack = true,
            "-verbose" => {}
            "-reroute" => a.reroute = true,
            f @ ("-match_cell_footprint" | "-max_utilization") => return Err(format!("repair_design {f}: not modelled")),
            other => return Err(format!("repair_design argument {other}: not modelled")),
        }
        i += 1;
    }
    Ok(a)
}



pub fn run(job: &Value) -> Result<Value, String> {
    run_owned(job, Db::new()).map(|(report, _)| report)
}

/// `dbNetwork::readLibertyAfter` -> `Resizer::postReadLiberty` -> `copyDontUseFromLiberty`, after
/// every read_liberty: the liberty dont_use cells of EVERY library read so far are put back into
/// dont_use_, so one cleared by unset_dont_use comes back.
fn post_read_liberty_dont_use(dont_use: &mut BTreeSet<String>, libs: &[Library]) {
    for l in libs {
        dont_use.extend(l.cells.values().filter(|c| c.dont_use).map(|c| c.name.clone()));
    }
}

/// `set_dont_use_cmd` -> `Resizer::setDontUse(cell, dont_use)` for each cell a `get_lib_cells`
/// pattern matches in any library: inserted into dont_use_, or (unset_dont_use) erased from it.
fn set_dont_use_cells(dont_use: &mut BTreeSet<String>, libs: &[Library], pat: &str, on: bool) {
    for lib in libs {
        for c in lib.cells.keys().filter(|c| glob_match(pat, c)) {
            if on {
                dont_use.insert(c.clone());
            } else {
                dont_use.remove(c);
            }
        }
    }
}

/// The timer's levels a session carries between jobs: each pin's level, by pin name.
pub type Levels = BTreeMap<String, i32>;

/// [`run`] on a database already open (the steps may still read one over it), handing the
/// database back as the steps left it — for an engine that runs the resizer on its own design
/// mid-command (global placement's timing-driven iterations). The session's levels come from the
/// job's `sta_levels` and go back in the report's (see [`run_levels`] to keep them out of JSON).
pub fn run_owned(job: &Value, db: Db) -> Result<(Value, Db), String> {
    let levels: Option<Levels> = match &job["sta_levels"] {
        Value::Object(m) => Some(m.iter().filter_map(|(k, v)| v.as_i64().map(|l| (k.clone(), l as i32))).collect()),
        _ => None,
    };
    let (mut report, db, levels) = run_levels(job, db, levels)?;
    if let Some(l) = levels {
        report["sta_levels"] = json!(l);
    }
    Ok((report, db))
}

/// [`run_owned`] with the session's levels handed in and back as a map rather than through the
/// job and the report: a large block carries millions of them, and the JSON round trip copies
/// them several times per call. `levels` stands for the job's `sta_levels` (which is not read);
/// the levels the steps left come back in place of the report's.
pub fn run_levels(job: &Value, db: Db, levels: Option<Levels>) -> Result<(Value, Db, Option<Levels>), String> {
    let mut db = db;
    let mut libs = Libs::default();
    // `Resizer::dont_use_`: one set. Every read_liberty re-adds the liberty dont_use cells of
    // every library read so far (`postReadLiberty` -> `copyDontUseFromLiberty`), set_dont_use adds,
    // unset_dont_use removes (liberty-marked cells too, until the next read_liberty).
    let mut dont_use_state: BTreeSet<String> = BTreeSet::new();
    let mut liberty = vyges_est::liberty::LibertyClocks::default();
    let mut rc = vyges_est::rc::Rc::new();
    let mut sdc: Option<vyges_loom::sdc::Sdc> = None;
    let mut estimated = false;
    // `set_routing_alpha` (the Steiner builder's; 0.3 by default): the estimate reads the value
    // in force when it ran, the repair's trees the value in force when repair_design does.
    let mut routing_alpha = 0.3f32;
    // `set_global_routing_layer_adjustment * F`: the capacity every routing layer keeps back
    let mut routing_adjustment = 0.0f32;
    let mut estimate_alpha = routing_alpha;
    // The design the estimate saw, when it differs from the one repaired (a job's `db` on the
    // estimate step: the reference keeps an estimate across a later cell MOVE — est has no callback
    // for one — so it repairs on the earlier placement's parasitics).
    let mut estimate_db: Option<String> = None;
    // The constraints as the estimate saw them (an estimate step's "sdc"), when a port load was
    // set after it: the estimate's pi models were reduced without it.
    let mut estimate_sdc: Option<String> = None;
    // The RC in force when the estimate ran (later re-estimates read the RC in force then).
    let mut estimate_rc: Option<vyges_est::rc::Rc> = None;
    let units = |l: &vyges_est::liberty::LibertyClocks| -> Result<vyges_est::rc::Units, String> {
        let u = l.units.ok_or("RC before a liberty library: the timer's default units are not modelled")?;
        Ok(vyges_est::rc::Units { resistance: u.resistance, capacitance: u.capacitance, distance: u.distance })
    };
    // the decision lines are kept only for a job that writes them
    let mut trace = Trace { off: job["trace"].as_str().is_none(), ..Trace::default() };
    let mut outcome: Option<Result<repair_design::Outcome, Stop>> = None;
    // The estimator's per-net state after an edit made inside its incremental guard (buffer_ports):
    // a later repair starts from it rather than from a fresh estimate.
    let mut carried: Option<crate::scene_parasitics::SceneParasitics> = None;
    let mut buffered: Vec<buffer_ports::Outcome> = Vec::new();
    // `remove_buffers`: each run's outcome.
    let mut removals: Vec<crate::remove_buffers::Outcome> = Vec::new();
    // Each repair_tie_fanout's result. A later repair is refused: the ties' new nets would reach
    // it through the estimator's callbacks, which are not modelled across this command.
    let mut tie_runs: Vec<Value> = Vec::new();
    // Each repair_clock_nets' result, and the resizer's clock buffer list (`clk_buffers_`) as the
    // session left it — `clock_buffers`, standing for what clock_tree_synthesis set.
    let mut clock_runs = Runs::default();
    let mut clk_buffers: Vec<String> = Vec::new();
    let mut resizer_ran = false;
    // `set_propagated_clock` on the clock, and as the estimate saw it.
    let mut propagated = false;
    let mut estimate_propagated = false;
    let mut sdc_propagated = false;
    // `set_max_delay` / `set_min_delay` in the file: read by repair_timing's search, which says
    // which forms it models; every other command refuses them.
    let mut sdc_path_delays = false;
    // Each repair_timing's lines; a refusal after them stops the job.
    let mut timing_runs = Runs::default();
    // `makePathGroup`'s group paths, in the order the commands made them.
    let mut made_groups: Vec<vyges_sta::sdc::PathDelay> = Vec::new();
    // The groups the script made with `rsz::resolve_path_group`, in the order it made them.
    let mut group_order: Vec<String> = Vec::new();
    // `set_debug_level`: each (tool, group) and its level.
    let mut debug_levels: BTreeMap<(String, String), i64> = BTreeMap::new();
    let mut timing_stop: Option<String> = None;
    // The last repair_design's progress table (`printProgress`), as the reference prints it.
    let mut repair_progress: Vec<String> = Vec::new();
    // `resize_slack_preamble`: what `Resizer::resizeSlackPreamble` logged — each corner without a
    // wire resistance (RSZ-0088), and RSZ-0089 when no corner has one.
    let mut slack_preamble: Option<Value> = None;
    // `notes`: what this engine adds to the reference's output, at info level — a limit that was
    // read but can never act (not a reference message; reported so it is not a silent no-op).
    let mut notes: Vec<Value> = Vec::new();
    // `sta_warnings`: the timer's own warnings from the preamble (STA-1555 from define_scene).
    let mut sta_warnings: Vec<Value> = Vec::new();
    // `sta_levels`: the timer's levels a caller carries from an earlier job (its session), given
    // to each timing step (repair_design included) and returned as the last left them; a
    // repair_design that edits the netlist relevelizes them and hands them on.
    let mut sta_levels: Option<Levels> = levels;
    // `clock_latencies`: global placement's virtual clock tree for this reweight (`virtual_cts`'s
    // result, set in the timer as `setClockLatency(clk, pin)` before every timing step).
    let virtual_latencies: Vec<(String, String, f32)> = job["clock_latencies"]
        .as_array()
        .map(|a| a.iter().filter_map(|x| Some((x["clock"].as_str()?.to_string(), x["pin"].as_str()?.to_string(), x["delay"].as_f64()? as f32))).collect())
        .unwrap_or_default();
    let mut virtual_cts_report: Option<Value> = None;
    let mut clock_nets_report: Option<Value> = None;
    // `global_route`: the router's result (its routes, and the parasitics
    // `estimate_parasitics -global_routing` builds from them); `gr_estimated` when that estimate is
    // the one in force (`estimated` stays for the placement estimate's).
    let mut groute: Option<vyges_grt::global_route::RouteResult> = None;
    let mut groute_opts: Option<vyges_grt::global_route::RouteOptions> = None;
    let mut gr_estimated = false;
    // `Libs::align_scene_order`'s reasons, printed (`VYGES_RSZ_EDIT_STATS`) once the reads are done
    let mut unaligned: Vec<String> = Vec::new();
    let steps = split_repair_timing(job["steps"].as_array().ok_or("steps")?);
    for step in &steps {
        let cmd = step["cmd"].as_str().ok_or("cmd")?;
        if cmd != "read_liberty" && std::env::var_os("VYGES_RSZ_EDIT_STATS").is_some() {
            for why in std::mem::take(&mut unaligned) {
                eprintln!("VYGEDIT|unaligned|{why}");
            }
        }
        let args: Vec<String> = step["args"].as_array().map(|a| a.iter().filter_map(Value::as_str).map(String::from).collect()).unwrap_or_default();
        // Whether a resizer command before this one ran `initBlock` (each of these does, early).
        let block_inited = resizer_ran;
        let resizer_cmd = matches!(cmd, "repair_design" | "buffer_ports" | "repair_timing" | "repair_tie_fanout" | "repair_clock_nets");
        resizer_ran |= resizer_cmd;
        // The resizer reads `cmdScene()` as the first scene (as `define_corners` left it):
        // `define_scene` leaves the LAST scene defined there unless `set_scene` moves it.
        if resizer_cmd {
            libs.check_defined_scenes()?;
            if libs.cmd_scene != 0 {
                return Err(format!("{cmd}: the command scene is {} (not the first scene): not modelled", libs.scene_name(libs.cmd_scene)));
            }
        }
        crate::stage(&format!("step:{cmd}"));
        match cmd {
            "read_lef" => {
                let path = args.last().ok_or("read_lef path")?;
                db.read_lef(path).map_err(|e| format!("{path}: {e}"))?
            }
            "read_def" => {
                let path = args.last().ok_or("read_def path")?;
                db.read_def(path, "default").map_err(|e| format!("{path}: {e}"))?
            }
            "read_db" => {
                let path = args.last().ok_or("read_db path")?;
                db = Db::open(path).map_err(|e| format!("{path}: {e}"))?
            }
            "read_liberty" => {
                // `Sta::readLiberty` after `define_scene` maps the library into every scene
                // (`updateLibertyScenes`) without binding it to any: not modelled.
                if libs.scenes_defined {
                    return Err("read_liberty after define_scene: not modelled".into());
                }
                if args.iter().any(|a| a == "-min" || a == "-max") {
                    return Err("read_liberty -min / -max: min/max libraries are not modelled".into());
                }
                // `-corner c`: the library serves that scene only; without it, every scene.
                let scene = match args.iter().position(|a| a == "-corner") {
                    Some(i) => {
                        let c = args.get(i + 1).ok_or("read_liberty -corner needs a corner")?;
                        Some(libs.scenes.iter().position(|s| s == c).ok_or_else(|| format!("read_liberty -corner {c}: corner not defined"))?)
                    }
                    None => None,
                };
                let path = args.last().ok_or("read_liberty path")?;
                let text = read_text(path)?;
                liberty.read(&text).map_err(|e| format!("{path}: {e}"))?;
                let group = vyges_sta::liberty_parse::parse(&text).map_err(|e| format!("{path}: {e}"))?;
                // A model's value is scaled by the library's k_ factors at the operating
                // conditions; only an unscaled library is modelled.
                if group.simple.iter().any(|(n, _)| n.starts_with("k_")) || group.groups_of("scaling_factors").next().is_some() {
                    return Err(format!("{path}: liberty k_ scale factors are not modelled"));
                }
                let lib = Library::read(&group).map_err(|e| format!("{path}: {e} (not modelled)"))?;
                if !libs.scene_libs.is_empty() {
                    if libs.libs.is_empty() {
                        libs.link_scene = scene;
                    }
                    for (k, sl) in libs.scene_libs.iter_mut().enumerate() {
                        if scene.is_none_or(|c| c == k) {
                            sl.push(lib.clone());
                        }
                    }
                } else if scene.is_some() {
                    return Err("read_liberty -corner without define_corners (not modelled)".into());
                }
                libs.libs.push(lib);
                libs.lib_files.push(path.clone());
                // the reasons a scene stays as read (it is then built on its own), as of the last read
                unaligned = libs.align_scene_order();
                post_read_liberty_dont_use(&mut dont_use_state, &libs.libs);
            }
            // `set_dont_use_cmd`: each element of the list through `get_lib_cells` — a cell-name
            // glob (`*`, `?`) over every library read so far; no match only warns.
            // `unset_dont_use` is the same command with dont_use 0 (`Resizer::setDontUse(cell, false)`:
            // erased from dont_use_).
            "set_dont_use" | "unset_dont_use" => {
                // The buffer list is found once and kept (findBuffers returns early when it has one).
                if !buffered.is_empty() {
                    return Err(format!("{cmd} after buffer_ports: the kept buffer list is not modelled"));
                }
                for a in &args {
                    for pat in a.split_whitespace() {
                        // A SWIG object handle (`_<hex>_p_LibertyCell`) is a cell object logged
                        // without its name: as a pattern it would silently match nothing.
                        if pat.starts_with('_') && pat.contains("_p_") {
                            return Err(format!("{cmd} {pat}: an object handle, not a cell name (not modelled)"));
                        }
                        if pat.contains(['/', '[', ']', '\\']) {
                            return Err(format!("{cmd} {pat}: library-qualified or bracketed patterns are not modelled"));
                        }
                        set_dont_use_cells(&mut dont_use_state, &libs.libs, pat, cmd == "set_dont_use");
                    }
                }
            }
            // The scenes, in order; before any library (a later one would remap them).
            "define_corners" => {
                if !libs.libs.is_empty() {
                    return Err("define_corners after read_liberty: not modelled".into());
                }
                rc.define_corners(&args);
                libs.scenes = args.clone();
                libs.scene_libs = vec![Vec::new(); args.len()];
            }
            // OpenSTA at the f11b4276 pin: the scenes are defined AFTER the reads, binding read
            // libraries by name or filename (`Libs::define_scene`).
            "define_scene" => {
                let mut name = None;
                let mut files: Option<Vec<String>> = None;
                let mut it = args.iter();
                while let Some(a) = it.next() {
                    match a.as_str() {
                        "-liberty" => files = Some(it.next().ok_or("define_scene -liberty needs a value")?.split_whitespace().map(String::from).collect()),
                        k if k.starts_with('-') => return Err(format!("define_scene {k}: not modelled")),
                        n if name.is_none() => name = Some(n.to_string()),
                        n => return Err(format!("define_scene {n}: one scene name expected")),
                    }
                }
                let name = name.ok_or("define_scene needs a name")?;
                let files = files.ok_or_else(|| format!("define_scene {name} without -liberty: not modelled"))?;
                if !libs.scene_libs.is_empty() && !libs.scenes_defined {
                    return Err("define_scene after define_corners: not modelled".into());
                }
                for w in libs.define_scene(&name, &files)? {
                    sta_warnings.push(json!({ "code": "STA-1555", "severity": "warning", "message": w.trim_start_matches("STA-1555 ") }));
                }
                rc.define_corners(&libs.scenes);
                unaligned = libs.align_scene_order();
            }
            "set_scene" => libs.set_scene(args.first().ok_or("set_scene needs a name")?)?,
            "set_layer_rc" => rc.set_layer_rc(&mut db, units(&liberty)?, &args)?,
            // The argument checks first: the reference raises them before converting any value.
            "set_wire_rc" => {
                rc.check_set_wire_rc(&db, &args)?;
                rc.set_wire_rc(&db, units(&liberty)?, &args)?
            }
            // `-global_routing`: `estimateGlobalRouteRC` — every routed net's network from its route
            // (`MakeWireParasitics`), over the router's routes as they stand.
            "estimate_parasitics" if args.iter().any(|a| a == "-global_routing") => {
                if args.len() != 1 {
                    return Err(format!("estimate_parasitics {}: options with -global_routing are not modelled", args.join(" ")));
                }
                if groute.is_none() {
                    return Err("estimate_parasitics -global_routing before global_route: not modelled".into());
                }
                estimated = false;
                gr_estimated = true;
                carried = None;
            }
            "estimate_parasitics" => {
                if !args.iter().any(|a| a == "-placement") {
                    return Err("estimate_parasitics without -placement: not modelled".into());
                }
                estimated = true;
                gr_estimated = false;
                carried = None;
                estimate_alpha = routing_alpha;
                estimate_db = step["db"].as_str().map(String::from);
                estimate_sdc = step["sdc"].as_str().map(String::from);
                estimate_rc = Some(rc.clone());
                estimate_propagated = propagated;
            }
            // One clock is modelled, so the clock it names is that one.
            "set_propagated_clock" => propagated = true,
            // `setenv <name> <value>`: an environment variable a script set (`set ::env(..)`). No
            // policy reads one since upstream c4fef946416 (the `RSZ_*` knobs became config fields
            // at their old unset defaults), so it is checked for shape and has no effect.
            "setenv" => {
                let [_name, _value] = args.as_slice() else { return Err(format!("setenv {}: needs a name and a value", args.join(" "))) };
            }
            // `rsz::resolve_path_group <name>` (the script's own, before the command): makes the
            // group when the constraints lack it. The captured SDC already has it, but written in
            // `ExceptionPathLess` order (`WriteSdc::writeExceptions` sorts), which loses the
            // creation order the exception ids follow; this restores it.
            "rsz::resolve_path_group" => {
                let [name] = args.as_slice() else { return Err(format!("rsz::resolve_path_group {}: needs one name", args.join(" "))) };
                if !group_order.contains(name) {
                    group_order.push(name.clone());
                }
            }
            // `set_debug_level <tool> <group> <level>`: debug lines are not output this engine
            // scores, except a group that adds report lines (the move tracker's, RSZ-0211 on).
            "set_debug_level" => {
                let [tool, group, level] = args.as_slice() else { return Err(format!("set_debug_level {}: needs a tool, a group and a level", args.join(" "))) };
                let level: i64 = level.parse().map_err(|_| format!("set_debug_level {level}: not an integer"))?;
                debug_levels.insert((tool.clone(), group.clone()), level);
            }
            // `set_global_routing_layer_adjustment * F`: every routing layer's capacity reduced by
            // the fraction F, as the router's global adjustment. One layer's own adjustment (a layer
            // name in place of `*`) is not modelled.
            "set_global_routing_layer_adjustment" => {
                let [layers, v] = args.as_slice() else { return Err(format!("set_global_routing_layer_adjustment {}: needs layers and a value", args.join(" "))) };
                if layers != "*" {
                    return Err(format!("set_global_routing_layer_adjustment {layers}: one layer's adjustment is not modelled (all layers, `*`, is)"));
                }
                routing_adjustment = v.parse::<f32>().map_err(|_| format!("set_global_routing_layer_adjustment {v}: not a number"))?;
            }
            // `set_routing_layers -signal lo-hi [-clock lo-hi]`: the block's routing layer range.
            "set_routing_layers" => {
                let mut i = 0;
                while i < args.len() {
                    let range = args.get(i + 1).ok_or_else(|| format!("set_routing_layers {}: a range", args[i]))?;
                    let (lo, hi) = range.split_once('-').ok_or_else(|| format!("set_routing_layers {range}: lo-hi"))?;
                    let level = |n: &str| -> Result<i32, String> {
                        match db.layer_get_routing_level(n) {
                            0 => Err(format!("set_routing_layers: {n} is not a routing layer")),
                            l => Ok(l),
                        }
                    };
                    let (lo, hi) = (level(lo)?, level(hi)?);
                    match args[i].as_str() {
                        "-signal" => {
                            db.block_set_min_routing_layer(lo).map_err(|e| e.to_string())?;
                            db.block_set_max_routing_layer(hi).map_err(|e| e.to_string())?;
                        }
                        "-clock" => {
                            db.block_set_min_layer_for_clock(lo).map_err(|e| e.to_string())?;
                            db.block_set_max_layer_for_clock(hi).map_err(|e| e.to_string())?;
                        }
                        other => return Err(format!("set_routing_layers {other}: not modelled")),
                    }
                    i += 2;
                }
            }
            // `global_route` (no options): FastRoute over the design, timing-driven on this
            // design's constraints (the router reads its net slacks from the timer, as the
            // reference's does). Its routes stay for `estimate_parasitics -global_routing`.
            "global_route" => {
                if !args.is_empty() {
                    return Err(format!("global_route {}: options are not modelled", args.join(" ")));
                }
                if estimated || gr_estimated {
                    return Err("global_route after estimate_parasitics: the router's timer on those parasitics is not modelled".into());
                }
                if libs.scene_count() > 1 {
                    return Err("global_route over several corners: not modelled".into());
                }
                let mut opts = vyges_grt::global_route::RouteOptions::new();
                opts.liberty = Some(liberty.clone());
                opts.alpha = routing_alpha;
                opts.adjustment = routing_adjustment;
                (opts.layer_rc, opts.via_rc) = grt_layer_rc(&db, &rc);
                if let Some(s) = sdc.as_ref() {
                    if sdc_has_sim_or_clock_slew(s) {
                        return Err("global_route under set_case_analysis / set_logic_* / set_clock_transition: the router's timer does not apply them (not modelled)".into());
                    }
                    let lib0 = libs.default_library().ok_or("global_route before any liberty library")?;
                    opts.clock_sources = s.clocks.iter().filter(|c| !c.is_virtual()).flat_map(|c| c.sources.iter().cloned()).collect();
                    let ssdc = search_sdc_on(s, &vyges_grt::timer::netlist(&db), lib0.time_scale, propagated || sdc_propagated, false)?;
                    opts.timing = Some(vyges_grt::timer::Timing { libs: libs.libs.clone(), constraints: Default::default(), sdc: Some(ssdc) });
                }
                let res = vyges_grt::global_route::route_design(&mut db, &opts, &grt_stt, &grt_flutes).map_err(|e| format!("global_route: {e}"))?;
                global_route_verdict(res.total_overflow)?;
                // The router leaves its gcell grid on the block (`GCELLGRID` in the written DEF),
                // as the engine's own `global_route` step does.
                let (x, y) = res.gcell_grid;
                db.block_reset_gcell_grid(x, y).map_err(|e| format!("global_route: {e}"))?;
                groute = Some(res);
                groute_opts = Some(opts);
            }
            "set_routing_alpha" => {
                if args.iter().any(|a| a.starts_with('-')) {
                    return Err(format!("set_routing_alpha {}: per-net / min_fanout / min_hpwl alphas are not modelled", args.join(" ")));
                }
                let [v] = args.as_slice() else { return Err("set_routing_alpha needs one value".into()) };
                routing_alpha = v.parse::<f32>().map_err(|_| format!("set_routing_alpha {v}: not a number"))?;
            }
            // The design's constraints as the reference held them when repair_design ran.
            "read_sdc" => {
                let path = args.last().ok_or("read_sdc path")?;
                // Read against the linked design, as the reference does: object queries
                // (-filter, -of_objects) select from the database's ports, instances and pins.
                let s = if db.inst_names().is_empty() {
                    vyges_loom::sdc::Sdc::load(path)
                } else {
                    vyges_loom::sdc::Sdc::load_with(path, &crate::env::sdc_design(&db, &libs))
                }
                .map_err(|e| format!("{path}: {}", e.0))?;
                // A command whose object query could still not be evaluated was not applied:
                // refuse rather than repair against constraints the file did not mean.
                if let Some(q) = s.unevaluated_queries.first() {
                    return Err(format!("{path}: {q}: object query not evaluated, not modelled"));
                }
                // `Sdc::setClockLatency(clk)` removes an earlier `set_propagated_clock` on the clock
                // (the later command wins): after the run propagated the clocks, the file's network
                // latency would make a clock ideal again. The search reads the run's propagation as
                // coming after the file (`vyges_sta::scenes::mode_search_sdc`), so this order is refused.
                if propagated && s.clock_latencies.iter().any(|l| !l.flags.iter().any(|f| f == "-source")) {
                    return Err(format!("{path}: set_clock_latency read after set_propagated_clock (the latency makes the clock ideal again): not modelled"));
                }
                // set_max_transition / set_max_fanout / set_max_capacitance on the design are
                // modelled (the limits), and set_max_transition on clocks for repair_timing; on any
                // other object they are not. `group_path`: read by
                // repair_timing's search (`search_sdc_on`), which refuses what it does not model.
                let unmodelled: Vec<&str> = s
                    .ignored_affecting_timing()
                    .into_iter()
                    .filter(|c| (*c != "set_max_transition" || (s.max_transition_on_objects && !sdc_max_transition_on_clocks_only(&s))) && (*c != "set_max_fanout" || s.max_fanout_on_objects) && *c != "set_max_capacitance" && *c != "set_driving_cell" && *c != "set_propagated_clock" && *c != "set_max_delay" && *c != "set_min_delay" && *c != "group_path" && !SIM_AND_CLOCK_SLEW.contains(c) && !sdc_inert_for_repair(&s, c))
                    .collect();
                if !unmodelled.is_empty() {
                    return Err(format!("{path}: {} not modelled", unmodelled.join(", ")));
                }
                // `set_case_analysis` / `set_logic_*`: the logic simulation's seeds (`Sta::isConstant`,
                // read by every command that times or buffers); `set_clock_transition`: the ideal
                // clocks' slews (`ClkNetwork::idealClkSlew`). The forms not modelled refuse here.
                if !db.inst_names().is_empty() {
                    crate::env::sdc_constraints(&s, &db).map_err(|e| format!("{path}: {e}"))?;
                }
                sdc_cap_objects_modelled(&s).map_err(|e| format!("{path}: {e}"))?;
                // `set_propagated_clock` in the file: read by repair_timing's search; the other
                // commands refuse it when they run.
                sdc_propagated = !s.propagated.is_empty();
                sdc_path_delays = !s.path_delays.is_empty();
                sdc = Some(s);
            }
            "buffer_ports" | "repair_design" | "repair_timing" if !tie_runs.is_empty() => return Err(format!("{cmd} after repair_tie_fanout: not modelled")),
            "repair_tie_fanout" if gr_estimated => return Err("repair_tie_fanout on global-route parasitics: not modelled".into()),
            "repair_tie_fanout" => tie_runs.push(repair_tie_fanout(&mut db, &libs, &args, block_inited)?),
            // `set_dont_touch`: each object an instance, else a net (dbInst / dbNet setDoNotTouch).
            "set_dont_touch" => {
                for o in &args {
                    let (inst, net) = (db.block_get_insts().contains(o), db.block_get_nets().contains(o));
                    match (inst, net) {
                        (true, false) => db.inst_set_do_not_touch(o, true).map_err(|e| e.to_string())?,
                        (false, true) => db.net_set_do_not_touch(o, true).map_err(|e| e.to_string())?,
                        _ => return Err(format!("set_dont_touch {o}: not exactly one instance or net (not modelled)")),
                    }
                }
            }
            // `remove_buffers [insts]` (`Resizer::removeBuffers`): no timing, only `initBlock`; the
            // SDC's `isConstrained` keeps a buffer whose pins it names.
            // `repair_power` (OpenROAD #12180): its arguments are read as the reference's proc
            // reads them; the run itself (PowerParallelEvalPolicy) is not modelled.
            "repair_power" => {
                let mut i = 0;
                while i < args.len() {
                    match args[i].as_str() {
                        "-setup_margin" | "-hold_margin" | "-vt_budget" if i + 1 < args.len() => i += 1,
                        "-verbose" => {}
                        other => return Err(format!("repair_power {other}: not modelled")),
                    }
                    i += 1;
                }
                return Err("repair_power (PowerParallelEvalPolicy): not modelled".into());
            }
            "remove_buffers" => {
                if estimated || gr_estimated {
                    return Err("remove_buffers after estimate_parasitics: not modelled (the incremental parasitics update)".into());
                }
                if !db.block_get_mod_insts().is_empty() {
                    return Err("remove_buffers on a hierarchical design: not modelled".into());
                }
                let all: BTreeSet<String> = db.block_get_insts().into_iter().collect();
                // `get_cells $args`: each name an instance, in the order given.
                for a in &args {
                    if a.contains(['*', '?']) || !all.contains(a) {
                        return Err(format!("remove_buffers {a}: not exactly one instance (patterns and unknown names are not modelled)"));
                    }
                }
                let pins = match &sdc {
                    Some(s) => crate::env::remove_buffers_sdc_pins(s, &db)?,
                    None => BTreeSet::new(),
                };
                let m = masters(&db)?;
                let mut design = crate::odb_design::OdbRemoval::new(&mut db, &libs, &m, pins);
                let o = crate::remove_buffers::remove_buffers(&mut design, &args)?;
                for l in &o.lines {
                    say(&json!(l));
                }
                removals.push(o);
                if let Some(path) = step["write_def"].as_str() {
                    db.write_def(path).map_err(|e| format!("{path}: {e}"))?;
                }
            }
            "buffer_ports" if gr_estimated => return Err("buffer_ports on global-route parasitics: not modelled".into()),
            "buffer_ports" => {
                if sdc_propagated {
                    return Err("set_propagated_clock: not modelled for buffer_ports".into());
                }
                if sdc_path_delays {
                    return Err("set_max_delay / set_min_delay: not modelled for buffer_ports".into());
                }
                link_corner_is_first(&libs)?;
                let o = buffer_ports::Options::parse(&args)?;
                let dont_use = dont_use_state.clone();
                let m = masters(&db)?;
                if !db.block_get_mod_insts().is_empty() {
                    return Err("buffer_ports on a hierarchical design: not modelled".into());
                }
                let netlist = vyges_grt::timer::netlist(&db);
                // `Sim`'s constants (`Sta::isConstant`): a tie cell's output and what it holds, and
                // what the SDC's `set_case_analysis` / `set_logic_*` hold (`seedConstants`) — a port
                // held constant gets no buffer.
                let constraints = sdc.as_ref().map(|s| crate::env::sdc_constraints(s, &db)).transpose()?.unwrap_or_default();
                let constant_values = crate::env::constant_values_sdc(&db, &liberty, sdc.as_ref())?;
                let constants = crate::env::constants_by_name(constant_values.clone());
                // selectBufferCell: the user's cell (a buffer), else findBuffers' port buffer.
                let weakest = match &o.buffer_cell {
                    Some(c) => {
                        if !libs.link_cell(c).is_some_and(|c| c.is_buffer()) {
                            return Err(format!("buffer_ports -buffer_cell {c}: not a buffer"));
                        }
                        c.clone()
                    }
                    None => crate::preamble::find_buffers(&libs, &m, &dont_use, true).map_err(|e| e.message().to_string())?.port_buffer,
                };
                let clock_sources: Vec<String> = sdc.as_ref().map(|s| s.clocks.iter().filter(|c| !c.is_virtual()).flat_map(|c| c.sources.iter().cloned()).collect()).unwrap_or_default();
                crate::env::constants_off_clock_networks(&db, &liberty, &clock_sources, &constraints, &constant_values)?;
                rc.sort_clk_and_signal_layers();
                // Inside the guard every edit marks its nets invalid — once parasitics exist.
                let parasitics = match (carried.take(), estimated) {
                    (Some(p), _) => p,
                    (None, true) => {
                        let mut est_rc = estimate_rc.clone().expect("estimated");
                        est_rc.sort_clk_and_signal_layers();
                        let caps = port_caps_at(estimate_sdc.as_deref(), sdc.as_ref(), &libs, &netlist)?;
                        crate::env::estimate_state_scenes(&db, estimate_db.as_deref(), &netlist, &est_rc, &liberty, &clock_sources, &crate::env::est_clocks(sdc.as_ref(), estimate_propagated), estimate_alpha, libs.scene_count(), &caps, None, &constraints)?
                    }
                    (None, false) => vec![HashMap::new(); libs.scene_count()].into(),
                };
                let info = net_info(&db, &netlist)?;
                let estimating = estimated && !no_signal_cap(&db, &rc);
                let core = (db.block_get_core_area_x_min(), db.block_get_core_area_y_min(), db.block_get_core_area_x_max(), db.block_get_core_area_y_max());
                let core = (core != (0, 0, 0, 0)).then_some(core);
                let port_caps = port_caps_at(step["sdc"].as_str(), sdc.as_ref(), &libs, &netlist)?;
                let mut design = CliDesign { constants: constants.clone(), constraints: constraints.clone(), alpha: routing_alpha, estimating, core, port_caps, sdc_pins: sdc.as_ref().map(sdc_cap_pins).unwrap_or_default(), ..CliDesign::new(&mut db, &rc, &liberty, &libs, &clock_sources, netlist, parasitics, info) };
                let r = buffer_ports::buffer_ports(&mut design, &o, &weakest);
                let parasitics = std::mem::take(&mut design.parasitics);
                match r {
                    Ok(b) => buffered.push(b),
                    Err(Stop::Refused { msg, .. }) => return Err(format!("{msg} (not modelled)")),
                    Err(Stop::Error { code, msg }) => return Err(format!("{code}: {msg}")),
                }
                if estimated {
                    carried = Some(parasitics);
                }
                // The design as buffer_ports left it.
                if let Some(path) = step["write_def"].as_str() {
                    db.write_def(path).map_err(|e| format!("{path}: {e}"))?;
                }
            }
            "repair_design" => {
                if outcome.is_some() {
                    return Err("a second repair_design: not modelled".into());
                }
                link_corner_is_first(&libs)?;
                if sdc_propagated {
                    return Err("set_propagated_clock: not modelled for repair_design".into());
                }
                if sdc_path_delays {
                    return Err("set_max_delay / set_min_delay: not modelled for repair_design".into());
                }
                let mut a = parse_args(&args)?;
                // dont_use_ (`dont_use_state`): liberty dont_use cells as read_liberty left them, then set/unset_dont_use.
                let dont_use = dont_use_state.clone();
                let m = masters(&db)?;
                let lib0 = libs.default_library().ok_or("repair_design before any liberty library")?;
                // The SDC's times are in the first library's unit (`user_time_to_sta`, here and in
                // `sdc_env`, `search_sdc_on`): witnessed in ps by global placement's reweight and by
                // repair_design on asap7 global-route parasitics.
                let limits = Limits {
                    design_max_transition: sdc.as_ref().and_then(|s| s.max_transition).map(|v| user_time_to_sta(v, lib0.time_scale)),
                    // `set_max_fanout` takes a float, unscaled.
                    design_max_fanout: sdc.as_ref().and_then(|s| s.max_fanout).map(|v| v as f32),
                    // In the first library's capacitance unit, like the time unit.
                    design_max_capacitance: sdc.as_ref().and_then(|s| s.max_capacitance).map(|v| crate::timing::user_cap_to_sta(v, lib0.cap_scale)),
                    port_max_capacitance: sdc.as_ref().map(|s| sdc_port_cap_limits(s, lib0.cap_scale)).unwrap_or_default(),
                    // A clock-scoped set_max_transition: `clockSlewLimit`, `checkSlew` and
                    // `checkLoadSlews` with the pins' clocks, from the repair's one search.
                    clock_slew_limits: match sdc.as_ref() {
                        Some(s) => sdc_clock_slew_limits(s, lib0.time_scale)?,
                        None => BTreeMap::new(),
                    },
                };
                if let Some(n) = inert_fanout_limit(limits.design_max_fanout, &libs) {
                    notes.push(n);
                }
                let clock_sources: Vec<String> = sdc.as_ref().map(|s| s.clocks.iter().filter(|c| !c.is_virtual()).flat_map(|c| c.sources.iter().cloned()).collect()).unwrap_or_default();
                let netlist = vyges_grt::timer::netlist(&db);
                if !estimated && !gr_estimated {
                    return Err("repair_design without estimate_parasitics: not modelled".into());
                }
                rc.sort_clk_and_signal_layers();
                // The logic simulation, once: the timer's constants, the estimate's skips and the
                // repair's held skips all read the design as it is here (nothing edits it between) —
                // under the SDC's `set_case_analysis` / `set_logic_*` (`Sta::isConstant`).
                let constraints = sdc.as_ref().map(|s| crate::env::sdc_constraints(s, &db)).transpose()?.unwrap_or_default();
                crate::stage("rd:netlist");
                let constant_values = crate::env::constant_values_checked(&db, &liberty, &clock_sources, &constraints)?;
                crate::stage("rd:constants");
                let held = {
                    let timing = vyges_est::placement::Timing { liberty: Some(&liberty), clock_sources: clock_sources.clone(), propagated: false };
                    Some(vyges_est::placement::skips_with_constants(&db, &timing, &constant_values)?)
                };
                // The estimator's state as an earlier edit (buffer_ports) left it, else the estimate.
                let parasitics = match carried.take() {
                    Some(p) => p,
                    // `estimateGlobalRouteRC`: every routed net's network from its route.
                    None if gr_estimated => {
                        let caps = port_caps_at(None, sdc.as_ref(), &libs, &netlist)?;
                        let res = groute.as_ref().expect("estimated from routes");
                        let map: HashMap<String, NetParasitics> = res
                            .routed_parasitics
                            .iter()
                            .map(|(net, n)| {
                                let mut p = vyges_grt::timer::timer_network(net, n);
                                p.port_pin_caps = Some(crate::env::net_port_caps(&caps, &p.node_names));
                                (net.clone(), p)
                            })
                            .collect();
                        vec![map].into()
                    }
                    // The estimate runs at the alpha in force when estimate_parasitics did.
                    None => {
                        let mut est_rc = estimate_rc.clone().expect("estimated");
                        est_rc.sort_clk_and_signal_layers();
                        let caps = port_caps_at(estimate_sdc.as_deref(), sdc.as_ref(), &libs, &netlist)?;
                        crate::env::estimate_state_scenes(&db, estimate_db.as_deref(), &netlist, &est_rc, &liberty, &clock_sources, &crate::env::est_clocks(sdc.as_ref(), estimate_propagated), estimate_alpha, libs.scene_count(), &caps, held.as_ref(), &constraints)?
                    }
                };
                crate::stage("rd:estimate_parasitics");
                let wire_rc: Vec<crate::buffered_net::WireRc> = (0..libs.scene_count())
                    .map(|k| {
                        let v = rc.resolved(&db.tech_get_name(), k);
                        crate::buffered_net::WireRc { h_res: v[0], v_res: v[1], h_cap: v[2], v_cap: v[3] }
                    })
                    .collect();
                let constants = crate::env::constants_by_name(constant_values);
                let info = net_info(&db, &netlist)?;
                let netlist_for_env = netlist.clone();
                let mut env = match &sdc {
                    Some(s) => sdc_env(s, &libs, &netlist_for_env)?,
                    None => vyges_sta::graph::SdcEnv::default(),
                };
                env.constants = constants.clone().into();
                let dbu = db.tech_get_db_units_per_micron();
                let core = (db.block_get_core_area_x_min(), db.block_get_core_area_y_min(), db.block_get_core_area_x_max(), db.block_get_core_area_y_max());
                let core = (core != (0, 0, 0, 0)).then_some(core);
                // Global-route parasitics are estimated whatever the wire RC says.
                let estimating = gr_estimated || !no_signal_cap(&db, &rc);
                // `IncrementalParasiticsGuard` on a global-route source: the router alive over the
                // repair (`IncrementalGRoute`), from the state `global_route` left.
                let gr = match (gr_estimated, groute.as_ref(), groute_opts.as_ref()) {
                    (true, Some(r), Some(o)) => {
                        // `initMacrosAndGrid`: `importDb`, `initGrid`, `setFixedGridCells`.
                        let grid = vyges_dpl::grid::Grid::build(&db)?;
                        let fixed = vyges_dpl::grid::FixedCells::build(&db, &grid)?;
                        let layers = std::sync::Arc::new(gr_layer_rc(&db, &rc));
                        Some(GrLive { after: r.after.clone(), opts: o.clone(), dirty: BTreeSet::new(), grid, fixed, layers, slacks: None })
                    }
                    _ => None,
                };
                // A diagnostic: the timer's delay calculation over the design as read, one line per
                // DMP gate call and per load (`Graph::find_delays`' trace), before any repair.
                let mpins = master_pins(&db)?;
                if let Some(path) = job["dcalc_trace"].as_str() {
                    let mut g = crate::repair_design::timer_graph(&libs, 0, &netlist, &env, &mpins).map_err(|e| e.message().to_string())?;
                    let mut lines = Vec::new();
                    g.find_delays(parasitics.scene(0), Some(&mut lines))?;
                    std::fs::write(path, lines.join("\n") + "\n").map_err(|e| format!("{path}: {e}"))?;
                }
                let port_caps = env.port_pin_cap.clone();
                let limits_of_block = sizing_limits(&db)?;
                // `-reroute` under global-route parasitics: `tryRerouteNet` asks the driver's max
                // slack, so the repair searches on the constraints (ideal clocks: a propagated one
                // is refused above). With no SDC every slack is INF and nothing is rerouted.
                if a.reroute && gr_estimated {
                    // `tryRerouteNet`'s slack searches again, so the repeaters made before it gain
                    // clock domains the repair's start did not see.
                    if !limits.clock_slew_limits.is_empty() {
                        return Err("set_max_transition on clocks with repair_design -reroute: not modelled".into());
                    }
                    let none = vyges_loom::sdc::Sdc::default();
                    a.search_sdc = Some(search_sdc_on(sdc.as_ref().unwrap_or(&none), &netlist, lib0.time_scale, false, false)?);
                }
                // The clock domains of a clock-scoped slew limit: `checkSlewsPreamble`'s and
                // `findAllArrivals`' search, once, on the constraints (ideal clocks).
                if !limits.clock_slew_limits.is_empty() {
                    if let Some(s) = sdc.as_ref() {
                        a.search_sdc = Some(search_sdc_on(s, &netlist, lib0.time_scale, false, false)?);
                    }
                }
                // `shouldLegalize` without a router (OpenROAD #11872): a design with detailed routes is
                // legalized under placement parasitics too (`initMacrosAndGrid`).
                let legal_grid = legal_grid_without_router(&db, gr.is_some())?;
                let mut design = CliDesign { constants: constants.clone(), constraints: constraints.clone(), alpha: routing_alpha, estimating, core, port_caps, sdc_pins: sdc.as_ref().map(sdc_cap_pins).unwrap_or_default(), gr, legal_grid, ..CliDesign::new(&mut db, &rc, &liberty, &libs, &clock_sources, netlist, parasitics, info) };
                if let Some(skips) = held {
                    design.hold_skips(skips)?;
                }
                let inputs = Inputs { libs: &libs, masters: &m, dont_use: &dont_use, limits, clock_sources: &clock_sources, dbu, wire_rc, sdc: env, master_pins: mpins, sizing_limits: limits_of_block, clock_pattern: Default::default() };
                // `RepairDesign::init` (OpenROAD #12556): `initDesignArea`, and the progress rows
                // read the area the resizer tracks through every edit, not a recount.
                crate::repair_setup::SetupDesign::init_design_area(&mut design);
                let area0 = crate::repair_setup::SetupDesign::tracked_design_area(&design);
                a.sta_levels = sta_levels.clone();
                crate::stage("rd:env");
                let r = repair_design::repair_design(&inputs, &mut design, &a, &mut trace);
                crate::stage("rd:order_back");
                // The estimator lives on past the repair (`findResizeSlacks` holds one incremental guard
                // over it and `fullyRebuffer`; the Tcl commands share the one estimator): its nets as
                // the repair's last `updateParasitics` left them are what the next step reads.
                if estimated && r.is_ok() {
                    // the end of `repairDesign`'s driver loop: every net the edits left invalid
                    crate::design::Design::update_parasitics(&mut design)?;
                    crate::stage("rd:update_parasitics");
                    carried = Some(std::mem::take(&mut design.parasitics));
                }
                // `RepairDesign::printProgress` (not verbose): the header, row 0, the final row and
                // the closing rule — area growth against the design area when the repair started.
                // Reported for gpl's reweight (`-vyges_resize_slack`), which prints it.
                if let Ok(o) = &r {
                    let edited = o.inserted_buffers > 0 || o.resized > 0;
                    // The session's levels after the repair (its edits relevelized): what a later
                    // timing step in this session starts from, carried or first levelized here. A
                    // session is a carried timer or the placer's reweight (findResizeSlacks, whose
                    // rebuffering follows in this job); a standalone repair reports no levels.
                    if sta_levels.is_some() || (edited && a.resize_slack) {
                        sta_levels = o.levels.clone().or(sta_levels.take());
                    }
                }
                if let Ok(o) = &r {
                    let area1 = crate::repair_setup::SetupDesign::tracked_design_area(&design);
                    let row = |label: &str, area: f64, resized: usize, buffers: usize, repaired: usize, left: usize| format!("{label:>9} | {:>+8.1}% | {resized:>7} | {buffers:>7} | {repaired:>13} | {left:>9}", (area - area0) / area0 * 1e2);
                    let table = vec![
                        "Iteration |   Area    | Resized | Buffers | Nets repaired | Remaining".to_string(),
                        "---------------------------------------------------------------------".to_string(),
                        row("0", area0, 0, 0, 0, o.drivers),
                        row("final", area1, o.resized, o.inserted_buffers, o.nets_repaired, 0),
                        "---------------------------------------------------------------------".to_string(),
                    ];
                    // The command prints it (before the summary lines); gpl's reweight call reads
                    // it from the report instead and prints it itself.
                    if a.resize_slack {
                        repair_progress = table;
                        repair_progress.extend(find_resize_slacks_violation_counters(o));
                    } else {
                        for l in &table {
                            say(&json!(l));
                        }
                    }
                }
                outcome = Some(r);
            }
            // The resizer's clock buffer list as clock_tree_synthesis left it in the session
            // (`setClockBuffersList` from its -buf_list): not a Tcl command, the session's state.
            "clock_buffers" => clk_buffers = args.clone(),
            "repair_clock_nets" if gr_estimated => return Err("repair_clock_nets on global-route parasitics: not modelled".into()),
            "repair_clock_nets" => {
                // `parse_max_wire_length`: -max_wire_length in microns, a positive float.
                let mut max_wire_length = 0.0f64;
                let mut it = args.iter();
                while let Some(a) = it.next() {
                    match a.as_str() {
                        "-max_wire_length" => {
                            // `sta::check_positive_float`: a number >= 0 (0 means "use the default
                            // length", which LibreLane's CTS_CLK_MAX_WIRE_LENGTH=0 relies on).
                            let raw = it.next().ok_or("repair_clock_nets -max_wire_length: a value is required")?;
                            let v: f64 = match raw.parse::<f64>() {
                                Ok(v) if v >= 0.0 => v,
                                _ => return Err(format!("STA-0572: -max_wire_length '{raw}' is not a positive float.")),
                            };
                            max_wire_length = v * 1e-6;
                        }
                        other => return Err(format!("repair_clock_nets {other}: not modelled")),
                    }
                }
                // `est::check_parasitics`.
                if !estimated {
                    return Err("repair_clock_nets without estimate_parasitics -placement: not modelled".into());
                }
                link_corner_is_first(&libs)?;
                // `repairClkNets` infers the list (inferClockBufferList) only when the session has none.
                if clk_buffers.is_empty() {
                    return Err("repair_clock_nets with no clock buffer list in the session (inferClockBufferList): not modelled".into());
                }
                let dont_use = dont_use_state.clone();
                let m = masters(&db)?;
                let lib0 = libs.default_library().ok_or("repair_clock_nets before any liberty library")?;
                // Any library time unit: the limits below are converted from user units with the
                // default library's scale, and repairClkNets repairs wire length only. Witnessed on
                // a cts regression with its libraries rescaled to 1ps: the reference's repair is
                // byte-identical to the 1ns run, and ours matches it.
                let limits = Limits {
                    design_max_transition: sdc.as_ref().and_then(|s| s.max_transition).map(|v| user_time_to_sta(v, lib0.time_scale)),
                    design_max_fanout: sdc.as_ref().and_then(|s| s.max_fanout).map(|v| v as f32),
                    design_max_capacitance: sdc.as_ref().and_then(|s| s.max_capacitance).map(|v| crate::timing::user_cap_to_sta(v, lib0.cap_scale)),
                    port_max_capacitance: sdc.as_ref().map(|s| sdc_port_cap_limits(s, lib0.cap_scale)).unwrap_or_default(),
                    clock_slew_limits: BTreeMap::new(),
                };
                // A clock-scoped set_max_transition (`clockSlewLimit`, `checkSlew` with the pin's
                // clocks) is read by repair_timing only.
                if sdc.as_ref().is_some_and(|s| !s.max_transition_objects.is_empty()) {
                    return Err("set_max_transition on clocks: not modelled for repair_clock_nets".into());
                }
                let clock_sources: Vec<String> = sdc.as_ref().map(|s| s.clocks.iter().filter(|c| !c.is_virtual()).flat_map(|c| c.sources.iter().cloned()).collect()).unwrap_or_default();
                // Per SDC clock, in the SDC's order: its source pins (a virtual clock has none).
                let clocks: Vec<Vec<String>> = sdc.as_ref().map(|s| s.clocks.iter().map(|c| c.sources.clone()).collect()).unwrap_or_default();
                let netlist = vyges_grt::timer::netlist(&db);
                rc.sort_clk_and_signal_layers();
                let mut est_rc = estimate_rc.clone().expect("estimated");
                est_rc.sort_clk_and_signal_layers();
                let clock_propagated = propagated || sdc_propagated;
                let constraints = sdc.as_ref().map(|s| crate::env::sdc_constraints(s, &db)).transpose()?.unwrap_or_default();
                let parasitics = match carried.take() {
                    Some(p) => p,
                    None => {
                        let caps = port_caps_at(estimate_sdc.as_deref(), sdc.as_ref(), &libs, &netlist)?;
                        crate::env::estimate_state_scenes(&db, estimate_db.as_deref(), &netlist, &est_rc, &liberty, &clock_sources, &crate::env::est_clocks(sdc.as_ref(), estimate_propagated), estimate_alpha, libs.scene_count(), &caps, None, &constraints)?
                    }
                };
                let wire_rc: Vec<crate::buffered_net::WireRc> = (0..libs.scene_count())
                    .map(|k| {
                        let v = rc.resolved(&db.tech_get_name(), k);
                        crate::buffered_net::WireRc { h_res: v[0], v_res: v[1], h_cap: v[2], v_cap: v[3] }
                    })
                    .collect();
                // `check_max_wire_length $max_wire_length true`: with a wire resistance at the
                // command scene, the length past which buffering pays — RSZ-0065 when a shorter
                // one was given, RSZ-0058 and that length when none was.
                let mut lines: Vec<Value> = Vec::new();
                let buffers = crate::preamble::find_buffers(&libs, &m, &dont_use, true).map_err(|e| e.message().to_string())?;
                let (tgt_slews, _, _) = crate::preamble::find_target_loads(&libs, &buffers.cells, &dont_use);
                let mpins = master_pins(&db)?;
                if wire_rc.first().is_some_and(|rc| (rc.h_res + rc.v_res) / 2.0 > 0.0) {
                    let ctx = crate::max_wire_length::Ctx { libs: &libs, buffers: &buffers.cells, tgt_slews, wire_rc: &wire_rc, master_pins: &mpins };
                    let mut lengths = Vec::new();
                    let min_delay = crate::max_wire_length::find_max_wire_length(&ctx, &mut lengths).map_err(|e| e.message().to_string())?;
                    if max_wire_length > 0.0 {
                        if max_wire_length < min_delay {
                            lines.push(json!({ "code": "RSZ-0065", "severity": "warning", "message": format!("max wire length less than {:.0}u increases wire delays.", min_delay / 1e-6) }));
                        }
                    } else {
                        max_wire_length = min_delay;
                        lines.push(json!({ "code": "RSZ-0058", "severity": "info", "message": format!("Using max wire length {:.0}um.", max_wire_length / 1e-6) }));
                    }
                }
                let constant_values = crate::env::constant_values_checked(&db, &liberty, &clock_sources, &constraints)?;
                let constants = crate::env::constants_by_name(constant_values);
                let info = net_info(&db, &netlist)?;
                let mut env = match &sdc {
                    Some(s) => sdc_env(s, &libs, &netlist)?,
                    None => vyges_sta::graph::SdcEnv::default(),
                };
                env.constants = constants.clone().into();
                let dbu = db.tech_get_db_units_per_micron();
                let core = (db.block_get_core_area_x_min(), db.block_get_core_area_y_min(), db.block_get_core_area_x_max(), db.block_get_core_area_y_max());
                let core = (core != (0, 0, 0, 0)).then_some(core);
                let estimating = !no_signal_cap(&db, &rc);
                let port_caps = env.port_pin_cap.clone();
                let limits_of_block = sizing_limits(&db)?;
                // dbNetwork::id(pin) — an instance terminal's odb id << 1, a port's << 1 | 1 — is
                // the order of the clock network's `PinSet`.
                let mut ids: HashMap<String, u64> = HashMap::new();
                for (inst, master) in netlist.insts.iter().map(|i| &**i) {
                    for t in mpins.get(master).into_iter().flatten() {
                        if let Ok(id) = db.iterm_id(inst, t) {
                            ids.insert(format!("{inst}/{t}"), u64::from(id) << 1);
                        }
                    }
                }
                for b in db.block_get_b_terms() {
                    if let Ok(id) = db.bterm_id(&b) {
                        ids.insert(b, (u64::from(id) << 1) | 1);
                    }
                }
                let sdc_pins = sdc.as_ref().map(sdc_cap_pins).unwrap_or_default();
                let mut design = CliDesign { constants: constants.clone(), constraints: constraints.clone(), alpha: routing_alpha, estimating, core, port_caps, propagated: clock_propagated, sdc_pins, ..CliDesign::new(&mut db, &rc, &liberty, &libs, &clock_sources, netlist, parasitics, info) };
                let inputs = Inputs { libs: &libs, masters: &m, dont_use: &dont_use, limits, clock_sources: &clock_sources, dbu, wire_rc, sdc: env, master_pins: mpins, sizing_limits: limits_of_block, clock_pattern: Default::default() };
                let order = |p: &str| ids.get(p).copied().unwrap_or(u64::MAX);
                let r = repair_design::repair_clk_nets(&inputs, &mut design, &clk_buffers, &clocks, &order, max_wire_length, &mut trace);
                if estimated {
                    carried = Some(std::mem::take(&mut design.parasitics));
                }
                match r {
                    Ok(o) => {
                        lines.extend(o.clk_summary().into_iter().map(|(code, text)| json!({ "code": code, "severity": "info", "message": text })));
                        clock_runs.push(json!({ "lines": lines, "max_wire_length_um": max_wire_length / 1e-6, "nets_checked": o.nets_checked, "nets_repaired": o.nets_repaired, "inserted_buffers": o.inserted_buffers, "length_violations": o.length_violations }));
                    }
                    Err(Stop::Refused { msg, .. }) => return Err(format!("{msg} (not modelled)")),
                    Err(Stop::Error { code, msg }) => {
                        lines.push(json!({ "code": code, "severity": "error", "message": msg }));
                        clock_runs.push(json!({ "lines": lines, "error": code }));
                        break;
                    }
                }
            }
            // `GlobalRouter::initClockNets` (global placement's routability mode, when its router is
            // set up): with a library read, every net the clocks reach (`dbSta::findClkNets`) becomes
            // a CLOCK net IN the database, so the type is there for whatever runs next. A virtual
            // clock has no source pins and reaches none.
            "init_clock_nets" => {
                let sources: Vec<String> = sdc.as_ref().map(|s| s.clocks.iter().filter(|c| !c.is_virtual()).flat_map(|c| c.sources.iter().cloned()).collect()).unwrap_or_default();
                let mut nets = BTreeSet::new();
                if libs.default_library().is_some() && !sources.is_empty() {
                    nets = vyges_est::clk_network::find_clk_nets(&db, &liberty, &sources).map_err(|e| e.to_string())?;
                }
                for n in &nets {
                    db.net_set_sig_type(n, "CLOCK").map_err(|e| e.to_string())?;
                }
                clock_nets_report = Some(json!(nets.len()));
            }
            // `Resizer::resizeSlackPreamble` (global placement's timing-driven mode, at its start):
            // `findMaxWireLength1(issue_error = true)` — a warning per corner whose wire signal
            // resistance is not positive, the error when none is left.
            // `ClockBase::executeVirtualCts` (global placement's `-virtual_cts`, at a reweight): per
            // clock (finite positive period, a source), its register clock pins at their placed
            // instances' origins, each without a user latency given the tree's latency. Reported
            // for the next job of the reweight to carry; nothing is set here.
            "virtual_cts" => {
                let fraction: f32 = args.first().ok_or("virtual_cts needs the skew fraction")?.parse().map_err(|_| "virtual_cts: the skew fraction is not a number".to_string())?;
                let mut out = Vec::new();
                let mut clock_count = 0;
                if let Some(s) = sdc.as_ref() {
                    let lib0 = libs.default_library().ok_or("virtual_cts before any liberty library")?;
                    let ssdc = search_sdc_on(s, &vyges_grt::timer::netlist(&db), lib0.time_scale, propagated || sdc_propagated, false)?;
                    clock_count = ssdc.clocks.len();
                    if clock_count > 0 {
                        let netlist = vyges_grt::timer::netlist(&db);
                        let mpins = master_pins(&db)?;
                        let mut env = sdc_env(s, &libs, &netlist)?;
                        env.constants = crate::env::sim_constants_sdc(&db, &liberty, Some(s))?.into();
                        let g = repair_design::timer_graph(&libs, 0, &netlist, &env, &mpins).map_err(|e| e.message().to_string())?;
                        let info = net_info(&db, &netlist)?;
                        for c in &ssdc.clocks {
                            if c.period <= 0.0 || c.period.is_infinite() || c.source.is_empty() {
                                continue;
                            }
                            let mut sinks: Vec<(String, (i32, i32))> = Vec::new();
                            for p in crate::virtual_cts::register_clk_pins(&g, &c.source, &info.pin_id) {
                                let Some((inst, _)) = p.rsplit_once('/') else { continue };
                                if is_placed(&db.inst_get_placement_status(inst)) {
                                    sinks.push((p.clone(), db.inst_location(inst)));
                                }
                            }
                            let locs: Vec<(i32, i32)> = sinks.iter().map(|x| x.1).collect();
                            let Some(l) = crate::virtual_cts::latencies(&locs, fraction, c.period) else { continue };
                            for (i, (p, _)) in sinks.iter().enumerate() {
                                // `hasUserClockLatency`: any transition and min/max set on the pin
                                if (0..2).any(|rf| (0..2).any(|mm| c.pin_latency(p, rf, mm).is_some())) {
                                    continue;
                                }
                                out.push(json!({ "clock": c.name, "pin": p, "delay": l[i] }));
                            }
                        }
                    }
                }
                virtual_cts_report = Some(json!({ "clocks": clock_count, "latencies": out }));
            }
            "resize_slack_preamble" => {
                let mut sorted = rc.clone();
                sorted.sort_clk_and_signal_layers();
                let mut warnings = Vec::new();
                let mut any = false;
                for k in 0..libs.scene_count() {
                    let v = sorted.resolved(&db.tech_get_name(), k);
                    if (v[0] + v[1]) / 2.0 <= 0.0 {
                        warnings.push(json!({ "code": "RSZ-0088", "message": format!("Corner: {} has no wire signal resistance value.", libs.scene_name(k)) }));
                    } else {
                        any = true;
                    }
                }
                let error = (!any).then(|| json!({ "code": "RSZ-0089", "message": "Could not find a resistance value for any corner. Cannot evaluate max wire length for buffer. Check over your `set_wire_rc` configuration" }));
                // Not the reference's (it times what it is given): the constraints every later
                // reweight searches, read now, so a form the search does not model refuses at
                // the placer's first timing-driven pass, not at its first reweight.
                if error.is_none() {
                    if let Some(s) = sdc.as_ref() {
                        search_constraints_modelled(s, &db, &libs, propagated || sdc_propagated, &virtual_latencies)?;
                    }
                }
                slack_preamble = Some(json!({ "warnings": warnings, "error": error }));
            }
            "repair_timing" | "fully_rebuffer" | "resize_slacks" => {
                use crate::repair_timing as rt;
                // `rsz::fully_rebuffer <pin | NULL>`: `resizeSlackPreamble` (the setup preamble's
                // buffers, target loads, fast buffers) and the rebuffer characterization, then the
                // rebuffering — no repair preamble lines, every driver whatever the slacks.
                let fr: Option<String> = match cmd {
                    "fully_rebuffer" => Some(args.iter().find(|a| !a.starts_with("-vyges")).cloned().unwrap_or_else(|| "NULL".into())),
                    // `findResizeSlacks1`'s net slacks, on the resizer's setup context
                    "resize_slacks" => Some(String::new()),
                    _ => None,
                };
                // `set_opt_config -rebuffer_size_driver` (upstream acd46b9bf5): fullyRebuffer sizes
                // each driver together with its buffer tree — not modelled.
                if cmd == "fully_rebuffer" && db.block_bool_property("rebuffer_size_driver").map_err(|e| e.to_string())? == Some(true) {
                    return Err("fully_rebuffer with set_opt_config -rebuffer_size_driver (drivers sized with their buffer trees): not modelled".into());
                }
                let mut a = if fr.is_some() { rt::Args::parse(&["-setup".to_string(), "-sequence".to_string(), "buffer".to_string()])? } else { rt::Args::parse(&args)? };
                a.sta_levels = sta_levels.clone();
                // The hold part of a command with both parts: the Tcl's once-per-command lines
                // were the setup part's; `rsz::repair_hold` takes no phases.
                let hold_part = is_hold_part(&args);
                // Its setup part starts the command's trace, which the hold part extends.
                if let Some(path) = job["timing_trace"].as_str().filter(|_| args.windows(2).any(|w| w[0] == "-vyges_part" && w[1] == "setup")) {
                    std::fs::write(path, "").map_err(|e| format!("{path}: {e}"))?;
                }
                // `-path_group` (`rsz::resolve_path_group`, before anything else of the command):
                // a built-in name is its group; a name the SDC defines is a user group (OpenROAD
                // #12376, admitted below, once the constraints are read); any other warns and
                // restricts nothing.
                let requested_group = a.path_group.clone();
                let (path_group, path_group_lines) = rt::resolve_path_group(a.path_group.as_deref());
                let mut path_group: Option<&str> = path_group;
                if !hold_part {
                    timing_runs.prefix = rt::libraries_warning(&a).into_iter().chain(path_group_lines).collect();
                    // `-recover_power` with `-repair_power` (RSZ-3273) ends the command; a
                    // `-vt_budget` without `-repair_power` warns (RSZ-3274), OpenROAD #12180.
                    match rt::repair_power_arg_lines(&a) {
                        Ok(lines) => timing_runs.prefix.extend(lines),
                        Err((code, line)) => {
                            timing_runs.push(json!({ "lines": [line], "endpoints": 0, "violating_endpoints": 0, "resized": 0, "removed": 0, "inserted": 0, "error": code }));
                            break;
                        }
                    }
                }
                if a.repair_power {
                    // `rsz::parse_vt_budget` (OpenROAD #12180): its warnings, or its error ending
                    // the command.
                    if let Some(v) = a.vt_budget.as_deref() {
                        if v.contains('/') {
                            return Err("repair_timing -vt_budget with a library-qualified cell pattern: not modelled".into());
                        }
                        match crate::repair_power::parse_vt_budget(v, &|p| lib_cells_matching(&libs.libs, p)) {
                            Ok((_, lines)) => timing_runs.prefix.extend(lines),
                            Err((code, lines)) => {
                                timing_runs.push(json!({ "lines": lines, "endpoints": 0, "violating_endpoints": 0, "resized": 0, "removed": 0, "inserted": 0, "error": code }));
                                break;
                            }
                        }
                    }
                    return Err("repair_timing -repair_power (repair_power, PowerParallelEvalPolicy): not modelled".into());
                }
                // `-recover_power` dispatches to `rsz::recover_power` in place of setup and hold:
                // -phases, -sequence and the setup flags never reach it.
                let recover = a.recover_power;
                if recover && a.match_cell_footprint {
                    return Err("repair_timing -recover_power -match_cell_footprint: not modelled".into());
                }
                if recover && gr_estimated {
                    return Err("repair_timing -recover_power on global-route parasitics (initMacrosAndGrid, legalCellPos in replaceCell): not modelled".into());
                }
                // `-phases`: LEGACY alone is the default pipeline without LAST_GASP; another policy
                // after the shared preamble is refused there; an empty list or an unknown first
                // phase is the reference's error, before any line.
                let plan = a.phases.as_deref().filter(|_| !recover && !hold_part).map(rt::phase_plan);
                match &plan {
                    Some(rt::PhasePlan::Error { code, line }) if a.setup => {
                        timing_runs.push(json!({ "lines": [line], "endpoints": 0, "violating_endpoints": 0, "resized": 0, "removed": 0, "inserted": 0, "error": code }));
                        break;
                    }
                    Some(rt::PhasePlan::Other) => return Err("repair_timing -phases: GLOBAL_SIZING or PARALLEL_EVAL with other phases: not modelled".into()),
                    Some(rt::PhasePlan::GlobalSizing) if !a.setup => return Err("repair_timing -phases GLOBAL_SIZING without -setup: not modelled".into()),
                    Some(rt::PhasePlan::ParallelEval) if !a.setup => return Err("repair_timing -phases PARALLEL_EVAL without -setup: not modelled".into()),
                    _ => {}
                }
                // No estimate (`ParasiticsSrc::kNone`): the nets have no parasitics, before or after
                // an edit, and `makeBufferedNet` has none to build from. Modelled for the sizing
                // moves alone, whose estimates read no buffered net.
                let no_estimate = !estimated && !gr_estimated;
                if no_estimate && !rt::moves_read_no_buffered_net(&a, plan.is_some(), recover) {
                    return Err("repair_timing without estimate_parasitics -placement: not modelled".into());
                }
                // `est::check_parasitics`, last of the Tcl's checks before the repair.
                if no_estimate && !hold_part {
                    timing_runs.prefix.push(rt::NO_ESTIMATE_WARNING.to_string());
                }
                let m = masters(&db)?;
                // VT categories (IMPLANT obstructions) are read where the reference reads them: the
                // buffer list, the hold buffer's VT, VtSwapMove, CRIT_VT_SWAP.
                let lib0 = libs.default_library().ok_or("repair_timing before any liberty library")?;
                let time_scale = lib0.time_scale;
                let s = sdc.as_ref().ok_or("repair_timing without constraints: not modelled")?;
                let netlist = vyges_grt::timer::netlist(&db);
                let constraints = crate::env::sdc_constraints(s, &db)?;
                let clock_sources: Vec<String> = s.clocks.iter().filter(|c| !c.is_virtual()).flat_map(|c| c.sources.iter().cloned()).collect();
                let constant_values = crate::env::constant_values_checked(&db, &liberty, &clock_sources, &constraints)?;
                // `isSkipPin`'s clock nets and constants for the nets the rebuffering estimates, from the
                // simulation just made (nothing edits the design before it).
                let held = match &fr {
                    Some(_) if cmd == "fully_rebuffer" && estimated => {
                        let timing = vyges_est::placement::Timing { liberty: Some(&liberty), clock_sources: clock_sources.clone(), propagated: propagated || sdc_propagated };
                        Some(vyges_est::placement::skips_with_constants(&db, &timing, &constant_values)?)
                    }
                    _ => None,
                };
                let constants = crate::env::constants_by_name(constant_values);
                crate::stage("rt:constants");
                let parasitics = match carried.take() {
                    Some(p) => {
                        // A check: the state handed on against every net estimated on the design as it is.
                        if estimated && std::env::var_os("VYGES_RSZ_CHECK_CARRIED").is_some() {
                            let mut est_rc = estimate_rc.clone().expect("estimated");
                            est_rc.sort_clk_and_signal_layers();
                            let caps = port_caps_at(estimate_sdc.as_deref(), sdc.as_ref(), &libs, &netlist)?;
                            let fresh = crate::env::estimate_state_scenes(&db, None, &netlist, &est_rc, &liberty, &clock_sources, &crate::env::est_clocks(sdc.as_ref(), estimate_propagated), estimate_alpha, libs.scene_count(), &caps, None, &constraints)?;
                            p.report_against(&fresh);
                        }
                        p
                    }
                    None if gr_estimated => {
                        // `estimateGlobalRouteRC`: one scene (checked at global_route).
                        let caps = port_caps_at(None, sdc.as_ref(), &libs, &netlist)?;
                        let res = groute.as_ref().expect("estimated from routes");
                        let map: HashMap<String, NetParasitics> = res
                            .routed_parasitics
                            .iter()
                            .map(|(net, n)| {
                                let mut p = vyges_grt::timer::timer_network(net, n);
                                p.port_pin_caps = Some(crate::env::net_port_caps(&caps, &p.node_names));
                                (net.clone(), p)
                            })
                            .collect();
                        // A diagnostic: each net's network as built (`<net> <total ground cap F> <nodes>
                        // <resistors>`), against the reference's `report_net` wire capacitance.
                        if let Ok(path) = std::env::var("VYGES_RSZ_PAR_DUMP") {
                            let mut nets: Vec<_> = map.iter().collect();
                            nets.sort_by(|a, b| a.0.cmp(b.0));
                            let text: String = nets.iter().map(|(n, p)| format!("{n} {:e} {} {}\n", p.network.node_caps.iter().map(|&c| f64::from(c)).sum::<f64>(), p.network.node_caps.len(), p.network.resistors.len())).collect();
                            std::fs::write(&path, text).map_err(|e| format!("{path}: {e}"))?;
                        }
                        vec![map].into()
                    }
                    None if no_estimate => vec![HashMap::new(); libs.scene_count()].into(),
                    None => {
                        let mut est_rc = estimate_rc.clone().expect("estimated");
                        est_rc.sort_clk_and_signal_layers();
                        let caps = port_caps_at(estimate_sdc.as_deref(), sdc.as_ref(), &libs, &netlist)?;
                        crate::env::estimate_state_scenes(&db, estimate_db.as_deref(), &netlist, &est_rc, &liberty, &clock_sources, &crate::env::est_clocks(sdc.as_ref(), estimate_propagated), estimate_alpha, libs.scene_count(), &caps, None, &constraints)?
                    }
                };
                crate::stage("rt:parasitics");
                // `set_timing_derate` (no objects) onto the graph, as the timer's own reader puts
                // it (`constraints_with`); the search's constraints are read without it.
                let derates = vyges_sta::load::timing_derates(&s.derates)?;
                let underated;
                let s = if derates.is_some() {
                    let mut c = s.clone();
                    c.derates.clear();
                    (c.late_derate, c.early_derate) = (None, None);
                    underated = c;
                    &underated
                } else {
                    s
                };
                let mut env = sdc_env(s, &libs, &netlist)?;
                env.constants = constants.clone().into();
                env.derates = derates;
                // `-skip_crpr` (Resizer.tcl `repair_timing`): `sta::set_crpr_enabled 0` for the
                // repair; the timer's next command starts from the entry setting again.
                env.crpr_disabled = a.skip_crpr;
                let mpins = master_pins(&db)?;
                let mut g = repair_design::timer_graph(&libs, 0, &netlist, &env, &mpins).map_err(|e| e.message().to_string())?;
                let clock_propagated = propagated || sdc_propagated;
                let clocks = crate::timing::clock_pins(&g, &clock_sources);
                // An ideal clock's network (`ClkNetwork::isIdealClock`, per clock — est 8e440c9's
                // rule as the search resolves it): its registers read the ideal clock slew
                // (`idealClkSlew`: its `set_clock_transition`, else 0).
                let ideal_sources = crate::env::est_clocks(Some(s), clock_propagated).ideal_sources();
                if !ideal_sources.is_empty() {
                    crate::timing::set_ideal_clock(&mut g, &ideal_sources);
                }
                // The rebuffering and the net slacks alone print nothing of the design's timing before
                // them (no endpoints, no row 0), and their own timer times it: once, as the
                // reference's one timer does. The two dumps below still ask for it.
                let timed_first = fr.is_none() || std::env::var_os("VYGES_RSZ_DCALC_TRACE").is_some() || std::env::var_os("VYGES_RSZ_TIMING_DUMP").is_some();
                // A diagnostic: the delay calculation's trace at the repair's start
                // (`VYGES_RSZ_DCALC_TRACE=<file>`: each gate call and load), as the repair_design
                // job's `dcalc_trace` writes it.
                if let Ok(path) = std::env::var("VYGES_RSZ_DCALC_TRACE") {
                    let mut lines = Vec::new();
                    g.find_delays(parasitics.scene(0), Some(&mut lines))?;
                    std::fs::write(&path, lines.join("\n") + "\n").map_err(|e| format!("{path}: {e}"))?;
                } else if timed_first {
                    g.find_delays(parasitics.scene(0), None)?;
                }
                // The repair searches the constraints the timer reports on (one `Sta` per run):
                // the mode's reading — both clock uncertainties, clock groups, false, multicycle
                // and group paths in creation order (`vyges_sta::scenes::mode_search_sdc`).
                // `-from [all_registers]` in an exception, as the reference's write_sdc may write
                // it: the register clock pins, over the link libraries (`vyges_sta::load::registers_expanded`).
                let mut expanded = s.clone();
                vyges_sta::load::registers_expanded(&mut expanded, &netlist, &libs.libs);
                let mut ssdc = vyges_sta::scenes::mode_search_sdc(&expanded, &netlist, time_scale, clock_propagated)?;
                crate::env::add_virtual_latencies(&mut ssdc, &virtual_latencies)?;
                // The groups earlier commands made stay in the constraints (`makeGroupPath` on the
                // command SDC), after the file's own.
                ssdc.path_delays.extend(made_groups.iter().cloned());
                order_groups_by_creation(&mut ssdc.path_delays, &group_order);
                // `resolvePathGroupName`: a known group the constraints do not name
                // (`isPathGroupName`: no group path, nor clock, of the name) is made.
                // OpenROAD #12376: a name the SDC defines (`isPathGroupName`) that is no built-in
                // group is a user group (`PathGroupType::kUser`), whose paths the timer decides:
                // the repair is restricted to it (CRIT_VT_SWAP walks its worst paths), and no
                // RSZ-0227 is printed.
                if let Some(name) = requested_group.as_deref().filter(|_| path_group.is_none()) {
                    if rt::is_sdc_user_group(name, &ssdc.path_delays.iter().filter_map(|pd| pd.group.as_deref()).chain(ssdc.clocks.iter().map(|c| c.name.as_str())).collect::<Vec<_>>()) {
                        path_group = Some(name);
                        // `resolvePathGroupName` returns it before its RSZ-0227
                        timing_runs.prefix.retain(|l| !l.starts_with("[WARNING RSZ-0227]"));
                    }
                }
                if let Some(name) = path_group {
                    let named = ssdc.path_delays.iter().any(|pd| pd.group.as_deref() == Some(name)) || ssdc.clocks.iter().any(|c| c.name == name);
                    if !named {
                        if let Some((pd, line)) = crate::path_group::make_path_group(&g, &netlist, name, &clock_sources) {
                            // A diagnostic: the group's sides (`VYGES_RSZ_GROUP_DUMP=<file>`: `from`
                            // and `to` lines, a pin each, sorted), against the reference's write_sdc.
                            if let Ok(path) = std::env::var("VYGES_RSZ_GROUP_DUMP") {
                                let mut out: Vec<String> = pd.from_pins.iter().map(|p| format!("from {p}")).chain(pd.to_pins.iter().map(|p| format!("to {p}"))).collect();
                                out.sort();
                                std::fs::write(&path, out.join("\n") + "\n").map_err(|e| format!("{path}: {e}"))?;
                            }
                            ssdc.path_delays.push(pd.clone());
                            made_groups.push(pd);
                            timing_runs.prefix.push(line);
                        }
                    }
                }
                let mut search = vyges_sta::search::Search::in_graph_order(&g, &ssdc);
                search.constraints_modelled()?;
                if timed_first {
                    search.find_arrivals()?;
                    search.find_requireds()?;
                }
                // A diagnostic: every vertex's paths' arrivals, requireds and slews (seconds),
                // to set against the reference's `report_checks -fields {slew}` along a path.
                if let Ok(path) = std::env::var("VYGES_RSZ_TIMING_DUMP") {
                    let mut out = String::new();
                    for (v, _) in g.vertices.iter().enumerate() {
                        for p in &search.paths[v] {
                            out.push_str(&format!("{} mm={} rf={} clk={} edge={:?} states={} arr={:e} req={:e} slew={:e}\n", g.vname(v), p.tag.mm, p.tag.rf, p.tag.is_clock, p.tag.clk_edge, p.tag.states.0, p.arrival, p.required, g.slew[v][p.tag.rf][p.tag.mm]));
                        }
                    }
                    std::fs::write(&path, out).map_err(|e| format!("{path}: {e}"))?;
                }
                let (ends, starts) = if timed_first { rt::timing_points(&g, &search, &libs, &clocks)? } else { Default::default() };
                // Several corners: every scene timed on its own libraries and parasitics, each
                // point's slack the least over the scenes (`Sta::slack` over every path).
                let (ends, starts) = if timed_first && libs.scene_count() > 1 {
                    let mut per_scene = Vec::new();
                    for k in 0..libs.scene_count().min(parasitics.len()) {
                        let par = parasitics.scene(k);
                        let mut gk = repair_design::timer_graph(&libs, k, &netlist, &env, &mpins).map_err(|e| e.message().to_string())?;
                        let ck = crate::timing::clock_pins(&gk, &clock_sources);
                        if !ideal_sources.is_empty() {
                            crate::timing::set_ideal_clock(&mut gk, &ideal_sources);
                        }
                        gk.find_delays(par, None)?;
                        let mut sk = vyges_sta::search::Search::in_graph_order(&gk, &ssdc);
                        sk.find_arrivals()?;
                        sk.find_requireds()?;
                        per_scene.push(rt::timing_points(&gk, &sk, &libs, &ck)?);
                    }
                    (rt::least_over_scenes(per_scene.iter().map(|(e, _)| e.as_slice()).collect())?, rt::least_over_scenes(per_scene.iter().map(|(_, s)| s.as_slice()).collect())?)
                } else {
                    (ends, starts)
                };
                // `-hold` alone: `Resizer::repairHold` over the endpoints' min and max slacks (its
                // preamble excludes clock buffers too since OpenROAD #12360).
                let hold_only = !a.setup;
                let margin = vyges_sta::sdc::user_to_sta(a.setup_margin, time_scale);
                // Under a group (`restrictedToPathGroup`): the group's path ends in place of the
                // endpoints (`collectViolatingEndpoints` -> `refreshGroupSlacks`).
                let group_ends = match path_group {
                    Some(_) if recover || fr.is_some() => return Err("repair_timing -path_group with -recover_power: not modelled".into()),
                    Some(_) if libs.scene_count() > 1 => return Err("repair_timing -path_group over several corners: not modelled".into()),
                    Some(name) => Some(crate::path_group::group_ends(&g, &search, name)),
                    None => None,
                };
                let violating = rt::collect_violating(group_ends.as_deref().unwrap_or(&ends), margin);
                let violating_starts = rt::collect_violating(&starts, margin);
                // `hasVtSwapCells`: more than one VT category among the buffers (`getBufferList` in
                // the preamble, clock buffers always excluded since OpenROAD #12360).
                // OpenROAD #12236: the sequence counts the dont_use VTs too (VT swap moves their
                // instances to a usable VT).
                let (vt_category_count, vt_count_with_dont_use) = {
                    let du = dont_use_state.clone();
                    let l = crate::preamble::get_buffer_list(&libs, &m, &du, true).map_err(|e| format!("{}: {}", e.code(), e.message()))?;
                    (l.sorted_vt.len(), l.vt_count_with_dont_use)
                };
                let seq = if recover { Vec::new() } else { rt::move_sequence(&a, vt_count_with_dont_use > 1) };
                // `GlobalSizingPolicy` and `SetupParallelEvalPolicy` have no preamble (no
                // `SetupLegacyBase::start`): their lines start with their own.
                let measured = matches!(plan, Some(rt::PhasePlan::GlobalSizing | rt::PhasePlan::ParallelEval));
                let mut lines = if recover || measured || fr.is_some() { Vec::new() } else { rt::preamble(&seq, violating.len(), a.repair_tns_end_percent, a.phases.as_deref()) };
                // RSZ-0225: logged before `repair_setup` runs (its RSZ-0100 first line).
                if a.skip_crpr && a.setup && !recover {
                    lines.insert(0, "[INFO RSZ-0225] CRPR disabled during setup repair.".to_string());
                }
                // RSZ-3244: the Tcl's argument check, before RSZ-0225.
                if let Some(w) = rt::effort_warning(&a).filter(|_| a.setup) {
                    lines.insert(0, w);
                }
                // Under a group: GLOBAL_SIZING and the startpoint metrics are not modelled.
                if group_ends.is_some() && (matches!(plan, Some(rt::PhasePlan::GlobalSizing)) || matches!(plan, Some(rt::PhasePlan::LegacyPreamble { startpoints: true }))) {
                    return Err("repair_timing -path_group with GLOBAL_SIZING or the startpoint metrics: not modelled".into());
                }
                // The moves modelled, over one corner or several (each reads the scenes the
                // reference's does: see the moves), LEGACY and LAST_GASP.
                let startpoint_rows = matches!(plan, Some(rt::PhasePlan::LegacyPreamble { startpoints: true }));
                let unmodelled = if matches!(plan, Some(rt::PhasePlan::LegacyPreamble { .. })) && !a.phases.as_deref().is_some_and(rt::phases_modelled) {
                    Some(format!("repair_timing -phases {}: not modelled", a.phases.as_deref().unwrap_or_default()))
                } else if let Some(m) = seq.iter().find(|m| !matches!(m, rt::Move::SizeUp | rt::Move::SizeDownFanout | rt::Move::Unbuffer | rt::Move::SwapPins | rt::Move::Buffer | rt::Move::Clone | rt::Move::SplitLoad | rt::Move::SizeUpMatch | rt::Move::VtSwap | rt::Move::Reroute | rt::Move::BufferToInverters)) {
                    Some(format!("repair_timing: {} is not modelled", m.name()))
                } else if a.match_cell_footprint {
                    Some("repair_timing -match_cell_footprint: not modelled".into())
                } else {
                    None
                };
                // Nothing to repair: the preamble alone — but a policy with none still runs (its
                // `iterate` finds the design clean; the final report prints).
                if !recover && !hold_only && !measured && violating.is_empty() && fr.is_none() {
                    timing_runs.push(json!({ "lines": lines, "endpoints": ends.len(), "violating_endpoints": 0 }));
                } else if let Some(why) = unmodelled.filter(|_| !hold_only && !recover) {
                    if let Some(ge) = &group_ends {
                        lines.extend(group_row0(&violating, ge, time_scale));
                    } else {
                        lines.extend(rt::row0_with(&ends, violating.len(), &starts, &violating_starts, time_scale, startpoint_rows));
                    }
                    timing_runs.push(json!({ "lines": lines, "endpoints": ends.len(), "violating_endpoints": violating.len() }));
                    timing_stop = Some(why);
                    break;
                } else {
                    // Resizer::resizePreamble: the equivalent cells, the buffers, the target slews.
                    let dont_use = dont_use_state.clone();
                    let equiv = crate::sizing::make_equiv_cells(&libs);
                    let db_hierarchy = db.has_hierarchy();
                    let site_heights: BTreeMap<String, i32> = m.values().map(|mm| mm.site.clone()).filter(|s| !s.is_empty()).map(|s| (s.clone(), db.site_get_height(&s))).collect();
                    let db_dbu = db.tech_get_db_units_per_micron();
                    let buffers = crate::preamble::find_buffers(&libs, &m, &dont_use, true).map_err(|e| format!("{}: {}", e.code(), e.message()))?;
                    let (tgt_slews, tgt_scene, target_loads) = crate::preamble::find_target_loads(&libs, &buffers.cells, &dont_use);
                    let sizing = crate::sizing::Sizing { libs: &libs, masters: &m, dont_use: &dont_use, equiv: &equiv, target_loads: &target_loads, tgt_slews, tgt_scene, limits: sizing_limits(&db)?, swappable_cache: Default::default(), clock_pattern: Default::default() };
                    let limits = Limits {
                        design_max_transition: s.max_transition.map(|v| user_time_to_sta(v, time_scale)),
                        design_max_fanout: s.max_fanout.map(|v| v as f32),
                        design_max_capacitance: s.max_capacitance.map(|v| crate::timing::user_cap_to_sta(v, lib0.cap_scale)),
                        port_max_capacitance: sdc_port_cap_limits(s, lib0.cap_scale),
                        clock_slew_limits: sdc_clock_slew_limits(s, time_scale)?,
                    };
                    let wire_rc = {
                        rc.sort_clk_and_signal_layers();
                        let v = rc.resolved(&db.tech_get_name(), 0);
                        crate::buffered_net::WireRc { h_res: v[0], v_res: v[1], h_cap: v[2], v_cap: v[3] }
                    };
                    let slew_shape_factor = crate::preamble::compute_slew_shape_factor(lib0).map_err(|e| format!("{}: {}", e.code(), e.message()))?;
                    // Global-route parasitics: the per-layer RC a layered wire reads in buffering.
                    let gr_layers = gr_estimated.then(|| std::sync::Arc::new(gr_layer_rc(&db, &rc)));
                    // The reference's pin addresses, when the gate supplies them (debug order only).
                    let pin_addr = match job["pin_address"].as_str() {
                        Some(path) => Some(crate::unbuffer::PinAddr::parse(&read_text(path)?)?),
                        None => None,
                    };
                    // Rebuffer::init / initOnCorner, when the sequence has BufferMove; the fast
                    // buffers (`resizePreamble` → `findFastBuffers`) SizeDownFanout reads.
                    let rb_sizes_store;
                    let rb_ctx_store;
                    let mut fast_buffers: Vec<String> = Vec::new();
                    let size_down = finds_fast_buffers(&seq, plan.as_ref());
                    let rb_ctx = if !hold_only && (seq.contains(&rt::Move::Buffer) || size_down) {
                        // `corner_` is `cmdScene()`, the first corner: scene 0.
                        let base = crate::rebuffer::Ctx { libs: &libs, sizes: &[], rc: wire_rc, dbu: db.tech_get_db_units_per_micron(), slew_shape_factor, tgt_slews, time_scale, cap_scale: lib0.cap_scale, cmd: 0, tgt: tgt_scene, layers: gr_layers.clone() };
                        let lowest = libs.link_cell(&buffers.lowest).ok_or("no lowest-drive buffer")?;
                        let r_max = lowest.buffer_ports().map_or(0.0, |(_, o)| lowest.drive_resistance(&o.name));
                        // `findSlewLimit(port, corner_)` / `maxInputSlew(port, corner_)`: the scene
                        // port and its library (the library default for an input is the link's).
                        let slew_limit = |c: &vyges_sta::liberty::Cell, port: &str| {
                            let lib = libs.scene_library(0, &c.name).unwrap_or(lib0);
                            let p = libs.scene_cell(0, &c.name).unwrap_or(c).port(port);
                            crate::timing::find_slew_limit(lib, p.map_or(vyges_sta::liberty::Direction::Output, |p| p.direction), p.and_then(|p| p.max_transition), &limits)
                        };
                        let max_input_slew = |c: &vyges_sta::liberty::Cell, port: &str| {
                            let link_lib = libs.link_library(&c.name).unwrap_or(lib0);
                            let lib = libs.scene_library(0, &c.name).unwrap_or(lib0);
                            let p = libs.scene_cell(0, &c.name).unwrap_or(c).port(port);
                            crate::timing::max_input_slew_at(link_lib, lib, p.map_or(vyges_sta::liberty::Direction::Input, |p| p.direction), p.and_then(|p| p.max_transition), &limits)
                        };
                        let max_load = |c: &vyges_sta::liberty::Cell| crate::timing::max_load(c, &limits);
                        let ci = crate::rebuffer::CharInputs { ctx: &base, r_max, slew_limit: &slew_limit, max_input_slew: &max_input_slew, max_load: &max_load };
                        if size_down {
                            fast_buffers = crate::rebuffer::find_fast_buffers(&ci, &buffers.cells);
                        }
                        if seq.contains(&rt::Move::Buffer) {
                            rb_sizes_store = match crate::rebuffer::characterize(&ci, &buffers.cells) {
                                Ok(s) => s,
                                Err(e) => {
                                    // no progress table in a rebuffering alone
                                    if fr.is_none() {
                                        lines.extend(match &group_ends { Some(ge) => group_row0(&violating, ge, time_scale), None => rt::row0(&ends, violating.len(), &starts, &violating_starts, time_scale) });
                                    }
                                    timing_runs.push(json!({ "lines": lines, "endpoints": ends.len(), "violating_endpoints": violating.len() }));
                                    timing_stop = Some(format!("{e} (not modelled)"));
                                    break;
                                }
                            };
                            rb_ctx_store = crate::rebuffer::Ctx { sizes: &rb_sizes_store, ..base };
                            Some(&rb_ctx_store)
                        } else {
                            None
                        }
                    } else {
                        None
                    };
                    let ctx = crate::repair_setup::Ctx {
                        path_group,
                        libs: &libs,
                        sizing: &sizing,
                        env: &env,
                        master_pins: &mpins,
                        ssdc: &ssdc,
                        clock_sources: &clock_sources,
                        generated_clocks: sdc.as_ref().is_some_and(|s| s.clocks.iter().any(|c| c.generated.is_some())),
                        ideal_clock: !ideal_sources.is_empty(),
                        ideal_sources: &ideal_sources,
                        margin,
                        time_scale,
                        sequence: &seq,
                        limits: &limits,
                        dbu: db.tech_get_db_units_per_micron(),
                        wire_rc,
                        slew_shape_factor,
                        debug: &debug_levels,
                        rebuffer: rb_ctx,
                        lowest_buffer: &buffers.lowest,
                        fast_buffers: &fast_buffers,
                        vt_category_count,
                        vt_count_with_dont_use,
                        pin_addr: pin_addr.as_ref(),
                        hierarchy: db_hierarchy,
                        policy: crate::repair_setup::PolicyConfig::default(),
                        gs: global_sizing_config(&db)?,
                    };
                    drop(search);
                    drop(g);
                    crate::stage("rt:graph_and_preamble");
                    let info = net_info(&db, &netlist)?;
                    crate::stage("rt:net_info");
                    // Global-route parasitics are estimated whatever the wire RC says; with no
                    // estimate at all an edited net stays without parasitics.
                    let estimating = gr_estimated || (!no_estimate && !no_signal_cap(&db, &rc));
                    // `IncrementalParasiticsGuard` on a global-route source: the router alive over
                    // the repair (`IncrementalGRoute`), from the state `global_route` left.
                    let gr = match (gr_estimated, groute.as_ref(), groute_opts.as_ref()) {
                        (true, Some(r), Some(o)) => {
                            // `initMacrosAndGrid`: `importDb`, `initGrid`, `setFixedGridCells`.
                            let grid = vyges_dpl::grid::Grid::build(&db)?;
                            let fixed = vyges_dpl::grid::FixedCells::build(&db, &grid)?;
                            let layers = std::sync::Arc::new(gr_layer_rc(&db, &rc));
                            Some(GrLive { after: r.after.clone(), opts: o.clone(), dirty: BTreeSet::new(), grid, fixed, layers, slacks: None })
                        }
                        _ => None,
                    };
                    rc.sort_clk_and_signal_layers();
                    let core = (db.block_get_core_area_x_min(), db.block_get_core_area_y_min(), db.block_get_core_area_x_max(), db.block_get_core_area_y_max());
                    let core = (core != (0, 0, 0, 0)).then_some(core);
                    let port_caps = env.port_pin_cap.clone();
                    let sdc_nets: BTreeSet<String> = s.env.iter().filter(|e| e.cmd == "set_load" && e.accessor == "get_nets").flat_map(|e| e.objects.iter().cloned()).collect();
                    // `shouldLegalize` without a router (OpenROAD #11872): a design with detailed routes is
                    // legalized under placement parasitics too (`initMacrosAndGrid`).
                    let legal_grid = legal_grid_without_router(&db, gr.is_some())?;
                    let mut design = CliDesign { constants: constants.clone(), constraints: constraints.clone(), alpha: routing_alpha, estimating, core, port_caps, propagated: clock_propagated, sdc_nets, sdc_pins: sdc_cap_pins(s), gr, legal_grid, ..CliDesign::new(&mut db, &rc, &liberty, &libs, &clock_sources, netlist, parasitics, info) };
                    if let Some(skips) = held {
                        design.hold_skips(skips)?;
                    }
                    crate::stage("rt:design");
                    if recover {
                        // `Resizer::recoverPower`: `resizePreamble`, then `RecoverPower::recoverPower`.
                        let max_area = match a.max_utilization.as_deref() {
                            None => 0.0,
                            Some(v) => {
                                let u: f64 = v.parse().map_err(|_| "repair_timing -max_utilization: not a number".to_string())?;
                                if !(0.0..=100.0).contains(&u) {
                                    return Err("RSZ-0004: -max_utilization must be between 0 and 100%.".into());
                                }
                                crate::repair_setup::SetupDesign::core_area(&design) * (u / 100.0)
                            }
                        };
                        let pa = crate::repair_setup::PowerArgs { percent: a.recover_power_percent as f32, verbose: a.verbose, max_area };
                        let r = crate::repair_setup::recover_power(&ctx, &mut design, &pa);
                        carried = Some(std::mem::take(&mut design.parasitics));
                        let o = match r {
                            Ok(o) => o,
                            Err(Stop::Refused { msg, .. }) => {
                                timing_stop = Some(format!("{msg} (not modelled)"));
                                break;
                            }
                            Err(Stop::Error { code, msg }) => return Err(format!("{code}: {msg}")),
                        };
                        if let Some(path) = job["timing_trace"].as_str() {
                            std::fs::write(path, o.trace.join("\n") + "\n").map_err(|e| format!("{path}: {e}"))?;
                        }
                        timing_runs.push(json!({ "lines": o.lines, "endpoints": ends.len(), "violating_endpoints": violating.len(), "resized": o.resized, "error": o.error }));
                        if o.error.is_some() {
                            break;
                        }
                        continue;
                    }
                    if hold_only {
                        let mut trace_head = Vec::new();
                        // `findFastBuffers` returns at once when `buffer_fast_sizes_` is set: the
                        // hold part's preamble finds the list its setup part's made, and prints none.
                        if !hold_part && debug_levels.get(&("RSZ".to_string(), "resizer".to_string())).is_some_and(|&l| l >= 1) {
                            // `findFastBuffers`' list (`pre-selected buffers`).
                            let base = crate::rebuffer::Ctx { libs: &libs, sizes: &[], rc: wire_rc, dbu: db_dbu, slew_shape_factor, tgt_slews, time_scale, cap_scale: lib0.cap_scale, cmd: 0, tgt: tgt_scene, layers: gr_layers.clone() };
                            let lowest = libs.link_cell(&buffers.lowest).ok_or("no lowest-drive buffer")?;
                            let r_max = lowest.buffer_ports().map_or(0.0, |(_, o)| lowest.drive_resistance(&o.name));
                            let slew_limit = |c: &vyges_sta::liberty::Cell, port: &str| {
                                let lib = libs.link_library(&c.name).unwrap_or(lib0);
                                let p = c.port(port);
                                crate::timing::find_slew_limit(lib, p.map_or(vyges_sta::liberty::Direction::Output, |p| p.direction), p.and_then(|p| p.max_transition), &limits)
                            };
                            let max_input_slew = |c: &vyges_sta::liberty::Cell, port: &str| {
                                let lib = libs.link_library(&c.name).unwrap_or(lib0);
                                let p = c.port(port);
                                crate::timing::max_input_slew_at(lib, lib, p.map_or(vyges_sta::liberty::Direction::Input, |p| p.direction), p.and_then(|p| p.max_transition), &limits)
                            };
                            let max_load = |c: &vyges_sta::liberty::Cell| crate::timing::max_load(c, &limits);
                            let ci = crate::rebuffer::CharInputs { ctx: &base, r_max, slew_limit: &slew_limit, max_input_slew: &max_input_slew, max_load: &max_load };
                            trace_head.push("[DEBUG RSZ-resizer] pre-selected buffers:".to_string());
                            for b in crate::rebuffer::find_fast_buffers(&ci, &buffers.cells) {
                                trace_head.push(format!("[DEBUG RSZ-resizer]  - {b}"));
                            }
                        }
                        let ha = crate::repair_hold::HoldArgs {
                            setup_margin: a.setup_margin * f64::from(time_scale),
                            hold_margin: a.hold_margin * f64::from(time_scale),
                            allow_setup_violations: a.allow_setup_violations,
                            max_buffer_percent: (a.max_buffer_percent / 100.0) as f32,
                            max_passes: a.max_passes,
                            max_iterations: a.max_iterations,
                            verbose: a.verbose,
                            // `parse_max_util`: 0..100 percent, as a fraction.
                            max_utilization: match a.max_utilization.as_deref() {
                                None => None,
                                Some(v) => {
                                    let u: f64 = v.parse().map_err(|_| "repair_timing -max_utilization: not a number".to_string())?;
                                    if !(0.0..=100.0).contains(&u) {
                                        return Err("RSZ-0004: -max_utilization must be between 0 and 100%.".into());
                                    }
                                    Some(u / 100.0)
                                }
                            },
                        };
                        let hctx = crate::repair_hold::HoldCtx { libs: &libs, masters: &m, site_heights: &site_heights, dont_use: &dont_use, tgt_slews, time_scale, debug: &debug_levels };
                        let r = crate::repair_setup::repair_hold(&ctx, &hctx, &mut design, &ha);
                        carried = Some(std::mem::take(&mut design.parasitics));
                        let o = match r {
                            Ok(o) => o,
                            Err(Stop::Refused { msg, .. }) => {
                                timing_stop = Some(format!("{msg} (not modelled)"));
                                break;
                            }
                            Err(Stop::Error { code, msg }) => return Err(format!("{code}: {msg}")),
                        };
                        if let Some(path) = job["timing_trace"].as_str() {
                            let all: Vec<String> = trace_head.into_iter().chain(o.trace.iter().cloned()).collect();
                            // The hold part's trace follows the setup part's: one command, one trace.
                            let mut text = if hold_part { std::fs::read_to_string(path).unwrap_or_default() } else { String::new() };
                            text.push_str(&(all.join("\n") + "\n"));
                            std::fs::write(path, text).map_err(|e| format!("{path}: {e}"))?;
                        }
                        // RSZ-0226: logged before `repair_hold` runs.
                        // RSZ-3244 (the Tcl's argument check) before it, once per command.
                        let lines: Vec<String> = rt::effort_warning(&a).filter(|_| !hold_part).into_iter().chain(a.skip_crpr.then(|| "[INFO RSZ-0226] CRPR disabled during hold repair.".to_string())).chain(o.lines).collect();
                        timing_runs.push(json!({ "hold": true, "lines": lines, "endpoints": ends.len(), "violating_endpoints": o.violating, "inserted": o.inserted, "resized": o.resized, "stopped": o.stopped, "error": o.error }));
                        if let Some(why) = o.stopped {
                            timing_stop = Some(why);
                            break;
                        }
                        // The reference's error ends the command (it throws): no later step runs.
                        if o.error.is_some() {
                            break;
                        }
                        continue;
                    }
                    if cmd == "resize_slacks" {
                        let r = crate::repair_setup::resize_slacks(&ctx, &mut design, &a);
                        carried = Some(std::mem::take(&mut design.parasitics));
                        let slacks = match r {
                            Ok((m, levels)) => {
                                sta_levels = Some(levels);
                                m
                            }
                            Err(Stop::Refused { msg, .. }) => {
                                timing_stop = Some(format!("{msg} (not modelled)"));
                                break;
                            }
                            Err(Stop::Error { code, msg }) => return Err(format!("{code}: {msg}")),
                        };
                        // in the block's net order (its id order: the tie-break of the worst nets)
                        let order: Vec<Value> = design.db.block_get_nets().into_iter().filter_map(|n| slacks.get(&n).map(|s| json!({ "net": n, "slack": s }))).collect();
                        timing_runs.push(json!({ "resize_slacks": order }));
                        continue;
                    }
                    if let Some(pin) = &fr {
                        // `-vyges_resize_slacks`: global placement's reweight — the net slacks read
                        // on the timer the rebuffering left (`findResizeSlacks`), not a fresh one
                        let with_slacks = args.iter().any(|x| x == "-vyges_resize_slacks");
                        let user_pin = (pin != "NULL").then_some(pin.as_str());
                        let mut slacks = None;
                        let r = if with_slacks {
                            crate::repair_setup::fully_rebuffer_with_slacks(&ctx, &mut design, &a, user_pin).map(|(o, s)| {
                                slacks = Some(s);
                                o
                            })
                        } else {
                            crate::repair_setup::fully_rebuffer(&ctx, &mut design, &a, user_pin)
                        };
                        crate::stage("rt:repair_returned");
                        carried = Some(std::mem::take(&mut design.parasitics));
                        let mut o = match r {
                            Ok(o) => o,
                            Err(Stop::Refused { msg, .. }) => {
                                timing_runs.push(json!({ "fully_rebuffer": pin, "lines": lines }));
                                timing_stop = Some(format!("{msg} (not modelled)"));
                                break;
                            }
                            Err(Stop::Error { code, msg }) => return Err(format!("{code}: {msg}")),
                        };
                        if let Some(path) = job["timing_trace"].as_str() {
                            std::fs::write(path, o.trace.join("\n") + "\n").map_err(|e| format!("{path}: {e}"))?;
                        }
                        // moved, not copied: the map holds every pin's level (millions on a large block)
                        sta_levels = Some(std::mem::take(&mut o.levels));
                        timing_runs.push(json!({ "fully_rebuffer": pin, "lines": o.lines, "inserted": o.inserted, "removed": o.removed }));
                        if let Some(s) = slacks {
                            let order: Vec<Value> = design.db.block_get_nets().into_iter().filter_map(|n| s.get(&n).map(|x| json!({ "net": n, "slack": x }))).collect();
                            timing_runs.push(json!({ "resize_slacks": order }));
                        }
                        crate::stage("rt:report");
                        drop(design);
                        crate::stage("rt:design_dropped");
                        continue;
                    }
                    let r = crate::repair_setup::repair_setup(&ctx, &mut design, &a);
                    carried = Some(std::mem::take(&mut design.parasitics));
                    let mut o = match r {
                        Ok(o) => o,
                        Err(Stop::Refused { msg, .. }) if measured => {
                            // A policy without a preamble has nothing to score before the refusal.
                            timing_stop = Some(format!("{msg} (not modelled)"));
                            break;
                        }
                        Err(Stop::Refused { msg, .. }) => {
                            // A step refused during the repair: scored, as a refusal before it is,
                            // on the preamble and the progress table's header and row 0.
                            lines.extend(match &group_ends { Some(ge) => group_row0(&violating, ge, time_scale), None => rt::row0(&ends, violating.len(), &starts, &violating_starts, time_scale) });
                            timing_runs.push(json!({ "lines": lines, "endpoints": ends.len(), "violating_endpoints": violating.len() }));
                            timing_stop = Some(format!("{msg} (not modelled)"));
                            break;
                        }
                        Err(Stop::Error { code, msg }) => return Err(format!("{code}: {msg}")),
                    };
                    if let Some(path) = job["timing_trace"].as_str() {
                        std::fs::write(path, o.trace.join("\n") + "\n").map_err(|e| format!("{path}: {e}"))?;
                    }
                    // A carried timer (global placement's reweight) keeps the levels the repair left.
                    if sta_levels.is_some() {
                        sta_levels = Some(std::mem::take(&mut o.levels));
                    }
                    // The preamble's own lines from the repair (the move tracker's capture) print
                    // right after RSZ-0099, before RSZ-0221.
                    if let Some(k) = lines.iter().position(|l| l.starts_with("[INFO RSZ-0099]")) {
                        lines.splice(k + 1..k + 1, o.preamble);
                    }
                    lines.extend(o.lines);
                    timing_runs.push(json!({ "lines": lines, "endpoints": ends.len(), "violating_endpoints": violating.len(), "resized": o.resized, "removed": o.removed, "inserted": o.inserted, "error": o.error }));
                    // The reference's error ended the command (the script catches it).
                    if o.error.is_some() {
                        break;
                    }
                }
                if a.hold {
                    timing_stop = Some("repair_timing -hold: not modelled".into());
                    break;
                }
            }
            other => return Err(format!("step {other}: not modelled")),
        }
    }
    if let Some(path) = job["trace"].as_str() {
        std::fs::write(path, trace.text()).map_err(|e| format!("{path}: {e}"))?;
    }
    // The design as the repair left it.
    crate::stage("steps_done");
    if let Some(path) = job["write_def"].as_str() {
        db.write_def(path).map_err(|e| format!("{path}: {e}"))?;
    }
    crate::stage("write_def");
    // A diagnostic: the database itself (odb ids preserved), to set against the reference's.
    if let Some(path) = job["write_db"].as_str() {
        db.write(path).map_err(|e| format!("{path}: {e}"))?;
    }
    let tags: Vec<&str> = trace.tags.iter().copied().collect();
    let mut report = match outcome {
        // repair_timing alone: its preamble, then the repair it made, the moves it would make
        // (refused), or a CHECKED nothing-to-do with the endpoints it checked. A policy with no
        // preamble that is refused has no run to show, and is refused all the same.
        None if buffered.is_empty() && (!timing_runs.is_empty() || timing_stop.is_some()) => match &timing_stop {
            Some(reason) => json!({ "tool": "vyges-rsz", "status": "refused", "reason": reason }),
            None => {
                let checked: u64 = timing_runs.iter().filter_map(|r| r["endpoints"].as_u64()).sum();
                let sum = |k: &str| -> u64 { timing_runs.iter().filter_map(|r| r[k].as_u64()).sum() };
                let resized = sum("resized");
                let changed = resized + sum("removed") + sum("inserted");
                let violating = sum("violating_endpoints");
                let error = timing_runs.iter().find_map(|r| r["error"].as_str().map(String::from));
                // A repair that ran: what it changed. Nothing to repair: a CHECKED nothing-to-do.
                // The reference's error (RSZ-0050, RSZ-0060) ends the command: an error, with it.
                let status = if error.is_some() { "error" } else if changed > 0 { "repaired" } else if violating > 0 { "unrepaired" } else if checked > 0 { "up_to_date" } else { "vacuous" };
                let mut r = json!({ "tool": "vyges-rsz", "status": status, "endpoints_checked": checked, "resized": resized, "inserted": sum("inserted") });
                if let Some(e) = error {
                    r["reason"] = json!(e);
                }
                r
            }
        },
        // repair_tie_fanout alone: the ties it inserted, else the tie instances it CHECKED.
        None if buffered.is_empty() && !tie_runs.is_empty() => {
            let sum = |k: &str| -> u64 { tie_runs.iter().filter_map(|r| r[k].as_u64()).sum() };
            let status = if sum("inserted") > 0 { "repaired" } else if sum("ties_checked") > 0 { "up_to_date" } else { "vacuous" };
            json!({ "tool": "vyges-rsz", "status": status, "ties_checked": sum("ties_checked"), "inserted_ties": sum("inserted") })
        }
        // repair_clock_nets alone: the buffers it inserted, else the clock drivers it CHECKED.
        None if buffered.is_empty() && !clock_runs.is_empty() => {
            let sum = |k: &str| -> u64 { clock_runs.iter().filter_map(|r| r[k].as_u64()).sum() };
            let error = clock_runs.iter().find_map(|r| r["error"].as_str().map(String::from));
            let status = if error.is_some() { "error" } else if sum("inserted_buffers") > 0 { "repaired" } else if sum("nets_checked") > 0 { "up_to_date" } else { "vacuous" };
            let mut r = json!({ "tool": "vyges-rsz", "status": status, "nets_checked": sum("nets_checked"), "inserted_buffers": sum("inserted_buffers") });
            if let Some(e) = error {
                r["reason"] = json!(e);
            }
            r
        }
        // remove_buffers alone: the instances it asked are what it checked.
        None if buffered.is_empty() && !removals.is_empty() => {
            let removed: usize = removals.iter().map(|r| r.removed).sum();
            let checked: usize = removals.iter().map(|r| r.checked).sum();
            let status = if removed > 0 { "repaired" } else if checked > 0 { "up_to_date" } else { "vacuous" };
            json!({ "tool": "vyges-rsz", "status": status, "insts_checked": checked, "removed_buffers": removed })
        }
        None if buffered.is_empty() => json!({ "tool": "vyges-rsz", "status": "vacuous", "reason": "no repair_design or buffer_ports step" }),
        // buffer_ports alone: the ports it walked are what it checked.
        None => {
            let inserted: usize = buffered.iter().map(|b| b.inserted_inputs + b.inserted_outputs).sum();
            let checked: usize = buffered.iter().map(|b| b.ports_checked).sum();
            let status = if inserted > 0 { "repaired" } else if checked > 0 { "up_to_date" } else { "vacuous" };
            json!({ "tool": "vyges-rsz", "status": status, "ports_checked": checked, "inserted_buffers": inserted })
        }
        // Every driver checked and none needed a repair: a CHECKED nothing-to-do, with its count.
        Some(Ok(o)) => {
            let summary: Vec<Value> = o.summary().into_iter().map(|(code, text)| json!({ "code": code, "message": text })).collect();
            json!({
                "tool": "vyges-rsz",
                "status": o.settle(),
                "nets_checked": o.nets_checked,
                "nets_repaired": o.nets_repaired,
                "inserted_buffers": o.inserted_buffers,
                "resized": o.resized,
                "drivers_skipped": o.drivers_skipped,
                "violations": { "slew": o.slew_violations, "capacitance": o.cap_violations, "fanout": o.fanout_violations, "length": o.length_violations },
                "summary": summary,
                "warnings": o.warnings.iter().map(|(code, text)| json!({ "code": code, "message": text })).collect::<Vec<_>>(),
                "max_wire_lengths": o.max_wire_lengths.iter().map(|(k, b, m)| json!({ "scene": k, "buffer": b, "meters": m })).collect::<Vec<_>>(),
            })
        }
        Some(Err(Stop::Refused { code, msg })) => json!({ "tool": "vyges-rsz", "status": "refused", "code": code, "reason": msg }),
        Some(Err(Stop::Error { code, msg })) => json!({ "tool": "vyges-rsz", "status": "error", "code": code, "reason": msg }),
    };
    report["traced"] = json!(tags);
    if let Some(p) = slack_preamble {
        report["resize_slack_preamble"] = p;
    }
    if let Some(v) = virtual_cts_report {
        report["virtual_cts"] = v;
    }
    if let Some(v) = clock_nets_report {
        report["clock_nets"] = v;
    }
    if !repair_progress.is_empty() {
        report["repair_design_progress"] = json!(repair_progress);
    }
    if !sta_warnings.is_empty() {
        report["sta_warnings"] = json!(sta_warnings);
    }
    if !notes.is_empty() {
        notes.dedup();
        for n in &notes {
            say(n);
        }
        report["notes"] = json!(notes);
    }
    if !clock_runs.is_empty() {
        report["repair_clock_nets"] = json!(clock_runs.runs);
    }
    if !timing_runs.is_empty() {
        report["repair_timing"] = json!(timing_runs.runs);
    }
    // A timing step refused after another command's repair: the status is that command's, so the
    // reason has its own key (global placement reads it when the slacks it asked for are missing).
    if let Some(why) = &timing_stop {
        report["timing_stop"] = json!(why);
    }
    if !tie_runs.is_empty() {
        // A command that left nothing to do (or had nothing to check), then ties inserted: the
        // design was changed. Ties checked after a vacuous command: a CHECKED nothing-to-do.
        let inserted = tie_runs.iter().any(|r| r["inserted"].as_u64() > Some(0));
        let checked = tie_runs.iter().any(|r| r["ties_checked"].as_u64() > Some(0));
        if inserted && (report["status"] == "up_to_date" || report["status"] == "vacuous") {
            report["status"] = json!("repaired");
        } else if checked && report["status"] == "vacuous" {
            report["status"] = json!("up_to_date");
        }
        report["repair_tie_fanout"] = json!(tie_runs);
    }
    if !removals.is_empty() {
        if removals.iter().any(|r| r.removed > 0) && (report["status"] == "up_to_date" || report["status"] == "vacuous") {
            report["status"] = json!("repaired");
        }
        report["remove_buffers"] = removals.iter().map(|r| json!({ "insts_checked": r.checked, "removed": r.removed, "lines": r.lines })).collect();
    }
    if !buffered.is_empty() {
        report["buffer_ports"] = buffered
            .iter()
            .map(|b| {
                let lines: Vec<Value> = b.lines.iter().map(|l| json!({ "code": l.code, "severity": if l.warning { "warning" } else { "info" }, "message": l.text })).collect();
                json!({ "inserted_inputs": b.inserted_inputs, "inserted_outputs": b.inserted_outputs, "ports_checked": b.ports_checked, "lines": lines })
            })
            .collect();
    }
    Ok((report, db, sta_levels))
}

/// The progress table's header and row 0 under a path group (`printProgress` with
/// `restrictedToPathGroup`: `getWns`, `getTns`, `getWorstPin` over the group's ends).
/// What `repair_timing`'s search refuses in the constraints, without timing anything: the
/// constants' reading, the derates, the mode's search constraints
/// ([`vyges_sta::scenes::mode_search_sdc`]) and the search's own check on the link scene's graph.
/// The same calls, in the same order, as the timing arm makes them; a fail-fast for callers that
/// time much later (global placement's reweights).
fn search_constraints_modelled(s: &vyges_loom::sdc::Sdc, db: &Db, libs: &Libs, clock_propagated: bool, virtual_latencies: &[(String, String, f32)]) -> Result<(), String> {
    let lib0 = libs.default_library().ok_or("repair_timing before any liberty library")?;
    let netlist = vyges_grt::timer::netlist(db);
    crate::env::sdc_constraints(s, db)?;
    // the derates onto the graph, the rest read without them (as the timing arm reads them)
    let derates = vyges_sta::load::timing_derates(&s.derates)?;
    let mut underated = s.clone();
    underated.derates.clear();
    (underated.late_derate, underated.early_derate) = (None, None);
    vyges_sta::load::registers_expanded(&mut underated, &netlist, &libs.libs);
    let s = &underated;
    let mut ssdc = vyges_sta::scenes::mode_search_sdc(s, &netlist, lib0.time_scale, clock_propagated)?;
    crate::env::add_virtual_latencies(&mut ssdc, virtual_latencies)?;
    let mut env = sdc_env(s, libs, &netlist)?;
    env.derates = derates;
    let mpins = master_pins(db)?;
    let g = repair_design::timer_graph(libs, 0, &netlist, &env, &mpins).map_err(|e| e.message().to_string())?;
    vyges_sta::search::Search::in_graph_order(&g, &ssdc).constraints_modelled()
}

fn group_row0(violating: &[crate::repair_timing::Point], group_ends: &[crate::repair_timing::Point], time_scale: f32) -> Vec<String> {
    use crate::repair_timing as rt;
    let (wns, en_tns, worst) = crate::path_group::group_row(violating, group_ends);
    let mut lines = rt::progress_header(false);
    lines.push(rt::progress_row(&rt::Row { iter: "0*", removed: 0, resized: 0, inserted: 0, cloned: 0, swaps: 0, area_growth_percent: 0.0, wns, st_tns: None, en_tns, viol: violating.len(), worst: worst.as_deref().unwrap_or("") }, time_scale));
    lines
}

/// The run records a repair command leaves in the report. Each run's `lines` are printed as it is
/// recorded — where the reference's logger writes them, in command order — and kept for the report.
/// `prefix`: the lines the command printed before its run's own (the Tcl's RSZ-0227 warning),
/// which the next run pushed takes first.
#[derive(Default)]
struct Runs {
    runs: Vec<Value>,
    prefix: Vec<String>,
}

impl Runs {
    fn push(&mut self, mut run: Value) {
        if !self.prefix.is_empty() {
            let mut lines: Vec<Value> = std::mem::take(&mut self.prefix).into_iter().map(Value::from).collect();
            lines.extend(run["lines"].as_array().cloned().unwrap_or_default());
            run["lines"] = Value::from(lines);
        }
        for l in run["lines"].as_array().into_iter().flatten() {
            say(l);
        }
        self.runs.push(run);
    }
}

impl std::ops::Deref for Runs {
    type Target = Vec<Value>;
    fn deref(&self) -> &Vec<Value> {
        &self.runs
    }
}

/// `Resizer::findResizeSlacks` (timing-driven placement's reweight): after `repairDesign` it
/// calls `reportViolationCounters(false, …)`, so the reweight's log carries the counter lines
/// (RSZ-0034 slew, -0035 fanout, -0036 capacitance, -0037 long wires, -0039 resized, -0044
/// rerouted, -0038 inserted; `false` picks 38, not 55) right after the progress table, before
/// the rebuffering. Each line in the logger's form, as gpl prints the table.
pub fn find_resize_slacks_violation_counters(o: &repair_design::Outcome) -> Vec<String> {
    o.summary().into_iter().map(|(code, text)| format!("[INFO {code}] {text}")).collect()
}

/// A design `set_max_fanout` is checked against the sum of each load's fanout load: its port's
/// `fanout_load`, else its library's `default_fanout_load`, else 0 (`portFanoutLoad`). With
/// neither attribute in any library read, every sum is 0 and the limit can never act: said at
/// info level, since a limit read and never applied is otherwise silent.
fn inert_fanout_limit(limit: Option<f32>, libs: &Libs) -> Option<Value> {
    let limit = limit?;
    let counted = libs.libs.iter().any(|l| l.default_fanout_load.is_some() || l.cells.values().any(|c| c.ports.iter().any(|p| p.fanout_load.is_some())));
    (!counted).then(|| {
        json!({ "code": "RSZ-FANOUT-LOAD", "severity": "info", "message": format!(
            "set_max_fanout {limit}: no library read gives a fanout_load or a default_fanout_load, so every load counts 0 and the limit never acts")
        })
    })
}

/// One line on the terminal: a coded one — `"[INFO RSZ-0100] …"` or `{code, severity, message}` —
/// as its event (text mode prints the reference form once); any other as itself.
fn say(line: &Value) {
    use vyges_events::{emit, Event, Severity};
    let sev = |s: &str| match s {
        "WARNING" | "warning" => Severity::Warn,
        "ERROR" | "error" => Severity::Error,
        _ => Severity::Info,
    };
    if let (Some(code), Some(msg)) = (line["code"].as_str(), line["message"].as_str()) {
        emit(&Event::new("vyges-rsz", sev(line["severity"].as_str().unwrap_or("info")), msg.to_string()).with_code(code));
        return;
    }
    let Some(text) = line.as_str() else { return };
    let coded = text.strip_prefix('[').and_then(|r| r.split_once("] ")).and_then(|(tag, msg)| tag.split_once(' ').map(|(s, c)| (s, c, msg)));
    match coded {
        Some((s, code, msg)) => emit(&Event::new("vyges-rsz", sev(s), msg.to_string()).with_code(code)),
        None => {
            if !vyges_events::text_mode() {
                emit(&Event::new("vyges-rsz", Severity::Info, text.to_string()));
            }
            eprintln!("{text}");
        }
    }
}

/// The group paths `order` names, put back in their slots in `order`'s order (their creation
/// order, which the exception ids follow: `ExceptionPath::id` is a counter); every other exception
/// keeps its place. A group path's id orders the tags at a pin, which a debug trace reads.
fn order_groups_by_creation(path_delays: &mut [vyges_sta::sdc::PathDelay], order: &[String]) {
    let rank = |pd: &vyges_sta::sdc::PathDelay| pd.group.as_ref().and_then(|g| order.iter().position(|o| o == g));
    let slots: Vec<usize> = (0..path_delays.len()).filter(|&k| rank(&path_delays[k]).is_some()).collect();
    let mut named: Vec<vyges_sta::sdc::PathDelay> = slots.iter().map(|&k| path_delays[k].clone()).collect();
    named.sort_by_key(|pd| rank(pd));
    for (&k, pd) in slots.iter().zip(named) {
        path_delays[k] = pd;
    }
}

/// Whether the run needs the fast buffers SizeDownFanout steps a buffer load through
/// (`Resizer::getFastBufferSizes`): LEGACY when its sequence has the move, PARALLEL_EVAL always.
/// PARALLEL_EVAL's SizeDownFanoutMt generator runs whatever the LEGACY sequence lists, and
/// `runRepairSetupPreamble` → `resizePreamble` → `findFastBuffers` runs unconditionally; without
/// them a buffer load has no smaller size to step to.
fn finds_fast_buffers(seq: &[crate::repair_timing::Move], plan: Option<&crate::repair_timing::PhasePlan>) -> bool {
    use crate::repair_timing::{Move, PhasePlan};
    seq.contains(&Move::SizeDownFanout) || matches!(plan, Some(PhasePlan::ParallelEval))
}

/// `proc repair_timing` with both parts (neither `-setup` nor `-hold`, or both), without
/// `-recover_power`: after the argument checks it calls `rsz::repair_setup`, then
/// `rsz::repair_hold` on the design the setup part left — the same two calls, on the same
/// arguments, as `repair_timing -setup` followed by `repair_timing -hold`. Each such step becomes
/// its two parts (`-vyges_part setup`, `-vyges_part hold`); the hold part leaves out what the
/// Tcl prints once per command (RSZ-3244, RSZ-0227). A step whose arguments do not parse stays
/// whole, so it fails as it did.
fn split_repair_timing(steps: &[Value]) -> Vec<Value> {
    let mut out = Vec::with_capacity(steps.len());
    for step in steps {
        let args: Vec<String> = step["args"].as_array().map(|a| a.iter().filter_map(Value::as_str).map(String::from).collect()).unwrap_or_default();
        let both = step["cmd"].as_str() == Some("repair_timing") && crate::repair_timing::Args::parse(&args).is_ok_and(|a| a.setup && a.hold && !a.recover_power);
        if !both {
            out.push(step.clone());
            continue;
        }
        for part in ["setup", "hold"] {
            let mut s = step.clone();
            s["args"] = Value::from(args.iter().cloned().chain(["-vyges_part".to_string(), part.to_string()]).collect::<Vec<_>>());
            out.push(s);
        }
    }
    out
}

/// Whether a `repair_timing` step is the hold part of a command with both parts.
fn is_hold_part(args: &[String]) -> bool {
    args.windows(2).any(|w| w[0] == "-vyges_part" && w[1] == "hold")
}

/// The placer's grid and its fixed cells.
type LegalGrid = (vyges_dpl::grid::Grid, vyges_dpl::grid::FixedCells);

/// The detailed placer's grid for `legalCellPos` when no router holds one: built when the
/// design has detailed routes (`Resizer::shouldLegalize`, OpenROAD #11872), else none.
fn legal_grid_without_router(db: &Db, router: bool) -> Result<Option<Box<LegalGrid>>, String> {
    if router || !crate::odb_design::should_legalize(false, crate::odb_design::have_detailed_routes(db)) {
        return Ok(None);
    }
    let grid = vyges_dpl::grid::Grid::build(db)?;
    let fixed = vyges_dpl::grid::FixedCells::build(db, &grid)?;
    Ok(Some(Box::new((grid, fixed))))
}

#[cfg(test)]
mod tests {
    /// Upstream rule (`proc repair_timing`, Resizer.tcl at 4155ac3): with neither `-setup` nor
    /// `-hold` (or both) and no `-recover_power`, the command runs `rsz::repair_setup` and then
    /// `rsz::repair_hold` — witnessed: the reference's log and design for `repair_timing` equal
    /// those of `repair_timing -setup; repair_timing -hold`, byte for byte (repair_hold1.def at a
    /// 0.08 and a 2 ns period, and with `-skip_crpr -max_iterations 1`). So the job runs the two
    /// parts in turn; a one-part command, `-recover_power`, another command and arguments that
    /// do not parse are left as they are.
    #[test]
    fn a_repair_timing_with_both_parts_runs_setup_then_hold() {
        let step = |cmd: &str, args: &[&str]| json!({ "cmd": cmd, "args": args });
        let parts = super::split_repair_timing(&[step("estimate_parasitics", &["-placement"]), step("repair_timing", &["-skip_crpr"]), step("repair_timing", &["-setup", "-hold"])]);
        let words: Vec<Vec<&str>> = parts.iter().map(|s| std::iter::once(s["cmd"].as_str().unwrap()).chain(s["args"].as_array().unwrap().iter().map(|a| a.as_str().unwrap())).collect()).collect();
        assert_eq!(
            words,
            [
                vec!["estimate_parasitics", "-placement"],
                vec!["repair_timing", "-skip_crpr", "-vyges_part", "setup"],
                vec!["repair_timing", "-skip_crpr", "-vyges_part", "hold"],
                vec!["repair_timing", "-setup", "-hold", "-vyges_part", "setup"],
                vec!["repair_timing", "-setup", "-hold", "-vyges_part", "hold"],
            ]
        );
        for one in [step("repair_timing", &["-setup"]), step("repair_timing", &["-hold"]), step("repair_timing", &["-recover_power", "50"]), step("repair_timing", &["-no_such_flag"]), step("fully_rebuffer", &[])] {
            assert_eq!(super::split_repair_timing(std::slice::from_ref(&one)), [one]);
        }
        let parse = |s: &Value| crate::repair_timing::Args::parse(&s["args"].as_array().unwrap().iter().map(|a| a.as_str().unwrap().to_string()).collect::<Vec<_>>()).unwrap();
        let (setup, hold) = (parse(&parts[1]), parse(&parts[2]));
        assert!(setup.setup && !setup.hold && setup.skip_crpr);
        assert!(!hold.setup && hold.hold && hold.skip_crpr);
        assert!(!super::is_hold_part(&["-hold".to_string()]) && super::is_hold_part(&["-vyges_part".to_string(), "hold".to_string()]));
    }

    /// Upstream `proc repair_design` reads `-max_wire_length` through `rsz::parse_max_wire_length`,
    /// which calls `sta::check_positive_float`: a value below zero is `sta_error 572`, before any
    /// work. Zero is accepted (it means no limit).
    /// Upstream `sta::parse_key_args`: a key given as the last word, with no value after it, is
    /// `sta_error 560` (`$cmd $key missing value.`), before the command runs.
    #[test]
    fn repair_design_buffer_gain_as_the_last_word_is_sta_0560() {
        let p = |v: &[&str]| super::parse_args(&v.iter().map(|s| s.to_string()).collect::<Vec<_>>());
        assert_eq!(p(&["-buffer_gain"]).unwrap_err(), "STA-0560: repair_design -buffer_gain missing value.");
        assert!(p(&["-buffer_gain", "4"]).unwrap().pre_placement);
    }

    #[test]
    fn repair_design_negative_max_wire_length_is_sta_0572() {
        let p = |v: &[&str]| super::parse_args(&v.iter().map(|s| s.to_string()).collect::<Vec<_>>());
        let e = p(&["-max_wire_length", "-5"]).unwrap_err();
        assert_eq!(e, "STA-0572: -max_wire_length '-5' is not a positive float.");
        assert_eq!(p(&["-max_wire_length", "0"]).unwrap().max_wire_length, 0.0);
        assert!(p(&["-max_wire_length", "800"]).unwrap().max_wire_length > 0.0);
    }

    use super::*;

    /// Upstream rule (`VisitPathEnds::clockGatingMargin` at 4155ac3 returns 0.0 when no margin
    /// exists; `Sdc::wireload_mode_` is read only by `WriteSdc`): a design-level zero-margin
    /// `set_clock_gating_check` and any `set_wire_load_mode` cannot move a value the repair reads,
    /// so read_sdc passes them over; a margin, objects or -high/-low stay refused. Witness: two
    /// placed blocks whose SDC carries `set_clock_gating_check -rise/-fall -setup 0`
    /// and `set_wire_load_mode enclosed`: the reference's repair_design DEF is byte-identical with
    /// and without them, and ours (refused before) now matches it byte for byte.
    #[test]
    fn inert_sdc_forms_are_passed_over_and_live_ones_refused() {
        let inert = |text: &str, cmd: &str| sdc_inert_for_repair(&vyges_loom::sdc::Sdc::parse(text).unwrap(), cmd);
        let clk = "create_clock -name clk -period 10 [get_ports clk]\n";
        assert!(inert(&format!("{clk}set_clock_gating_check -rise -setup 0\nset_clock_gating_check -fall -setup 0\n"), "set_clock_gating_check"));
        assert!(inert(&format!("{clk}set_clock_gating_check -setup 0.0 -hold 0\n"), "set_clock_gating_check"));
        assert!(inert(&format!("{clk}set_wire_load_mode enclosed\n"), "set_wire_load_mode"));
        assert!(!inert(&format!("{clk}set_clock_gating_check -setup 0\nset_clock_gating_check -hold 0.1\n"), "set_clock_gating_check"));
        assert!(!inert(&format!("{clk}set_clock_gating_check -setup 0.2\n"), "set_clock_gating_check"));
        assert!(!inert(&format!("{clk}set_clock_gating_check -setup 0 [get_clocks clk]\n"), "set_clock_gating_check"));
        assert!(!inert(&format!("{clk}set_clock_gating_check -high -setup 0 [get_pins g/A]\n"), "set_clock_gating_check"));
        assert!(!inert(&format!("{clk}set_wire_load_model -name small\n"), "set_wire_load_model"));
        // Rule (`seedNoDrvrCellSlew`): a zero drive resistance is an undriven port; a non-zero
        // one, or a zero beside an input transition it would override, is not.
        assert!(inert(&format!("{clk}set_drive -rise -max 0.0000 [get_ports {{a}}]\nset_drive -fall -max 0.0000 [get_ports {{a}}]\n"), "set_drive"));
        assert!(!inert(&format!("{clk}set_drive -max 0.0000 [get_ports {{a}}]\nset_drive -max 0.5 [get_ports {{b}}]\n"), "set_drive"));
        assert!(!inert(&format!("{clk}set_input_transition 0.1 [get_ports {{a}}]\nset_drive 0 [get_ports {{a}}]\n"), "set_drive"));
    }

    /// Upstream rule (`WriteSdc::writeExceptions` sorts by `ExceptionPathLess`; `ExceptionPath`
    /// ids count up as made): a captured SDC lists group paths by name, so the groups the script
    /// made (`rsz::resolve_path_group reg2reg` then `in2reg`) go back to that order in their own
    /// slots, other exceptions untouched. Witness: repair_setup_parallel_eval_path_group's seqchk
    /// tag order at flop D pins (pe-s3a prep line 1).
    /// Upstream rule (`Resizer::setDontUse` / `postReadLiberty` at 4155ac3): dont_use_ is one set.
    /// unset_dont_use erases a cell even when liberty marks it dont_use; the next read_liberty
    /// puts every liberty-marked cell of every library back. Witness: repair_hold14 call 2
    /// (`unset_dont_use sky130_fd_sc_hd__dly*` before it; the reference then inserts dlygate4sd3_1).
    #[test]
    fn unset_dont_use_clears_a_cell_until_the_next_read_liberty() {
        let cell = |name: &str, dont_use: bool| (name.to_string(), vyges_sta::liberty::Cell { name: name.into(), dont_use, ..Default::default() });
        let lib = Library { cells: [cell("dly1", true), cell("dly2", false), cell("buf", false)].into_iter().collect(), ..Default::default() };
        let libs = vec![lib];
        let mut du = BTreeSet::new();
        post_read_liberty_dont_use(&mut du, &libs);
        assert_eq!(du.iter().map(String::as_str).collect::<Vec<_>>(), ["dly1"]);
        set_dont_use_cells(&mut du, &libs, "dly*", true);
        assert_eq!(du.iter().map(String::as_str).collect::<Vec<_>>(), ["dly1", "dly2"]);
        set_dont_use_cells(&mut du, &libs, "dly*", false);
        assert!(du.is_empty(), "unset clears the liberty-marked cell too: {du:?}");
        post_read_liberty_dont_use(&mut du, &libs);
        assert_eq!(du.iter().map(String::as_str).collect::<Vec<_>>(), ["dly1"], "read_liberty brings back only the liberty-marked one");
    }

    #[test]
    fn script_made_groups_regain_their_creation_order() {
        let pd = |group: Option<&str>| vyges_sta::sdc::PathDelay { from_pins: Vec::new(), from_clock: false, to_pins: Vec::new(), to_clock: false, min_max: vyges_sta::liberty::MAX, ignore_clk_latency: false, break_path: false, delay: 0.0, false_path: group.is_none(), multicycle: None, thrus: Vec::new(), group: group.map(String::from) };
        let mut v = vec![pd(Some("in2reg")), pd(None), pd(Some("mine")), pd(Some("reg2reg"))];
        order_groups_by_creation(&mut v, &["reg2reg".to_string(), "in2reg".to_string()]);
        let names: Vec<Option<&str>> = v.iter().map(|p| p.group.as_deref()).collect();
        assert_eq!(names, [Some("reg2reg"), None, Some("mine"), Some("in2reg")]);
    }

    /// Upstream rule (`runRepairSetupPreamble` → `resizePreamble` → `findFastBuffers` at 4155ac3,
    /// unconditional): PARALLEL_EVAL's SizeDownFanoutMt generator reads the fast buffers whatever
    /// `-sequence` says, and steps a buffer load only through them (`getFastBufferSizes` is empty
    /// for a cell outside the set). Witness: repair_setup_parallel_eval_path_group batch 30
    /// commits SizeDownFanout `_544_` BUF_X8 → BUF_X4; with no fast buffers our size-down saw one
    /// of `_543_/ZN`'s three loads and the stream diverged there.
    #[test]
    fn parallel_eval_finds_the_fast_buffers_without_size_down_in_the_sequence() {
        use crate::repair_timing::{Move, PhasePlan};
        assert!(finds_fast_buffers(&[Move::SizeUp], Some(&PhasePlan::ParallelEval)));
        assert!(finds_fast_buffers(&[], Some(&PhasePlan::ParallelEval)));
        assert!(finds_fast_buffers(&[Move::SizeDownFanout], None));
        assert!(!finds_fast_buffers(&[Move::SizeUp, Move::Buffer], None), "LEGACY without the move never reads them");
    }

    /// Upstream rule (`Resizer::findResizeSlacks` at 4155ac3): the reweight's `repairDesign` is
    /// followed by `reportViolationCounters(false, …)`, so its counters print after the progress
    /// table in `reportViolationCounters`' order (34 slew, 35 fanout, 36 cap, 37 long wires, 39
    /// resized, 44 rerouted, then 38 inserted — `false` picks 38 over 55); a zero count prints
    /// nothing. Witness: simple01-td-restart's first reweight, `[INFO RSZ-0035] Found 78 fanout
    /// violations.` then `[INFO RSZ-0038] Inserted 367 buffers in 78 nets.`
    #[test]
    fn reweight_prints_the_violation_counters() {
        let o = repair_design::Outcome { fanout_violations: 78, inserted_buffers: 367, nets_repaired: 78, ..Default::default() };
        assert_eq!(find_resize_slacks_violation_counters(&o), [
            "[INFO RSZ-0035] Found 78 fanout violations.",
            "[INFO RSZ-0038] Inserted 367 buffers in 78 nets.",
        ]);
        let o = repair_design::Outcome { slew_violations: 2, length_violations: 1, resized: 3, inserted_buffers: 4, nets_repaired: 2, ..Default::default() };
        assert_eq!(find_resize_slacks_violation_counters(&o), [
            "[INFO RSZ-0034] Found 2 slew violations.",
            "[INFO RSZ-0037] Found 1 long wires.",
            "[INFO RSZ-0039] Resized 3 instances.",
            "[INFO RSZ-0038] Inserted 4 buffers in 2 nets.",
        ]);
        assert!(find_resize_slacks_violation_counters(&repair_design::Outcome::default()).is_empty(), "no counts, no lines");
    }

    /// Rules (`set_max_transition` in OpenSTA's Sdc.tcl, `Clock::setSlewLimit` into a
    /// `RiseFallMinMax`): on clocks, neither `-clock_path` nor `-data_path` sets both path kinds;
    /// `-rise` / `-fall` set one edge, neither both; a later command replaces only the kinds and
    /// edges it names; times are in the library unit. A limit on a port or a cell is refused, and
    /// only a file whose limits on objects are all on clocks passes the read.
    #[test]
    fn set_max_transition_on_clocks_sets_each_kind_and_edge() {
        let read = |text: &str| super::sdc_clock_slew_limits(&vyges_loom::sdc::Sdc::parse(text).unwrap(), 1e-9);
        let clk = "create_clock -name clk -period 1 [get_ports ck]\n";
        let t = |v: f64| Some(super::user_time_to_sta(v, 1e-9));
        let l = read(&format!("{clk}set_max_transition -data_path 0.013 [get_clocks clk]\n")).unwrap();
        assert_eq!(l["clk"], [[None, None], [t(0.013), t(0.013)]]);
        let l = read(&format!("{clk}set_max_transition 0.2 [get_clocks clk]\nset_max_transition -data_path 1 [get_clocks clk]\nset_max_transition -data_path -rise 0.012 [get_clocks clk]\n")).unwrap();
        assert_eq!(l["clk"], [[t(0.2), t(0.2)], [t(0.012), t(1.0)]]);
        let l = read(&format!("{clk}set_max_transition -clock_path -fall 0.3 [get_clocks clk]\n")).unwrap();
        assert_eq!(l["clk"], [[None, t(0.3)], [None, None]]);
        assert!(read("set_max_transition 0.3 [get_ports a]\n").is_err());
        assert!(read("set_max_transition 0.3 [current_design]\n").unwrap().is_empty());
        let on_clocks = |text: &str| super::sdc_max_transition_on_clocks_only(&vyges_loom::sdc::Sdc::parse(text).unwrap());
        assert!(on_clocks(&format!("{clk}set_max_transition -data_path 0.013 [get_clocks clk]\n")));
        assert!(!on_clocks(&format!("{clk}set_max_transition -data_path 0.013 [get_clocks clk]\nset_max_transition 0.3 [get_ports ck]\n")));
    }
}
