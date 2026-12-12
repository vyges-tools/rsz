// SPDX-License-Identifier: Apache-2.0
//! `repair_timing -setup`: what the command decides and prints BEFORE it moves anything — the move
//! sequence (RSZ-0100), the violation summary (RSZ-0094 / RSZ-0099, or RSZ-0098), and the first row
//! of the progress table.
//!
//! One function per stage, in the reference's call order (`prepareForPhasePipeline`, then
//! `printProgress(0)`):
//! - [`Args::parse`] — the command's flags, with the reference's defaults;
//! - [`move_sequence`] — `buildMainMoveSequence`;
//! - [`collect_violating`] — `collectViolatingEndpoints` / `collectViolatingStartpoints`;
//! - [`preamble`] — the summary lines;
//! - [`row0`] — the progress header and row 0.
//!
//! The repair itself — the pass loop and its moves — is [`crate::repair_setup`]'s; where its
//! moves are not modelled, the caller refuses after these lines.

use vyges_sta::fuzzy;

/// The timer's initial slack (`MinMax::min()->initValue()`), as the reference spells INF.
pub const SLACK_INIT: f32 = 1e30;

/// `RepairEffort`: how long PARALLEL_EVAL works for the last gains after its batches converge.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Effort {
    Low,
    Medium,
    High,
}

/// `proc repair_timing`'s RSZ-3244: `-effort` given while `-phases` (upper-cased, as a Tcl list)
/// does not list PARALLEL_EVAL. Logged by the Tcl before the repair runs.
pub fn effort_warning(a: &Args) -> Option<String> {
    let listed = a.phases.as_deref().unwrap_or_default().to_uppercase().split_whitespace().any(|p| p == "PARALLEL_EVAL");
    (a.effort.is_some() && !listed).then(|| "[WARNING RSZ-3244] -effort has no effect unless -phases lists PARALLEL_EVAL.".to_string())
}

/// `repair_timing`'s flags, as `repair_setup` receives them.
#[derive(Debug, Clone, PartialEq)]
pub struct Args {
    pub setup: bool,
    pub hold: bool,
    /// `-setup_margin`, user time units.
    pub setup_margin: f64,
    /// `-hold_margin`, user time units.
    pub hold_margin: f64,
    /// `-max_buffer_percent` (20 by default), percent.
    pub max_buffer_percent: f64,
    /// `-repair_tns` as a fraction (1.0 by default).
    pub repair_tns_end_percent: f64,
    /// `-sequence`, parsed (`parseMoveSequence`); empty for the default sequence.
    pub sequence: Vec<Move>,
    pub phases: Option<String>,
    pub recover_power: bool,
    /// `-recover_power`'s percent (`check_percent`: 0 to 100), as a fraction.
    pub recover_power_percent: f64,
    pub skip_pin_swap: bool,
    pub skip_gate_cloning: bool,
    pub skip_size_down_fanout: bool,
    pub skip_buffering: bool,
    pub skip_buffer_removal: bool,
    /// `-skip_buffer_to_inverters`: BufferToInvertersMove left out of an explicit `-sequence`.
    pub skip_buffer_to_inverters: bool,
    pub skip_vt_swap: bool,
    /// `-max_passes` (10000), `-max_iterations` (−1: no limit), `-max_repairs_per_pass` (1).
    pub max_passes: i64,
    pub max_iterations: i64,
    pub max_repairs_per_pass: i64,
    /// `-max_utilization`, when given.
    pub max_utilization: Option<String>,
    pub verbose: bool,
    pub skip_last_gasp: bool,
    pub skip_crit_vt_swap: bool,
    /// `-skip_crpr`: CRPR disabled for the repair (`sta::set_crpr_enabled 0` around
    /// `repair_setup` / `repair_hold`, the entry setting restored after), RSZ-0225 / RSZ-0226.
    pub skip_crpr: bool,
    /// `-effort` (`repairEffortFromString`), when given: read by PARALLEL_EVAL alone (high when
    /// not given).
    pub effort: Option<Effort>,
    pub match_cell_footprint: bool,
    pub allow_setup_violations: bool,
    /// `-path_group`, as given (resolved by [`resolve_path_group`]).
    pub path_group: Option<String>,
    /// `-libraries` given: deprecated, its value ignored (RSZ-0063, [`libraries_warning`]).
    pub libraries_given: bool,
    /// The timer's levels as an earlier call left them (a session the caller carries across
    /// calls, as the reference's one timer does): the levels its incremental relevelization had
    /// reached, which a fresh levelization need not give. `None`: levelize from scratch.
    pub sta_levels: Option<std::collections::BTreeMap<String, i32>>,
    /// `-vyges_placed_nets`: the repair runs under the placer's net predicate (global placement's
    /// `findResizeSlacks`, which installs `placed_net_`), so `okToBufferNet` turns away a net the
    /// placer does not place (`Resizer::isPlacedNet`, upstream f60847a4c5).
    pub placed_nets: bool,
    /// `-repair_power` (OpenROAD #12180): the command also runs repair_power after setup and
    /// hold; alone, it runs repair_power only.
    pub repair_power: bool,
    /// `-vt_budget {lib_cells percent ...}`: the Tcl list as given (`rsz::parse_vt_budget`).
    pub vt_budget: Option<String>,
}

/// `MoveType`, by the name `moveName` prints.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Move {
    Buffer,
    Unbuffer,
    SwapPins,
    SizeUp,
    SizeDownFanout,
    Clone,
    SplitLoad,
    SizeUpMatch,
    VtSwap,
    Reroute,
    /// Only from an explicit `-sequence`: never in the default sequence (upstream `7770da8280`).
    BufferToInverters,
}

/// `est::check_parasitics` with no estimate (`have_estimated_parasitics` false), as the Tcl of
/// repair_timing logs it after its argument checks.
pub const NO_ESTIMATE_WARNING: &str = "[WARNING EST-0027] no estimated parasitics. Using wire load models.";

/// Whether a repair_timing call under no parasitics source (`ParasiticsSrc::kNone`) reads only
/// what that source gives: setup alone, the legacy pipeline (no `-phases`, not `-recover_power`),
/// and an explicit `-sequence` of sizing moves (VT swap, size up, size up match, pin swap) — no
/// move that builds a buffered net (`makeBufferedNet` returns none there) or estimates a wire.
pub fn moves_read_no_buffered_net(a: &Args, phases: bool, recover: bool) -> bool {
    a.setup && !a.hold && !phases && !recover && !a.sequence.is_empty() && a.sequence.iter().all(|m| matches!(m, Move::VtSwap | Move::SizeUp | Move::SizeUpMatch | Move::SwapPins))
}

impl Move {
    /// `moveName`.
    pub fn name(self) -> &'static str {
        match self {
            Move::Buffer => "BufferMove",
            Move::Clone => "CloneMove",
            Move::SizeUp => "SizeUpMove",
            Move::SizeUpMatch => "SizeUpMatchMove",
            Move::SizeDownFanout => "SizeDownFanoutMove",
            Move::SwapPins => "SwapPinsMove",
            Move::VtSwap => "VtSwapMove",
            Move::Unbuffer => "UnbufferMove",
            Move::SplitLoad => "SplitLoadMove",
            Move::Reroute => "RerouteMove",
            Move::BufferToInverters => "BufferToInvertersMove",
        }
    }

    /// `moveTypeFromString`, case-insensitively.
    fn from_word(w: &str) -> Result<Move, String> {
        Ok(match w.to_ascii_lowercase().as_str() {
            "buffer" => Move::Buffer,
            "unbuffer" => Move::Unbuffer,
            "swap" => Move::SwapPins,
            "sizeup" => Move::SizeUp,
            // `sizedown`: upstream 94811999d3, beside `sizeup`.
            "size_down_fanout" | "size_down" | "sizedown" => Move::SizeDownFanout,
            "clone" => Move::Clone,
            "split" => Move::SplitLoad,
            "sizeup_match" => Move::SizeUpMatch,
            "vt_swap" => Move::VtSwap,
            "reroute" => Move::Reroute,
            "buffer_to_inverters" => Move::BufferToInverters,
            // `moveTypeFromString` (OpenROAD #12418): the reference's error, for Tcl and Python alike
            _ => return Err(format!("[ERROR RSZ-3282] -sequence: Invalid move type: {w}.")),
        })
    }
}

/// `parseMoveSequence`: commas or blanks between words; `size` is SizeUp then SizeDownFanout.
pub fn parse_move_sequence(sequence: &str) -> Result<Vec<Move>, String> {
    let mut out = Vec::new();
    for w in sequence.replace(',', " ").split_whitespace() {
        if w.eq_ignore_ascii_case("size") {
            out.push(Move::SizeUp);
            out.push(Move::SizeDownFanout);
            continue;
        }
        out.push(Move::from_word(w)?);
    }
    Ok(out)
}

impl Args {
    /// `proc repair_timing`: neither `-setup` nor `-hold` means both.
    pub fn parse(args: &[String]) -> Result<Args, String> {
        let mut a = Args {
            setup: false,
            hold: false,
            setup_margin: 0.0,
            hold_margin: 0.0,
            max_buffer_percent: 20.0,
            repair_tns_end_percent: 1.0,
            sequence: Vec::new(),
            phases: None,
            recover_power: false,
            recover_power_percent: -1.0,
            skip_pin_swap: false,
            skip_gate_cloning: false,
            skip_size_down_fanout: false,
            skip_buffering: false,
            skip_buffer_removal: false,
            skip_buffer_to_inverters: false,
            skip_vt_swap: false,
            max_passes: 10000,
            max_iterations: -1,
            max_repairs_per_pass: 1,
            max_utilization: None,
            verbose: false,
            skip_last_gasp: false,
            skip_crit_vt_swap: false,
            skip_crpr: false,
            effort: None,
            match_cell_footprint: false,
            allow_setup_violations: false,
            path_group: None,
            libraries_given: false,
            sta_levels: None,
            placed_nets: false,
            repair_power: false,
            vt_budget: None,
        };
        let mut i = 0;
        // `-phases`, `-policy` and `-policies` are one option under three names; the reference
        // counts the NAMES given (a name repeated keeps its last value, as every key does).
        let mut phase_aliases: Vec<&str> = Vec::new();
        // `-vyges_part setup|hold`: one part of a command with both (the job's split, see
        // `job::split_repair_timing`).
        let mut part: Option<String> = None;
        while i < args.len() {
            let f = args[i].as_str();
            let value = |i: usize| args.get(i + 1).cloned().ok_or_else(|| format!("repair_timing {f} needs a value"));
            match f {
                "-setup" => a.setup = true,
                "-repair_power" => a.repair_power = true,
                "-vt_budget" => {
                    a.vt_budget = Some(value(i)?);
                    i += 1;
                }
                "-hold" => a.hold = true,
                "-setup_margin" => {
                    a.setup_margin = value(i)?.parse().map_err(|_| "repair_timing -setup_margin: not a number".to_string())?;
                    i += 1;
                }
                "-repair_tns" => {
                    let v = value(i)?;
                    // `sta::check_percent`: a double in [0, 100], else STA-0576 (the Tcl's error).
                    let v: f64 = v.parse().ok().filter(|p: &f64| (0.0..=100.0).contains(p)).ok_or_else(|| format!("STA-0576: -repair_tns '{v}' is not between 0 and 100."))?;
                    a.repair_tns_end_percent = v / 100.0;
                    i += 1;
                }
                // Global placement's repair pass: the fraction as the placer holds it (`percent /
                // 100.0f`, a float), not the command's double division.
                "-vyges_placed_nets" => a.placed_nets = true,
                "-vyges_part" => {
                    part = Some(value(i)?);
                    i += 1;
                }
                "-vyges_repair_tns_fraction" => {
                    a.repair_tns_end_percent = value(i)?.parse().map_err(|_| "repair_timing -vyges_repair_tns_fraction: not a number".to_string())?;
                    i += 1;
                }
                "-sequence" => {
                    a.sequence = parse_move_sequence(&value(i)?)?;
                    i += 1;
                }
                "-phases" | "-policy" | "-policies" => {
                    if !phase_aliases.contains(&f) {
                        phase_aliases.push(f);
                    }
                    a.phases = Some(value(i)?);
                    i += 1;
                }
                "-recover_power" => {
                    let v = value(i)?;
                    // `sta::check_percent`: a double in [0, 100], else STA-0576 (the Tcl's error).
                    let p: f64 = v.parse().ok().filter(|p: &f64| (0.0..=100.0).contains(p)).ok_or_else(|| format!("STA-0576: -recover_power '{v}' is not between 0 and 100."))?;
                    a.recover_power = true;
                    a.recover_power_percent = p / 100.0;
                    i += 1;
                }
                "-max_passes" | "-max_iterations" | "-max_repairs_per_pass" => {
                    let v: i64 = value(i)?.parse().map_err(|_| format!("repair_timing {f}: not an integer"))?;
                    match f {
                        "-max_passes" => a.max_passes = v,
                        "-max_iterations" => a.max_iterations = v,
                        _ => a.max_repairs_per_pass = v,
                    }
                    i += 1;
                }
                "-path_group" => {
                    a.path_group = Some(value(i)?);
                    i += 1;
                }
                "-max_utilization" => {
                    a.max_utilization = Some(value(i)?);
                    i += 1;
                }
                "-hold_margin" => {
                    a.hold_margin = value(i)?.parse().map_err(|_| "repair_timing -hold_margin: not a number".to_string())?;
                    i += 1;
                }
                "-max_buffer_percent" => {
                    let v: f64 = value(i)?.parse().map_err(|_| "repair_timing -max_buffer_percent: not a number".to_string())?;
                    if !(0.0..=100.0).contains(&v) {
                        return Err("repair_timing -max_buffer_percent: must be between 0 and 100".into());
                    }
                    a.max_buffer_percent = v;
                    i += 1;
                }
                // Deprecated (OpenROAD #12428): accepted with its value, which is ignored.
                "-libraries" => {
                    // `parse_key_args`: a key that is the last word is STA-0560.
                    if i + 1 >= args.len() {
                        return Err("STA-0560: repair_timing -libraries missing value.".into());
                    }
                    a.libraries_given = true;
                    i += 1;
                }
                "-skip_pin_swap" => a.skip_pin_swap = true,
                "-skip_gate_cloning" => a.skip_gate_cloning = true,
                "-skip_size_down" => a.skip_size_down_fanout = true,
                "-skip_buffering" => a.skip_buffering = true,
                "-skip_buffer_removal" => a.skip_buffer_removal = true,
                "-skip_buffer_to_inverters" => a.skip_buffer_to_inverters = true,
                "-skip_vt_swap" => a.skip_vt_swap = true,
                "-skip_last_gasp" => a.skip_last_gasp = true,
                "-skip_crit_vt_swap" => a.skip_crit_vt_swap = true,
                "-allow_setup_violations" => a.allow_setup_violations = true,
                "-match_cell_footprint" => a.match_cell_footprint = true,
                "-verbose" => a.verbose = true,
                "-skip_crpr" => a.skip_crpr = true,
                // `repairEffortFromString`: low, medium or high; anything else is RSZ-3242, an
                // error.
                "-effort" => {
                    a.effort = Some(match value(i)?.as_str() {
                        "low" => Effort::Low,
                        "medium" => Effort::Medium,
                        "high" => Effort::High,
                        other => return Err(format!("repair_timing -effort {other} (RSZ-3242): not modelled")),
                    });
                    i += 1;
                }
                other => return Err(format!("repair_timing {other}: not modelled")),
            }
            i += 1;
        }
        // `proc repair_timing`: more than one of the three names is RSZ-0222, an error, before
        // any work.
        if phase_aliases.len() > 1 {
            return Err("RSZ-0222: specify at most one of -phases / -policy / -policies".into());
        }
        // `proc repair_timing` (OpenROAD #12180): without -setup, -hold or -repair_power, both
        // setup and hold; -repair_power alone runs neither.
        if !a.setup && !a.hold && !a.repair_power {
            a.setup = true;
            a.hold = true;
        }
        match part.as_deref() {
            None => {}
            Some("setup") => a.hold = false,
            Some("hold") => a.setup = false,
            Some(other) => return Err(format!("repair_timing -vyges_part {other}: not setup or hold")),
        }
        Ok(a)
    }
}

/// `pathGroupNames`: the names `-path_group` takes, in the order RSZ-0227 lists them.
pub const PATH_GROUP_NAMES: [&str; 5] = ["reg2reg", "in2reg", "reg2out", "in2out", "gated_clock"];

/// `resolvePathGroupName` (run by the Tcl before anything else of the command): a name
/// `findPathGroupType` does not know warns RSZ-0227 and resolves to no group, so the repair is
/// not restricted; a known one is the group's name. `None` in: no `-path_group`.
/// `repair_timing` (Resizer.tcl, OpenROAD #12428 at the b6cfa691 pin): right after the arguments
/// are parsed, `-libraries` warns RSZ-0063 that it is deprecated and ignored — the command's
/// first line, before the path group's.
pub fn libraries_warning(a: &Args) -> Option<String> {
    a.libraries_given.then(|| "[WARNING RSZ-0063] -libraries is deprecated and its value is ignored.".to_string())
}

/// `proc repair_timing` after the path group and the effort/profile warnings (OpenROAD #12180):
/// `-recover_power` with `-repair_power` is RSZ-3273, an error before any work; else
/// `-vt_budget` without `-repair_power` warns RSZ-3274 and is ignored. `Err` is the error's code
/// and line.
pub fn repair_power_arg_lines(a: &Args) -> Result<Vec<String>, (&'static str, String)> {
    if a.recover_power && a.repair_power {
        return Err(("RSZ-3273", "[ERROR RSZ-3273] -recover_power and -repair_power cannot be used together.".into()));
    }
    if a.vt_budget.is_some() && !a.repair_power {
        return Ok(vec!["[WARNING RSZ-3274] -vt_budget has no effect without -repair_power.".into()]);
    }
    Ok(Vec::new())
}

/// `resolvePathGroupName` at the b6cfa691 pin (OpenROAD #12376): a name `findPathGroupType`
/// does not know but the SDC defines (`isPathGroupName`: a group path or a clock of that name)
/// is a user group — a valid `-path_group`, restricting the repair to the timer's group.
pub fn is_sdc_user_group(name: &str, sdc_names: &[&str]) -> bool {
    !PATH_GROUP_NAMES.contains(&name) && sdc_names.contains(&name)
}

pub fn resolve_path_group(name: Option<&str>) -> (Option<&'static str>, Vec<String>) {
    let Some(name) = name else { return (None, Vec::new()) };
    match PATH_GROUP_NAMES.iter().find(|n| **n == name) {
        Some(n) => (Some(n), Vec::new()),
        None => (
            None,
            vec![format!(
                "[WARNING RSZ-0227] Unknown -path_group '{name}'. Valid path groups are {} or a group the SDC defines with group_path. Timing optimization is not restricted to a path group.",
                PATH_GROUP_NAMES.join(", ")
            )],
        ),
    }
}

/// `buildMainMoveSequence` of the policy that logs RSZ-0100 — the FIRST phase's (its `start()` runs
/// the shared preamble). `has_vt_swap_cells`: more than one VT category among the libraries.
///
/// Upstream rule: the call is virtual. `SetupReroutePolicy` (phase `REROUTE`) overrides it to
/// RerouteMove alone, whatever `-sequence` and the skip flags say; every other setup policy keeps
/// the base's sequence.
pub fn move_sequence(a: &Args, has_vt_swap_cells: bool) -> Vec<Move> {
    if a.phases.as_deref().and_then(|p| p.split([' ', '\t']).find(|s| !s.is_empty())) == Some("REROUTE") {
        return vec![Move::Reroute];
    }
    let mut seq = Vec::new();
    let mut push = |enabled: bool, m: Move| {
        if enabled {
            seq.push(m);
        }
    };
    if !a.sequence.is_empty() {
        for &m in &a.sequence {
            match m {
                Move::Buffer => push(!a.skip_buffering, m),
                Move::Unbuffer => push(!a.skip_buffer_removal, m),
                Move::SwapPins => push(!a.skip_pin_swap, m),
                Move::SizeUp | Move::SizeUpMatch | Move::Reroute => push(true, m),
                Move::SizeDownFanout => push(!a.skip_size_down_fanout, m),
                Move::Clone => push(!a.skip_gate_cloning, m),
                Move::SplitLoad => push(!a.skip_buffering, m),
                Move::VtSwap => push(!a.skip_vt_swap && has_vt_swap_cells, m),
                Move::BufferToInverters => push(!a.skip_buffer_to_inverters, m),
            }
        }
    } else {
        push(!a.skip_buffer_removal, Move::Unbuffer);
        push(!a.skip_vt_swap && has_vt_swap_cells, Move::VtSwap);
        push(true, Move::SizeUp);
        push(!a.skip_pin_swap, Move::SwapPins);
        push(!a.skip_buffering, Move::Buffer);
        push(!a.skip_gate_cloning, Move::Clone);
        push(!a.skip_buffering, Move::SplitLoad);
    }
    seq
}

/// A timing point and its slack (seconds).
#[derive(Debug, Clone, PartialEq)]
pub struct Point {
    pub pin: String,
    /// `Sta::slack(vertex)`: what the repair ranks and tests the point by
    pub slack: f32,
    /// `Search::wnsSlacks`: what the point counts toward the worst and the total negative slack —
    /// an endpoint with fanout (an asynchronous reset: its recovery check, and the clear arc on)
    /// its own path ends' only; otherwise [`Point::slack`]
    pub wns_slack: f32,
}

/// Several scenes' points merged: in scene 0's order, each point's slack the fuzzily least over
/// the scenes, the earlier scene kept on a tie (`Sta::slack` over every path, in tag order).
pub fn least_over_scenes(scenes: Vec<&[Point]>) -> Result<Vec<Point>, String> {
    let Some((first, rest)) = scenes.split_first() else { return Ok(Vec::new()) };
    let mut out: Vec<Point> = first.to_vec();
    for other in rest {
        let by_pin: std::collections::HashMap<&str, (f32, f32)> = other.iter().map(|p| (p.pin.as_str(), (p.slack, p.wns_slack))).collect();
        if by_pin.len() != out.len() {
            return Err("the scenes' timing points differ: not modelled".into());
        }
        for p in out.iter_mut() {
            let (s, w) = *by_pin.get(p.pin.as_str()).ok_or_else(|| format!("{}: a timing point in one scene only (not modelled)", p.pin))?;
            if fuzzy::less(s, p.slack) {
                p.slack = s;
            }
            if fuzzy::less(w, p.wns_slack) {
                p.wns_slack = w;
            }
        }
    }
    Ok(out)
}

/// `collectViolatingEndpoints` / `collectViolatingStartpoints`: every point whose slack is fuzzily
/// below the margin, stable-sorted by slack — equal slacks keep the timer's order.
pub fn collect_violating(points: &[Point], margin: f32) -> Vec<Point> {
    let mut v: Vec<Point> = points.iter().filter(|p| fuzzy::less(p.slack, margin)).cloned().collect();
    v.sort_by(|a, b| a.slack.partial_cmp(&b.slack).unwrap_or(std::cmp::Ordering::Equal));
    v
}

/// The summary `prepareForPhasePipeline` logs after the move sequence: RSZ-0098 when nothing
/// violates, else RSZ-0094 and RSZ-0099 with `max(int(N × repair_tns), 1)` endpoints to repair,
/// and RSZ-0221 for a custom phase list.
pub fn preamble(seq: &[Move], violating: usize, repair_tns_end_percent: f64, phases: Option<&str>) -> Vec<String> {
    let mut lines = vec![format!(
        "[INFO RSZ-0100] Repair move sequence: {}",
        seq.iter().map(|m| format!("{} ", m.name())).collect::<String>()
    )];
    if violating == 0 {
        lines.push("[INFO RSZ-0098] No setup violations found".to_string());
        return lines;
    }
    lines.push(format!("[INFO RSZ-0094] Found {violating} endpoints with setup violations."));
    let max_end_repairs = ((violating as f64 * repair_tns_end_percent) as i64).max(1);
    lines.push(format!(
        "[INFO RSZ-0099] Repairing {max_end_repairs} out of {violating} ({:.2}%) violating endpoints...",
        repair_tns_end_percent * 100.0
    ));
    // `reportCustomPhaseSetup`: the phase list as the user gave it.
    if let Some(p) = phases.filter(|p| !p.is_empty()) {
        lines.push(format!("[INFO RSZ-0221] Using custom phase sequence: {p}"));
    }
    lines
}

/// The phase names `Optimizer::makePolicyForPhase` knows, as its errors list them (upstream
/// 32b4e4d06d7 added the experimental PARALLEL_EVAL, listed last with its tag; OpenROAD #12230 /
/// #12554 CAPTURE_VT_SWAP, a `SetupCritVtSwapPolicy` swapping only capture registers).
const VALID_PHASES: &str = "LEGACY, WNS, WNS_PATH, WNS_CONE, TNS, ENDPOINT_FANIN, STARTPOINT_FANOUT, LAST_GASP, CRIT_VT_SWAP, CAPTURE_VT_SWAP, REROUTE, GLOBAL_SIZING, PARALLEL_EVAL (experimental)";

/// What `Optimizer::run` does with a `-phases` / `-policy` list, as far as it is modelled.
#[derive(Debug, Clone, PartialEq)]
pub enum PhasePlan {
    /// The command errors before printing anything: RSZ-0223 (no phase) or RSZ-0217 (the FIRST
    /// phase unknown — a later one is only made, and fails, after the phases before it ran).
    Error { code: &'static str, line: String },
    /// `LEGACY` alone: the default pipeline without LAST_GASP (modelled).
    Legacy,
    /// The first phase starts with `SetupLegacyBase::start` — the shared preamble and row 0 —
    /// then runs a policy that is not modelled. `startpoints`: STARTPOINT_FANOUT, whose rows
    /// name the worst STARTPOINT (`printProgress(.., use_startpoint_metrics)`).
    LegacyPreamble { startpoints: bool },
    /// GLOBAL_SIZING alone: `GlobalSizingPolicy`, which prints no preamble (modelled).
    GlobalSizing,
    /// PARALLEL_EVAL alone: `SetupParallelEvalPolicy`, which prints no preamble either (its
    /// start modelled, its batches not).
    ParallelEval,
    /// The first phase is GLOBAL_SIZING or PARALLEL_EVAL followed by more phases: not modelled.
    Other,
}

/// `Optimizer::run`'s phase list: `-phases` split as `sta::parseTokens` does (space and tab),
/// else `LEGACY LAST_GASP`; then `appendImplicitCritVtSwapForLegacyPhases` — a CRIT_VT_SWAP
/// after a list with a legacy-compatible phase and none of its own.
pub fn phase_names(phases: Option<&str>) -> Vec<String> {
    let mut names: Vec<String> = phases.unwrap_or("LEGACY LAST_GASP").split([' ', '\t']).filter(|s| !s.is_empty()).map(String::from).collect();
    let legacy_compatible = |n: &str| matches!(n, "LEGACY" | "WNS" | "WNS_PATH" | "WNS_CONE" | "TNS" | "ENDPOINT_FANIN" | "STARTPOINT_FANOUT" | "LAST_GASP");
    if names.iter().any(|n| legacy_compatible(n)) && !names.iter().any(|n| n == "CRIT_VT_SWAP") {
        names.push("CRIT_VT_SWAP".into());
    }
    names
}

/// Whether the list is modelled up to where the call ends: each phase in order is modelled, or an
/// unknown name is reached first (`makePolicyForPhase` errors there, RSZ-0217, so the names after
/// it never run).
pub fn phases_modelled(phases: &str) -> bool {
    for n in phase_names(Some(phases)) {
        match n.as_str() {
            "LEGACY" | "WNS" | "WNS_PATH" | "TNS" | "ENDPOINT_FANIN" | "STARTPOINT_FANOUT" | "LAST_GASP" | "CRIT_VT_SWAP" | "CAPTURE_VT_SWAP" | "REROUTE" => {}
            known if is_phase_name(known) => return false,
            _ => return true,
        }
    }
    true
}

/// A name `makePolicyForPhase` knows.
pub fn is_phase_name(name: &str) -> bool {
    matches!(name, "LEGACY" | "WNS" | "WNS_PATH" | "WNS_CONE" | "TNS" | "ENDPOINT_FANIN" | "STARTPOINT_FANOUT" | "LAST_GASP" | "CRIT_VT_SWAP" | "CAPTURE_VT_SWAP" | "REROUTE" | "GLOBAL_SIZING" | "PARALLEL_EVAL")
}

/// `makePolicyForPhase`'s error for a name it does not know (RSZ-0217).
pub fn unknown_phase_line(name: &str) -> String {
    format!("[ERROR RSZ-0217] Unknown phase name '{name}'. Valid phase names are: {VALID_PHASES}")
}

/// `sta::parseTokens(phases)` (space and tab delimited), then the first phase's policy.
pub fn phase_plan(phases: &str) -> PhasePlan {
    let names: Vec<&str> = phases.split([' ', '\t']).filter(|s| !s.is_empty()).collect();
    let Some(&first) = names.first() else {
        return PhasePlan::Error { code: "RSZ-0223", line: format!("[ERROR RSZ-0223] No phase names specified. Valid phase names are: {VALID_PHASES}") };
    };
    if names == ["LEGACY"] {
        return PhasePlan::Legacy;
    }
    if names == ["GLOBAL_SIZING"] {
        return PhasePlan::GlobalSizing;
    }
    if names == ["PARALLEL_EVAL"] {
        return PhasePlan::ParallelEval;
    }
    match first {
        "LEGACY" | "WNS" | "WNS_PATH" | "WNS_CONE" | "TNS" | "ENDPOINT_FANIN" | "STARTPOINT_FANOUT" | "LAST_GASP" | "CRIT_VT_SWAP" | "CAPTURE_VT_SWAP" | "REROUTE" => PhasePlan::LegacyPreamble { startpoints: first == "STARTPOINT_FANOUT" },
        "GLOBAL_SIZING" | "PARALLEL_EVAL" => PhasePlan::Other,
        _ => PhasePlan::Error { code: "RSZ-0217", line: unknown_phase_line(first) },
    }
}

/// `SdcNetwork::staToSdc` (what `Vertex::name` prints): each lone escape `\\` dropped, an escaped
/// escape kept as both characters — `out\\[7\\]` reads `out[7]`.
pub fn sta_to_sdc(name: &str) -> String {
    let b: Vec<char> = name.chars().collect();
    let mut out = String::with_capacity(name.len());
    let mut i = 0;
    while i < b.len() {
        if b[i] == '\\' {
            if b.get(i + 1) == Some(&'\\') {
                out.push('\\');
                out.push('\\');
                i += 1;
            }
        } else {
            out.push(b[i]);
        }
        i += 1;
    }
    out
}

/// `dbNetwork::stripParentPrefix`: the name after the last `/` that is not escaped (`\\/` inside a
/// Verilog escaped identifier), else the whole name.
pub fn strip_parent_prefix(name: &str) -> &str {
    let b = name.as_bytes();
    let mut pos = b.len();
    while let Some(k) = name[..pos].rfind('/') {
        if k > 0 && b[k - 1] == b'\\' {
            pos = k - 1;
            continue;
        }
        return &name[k + 1..];
    }
    name
}

/// `dbNetwork::name(instance | net)`: under `hasHierarchy`, without the parent prefix.
pub fn network_name(name: &str, hierarchy: bool) -> &str {
    if hierarchy { strip_parent_prefix(name) } else { name }
}

/// `dbNetwork::name(Net*)` for a flat net (no modnet): with hierarchy, a name with a `/` loses
/// the prefix naming the module its first OUTPUT iterm's instance sits in — that pin's path
/// without its last two components — wherever the prefix is found; kept whole with no such
/// driver, or a driver at the top.
pub fn db_net_name(name: &str, first_output_pin: Option<&str>, hierarchy: bool) -> String {
    let mut name = name.to_string();
    if !hierarchy || !name.contains('/') {
        return name;
    }
    let Some(pin) = first_output_pin else { return name };
    let Some(i) = pin.rfind('/') else { return name };
    let related = &pin[..i];
    let Some(j) = related.rfind('/') else { return name };
    let header = &related[..j];
    if let Some(pos) = name.find(header) {
        let end = (pos + header.len() + 1).min(name.len());
        name.replace_range(pos..end, "");
    }
    name
}

/// `Unit::asString(float value, digits)`: `INF` / `-INF` when `|value| ≥ INF × .1` (`float`
/// against a `double` product, compared in `double`); else `value / scale` in `float`, an
/// absolute value under 1e-6 printed as 0 (no `-0.000`), `%.<digits>f`.
pub fn unit_as_string(value: f32, scale: f32, digits: usize) -> String {
    if f64::from(value.abs()) >= f64::from(1e30f32) * 0.1 {
        return if value > 0.0 { "INF".into() } else { "-INF".into() };
    }
    let mut scaled = value / scale;
    if scaled.abs() < 1e-6 {
        scaled = 0.0;
    }
    format!("{:.*}", digits, f64::from(scaled))
}

/// `delayAsString(value, digits)`: the time unit's [`unit_as_string`].
pub fn delay_as_string(value: f32, digits: usize, time_scale: f32) -> String {
    unit_as_string(value, time_scale, digits)
}

/// A float as `fmt`'s `{}` prints it: the shortest digits that read back to the same float, in
/// fixed notation when the decimal exponent is in [-4, 7) (a float's `digits10 + 1`), else as
/// `d.ddde±XX` with at least two exponent digits.
pub fn fmt_float(v: f32) -> String {
    if v.is_nan() {
        return "nan".into();
    }
    if v.is_infinite() {
        return if v > 0.0 { "inf".into() } else { "-inf".into() };
    }
    if v == 0.0 {
        return if v.is_sign_negative() { "-0".into() } else { "0".into() };
    }
    let sci = format!("{v:e}");
    let (mantissa, exp) = sci.split_once('e').expect("exponent form");
    let exp: i32 = exp.parse().expect("an exponent");
    if (-4..7).contains(&exp) {
        format!("{v}")
    } else {
        format!("{mantissa}e{}{:02}", if exp < 0 { '-' } else { '+' }, exp.abs())
    }
}

/// `Search::worstSlack`: over the endpoints in the timer's order, the first strictly worse.
pub fn worst_slack(endpoints: &[Point]) -> (f32, Option<&Point>) {
    let mut worst = SLACK_INIT;
    let mut at = None;
    for p in endpoints {
        if !fuzzy::equal(p.wns_slack, SLACK_INIT) && fuzzy::less(p.wns_slack, worst) {
            worst = p.wns_slack;
            at = Some(p);
        }
    }
    (worst, at)
}

/// [`worst_slack`] of the endpoints' own slacks alone, in the timer's order.
pub fn worst_of(slacks: impl Iterator<Item = f32>) -> f32 {
    slacks.fold(SLACK_INIT, |worst, s| if !fuzzy::equal(s, SLACK_INIT) && fuzzy::less(s, worst) { s } else { worst })
}

/// `Search::totalNegativeSlack`: every endpoint's slack below zero, summed in double.
pub fn total_negative_slack(endpoints: &[Point]) -> f32 {
    let mut tns = 0.0f64;
    for p in endpoints {
        if fuzzy::less(p.wns_slack, 0.0) {
            tns += f64::from(p.wns_slack);
        }
    }
    tns as f32
}

/// `getOverallStartpointTns(false)`: over EVERY startpoint the collector cached (`startpoints_`, in
/// `walkStartpoints` order — not only the violating ones, nor in their slack order), each one's own
/// slack below zero, summed in float.
pub fn startpoint_tns(startpoints: &[Point]) -> f32 {
    let mut tns = 0.0f32;
    for p in startpoints {
        if p.slack < 0.0 {
            tns += p.slack;
        }
    }
    tns
}

/// `OptimizationPolicy::printProgressHeader`'s three lines, the legacy phases' and the policies'
/// alike: with the startpoint metrics (a STARTPOINT_FANOUT phase, `showStartpointMetrics`) a StTNS
/// column and the worst startpoint; without, TNS alone and the worst endpoint.
pub fn progress_header(show_startpoints: bool) -> Vec<String> {
    let (top, bottom) = if show_startpoints {
        (
            "   Iter   | Removed | Resized | Inserted | Cloned |  Pin  |   Area   |    WNS   |   StTNS    |    TNS     |  Viol  |  Worst",
            "          | Buffers |  Gates  | Buffers  |  Gates | Swaps |          |          |            |            | Endpts | St/EnPt",
        )
    } else {
        (
            "   Iter   | Removed | Resized | Inserted | Cloned |  Pin  |   Area   |    WNS   |    TNS     |  Viol  |  Worst",
            "          | Buffers |  Gates  | Buffers  |  Gates | Swaps |          |          |            | Endpts | Endpoint",
        )
    };
    vec![top.to_string(), bottom.to_string(), "-".repeat(126)]
}

/// One progress row's values: the move totals by column, the area growth (%), the slacks.
#[derive(Debug, Clone, PartialEq)]
pub struct Row<'a> {
    pub iter: &'a str,
    pub removed: i64,
    pub resized: i64,
    pub inserted: i64,
    pub cloned: i64,
    pub swaps: i64,
    pub area_growth_percent: f64,
    pub wns: f32,
    /// The StTNS column, printed only with the startpoint metrics.
    pub st_tns: Option<f32>,
    pub en_tns: f32,
    pub viol: usize,
    pub worst: &'a str,
}

/// A progress row as `printProgress` / `printFinalProgress` format it: the prefix through WNS,
/// ` | StTNS` when it is shown, then TNS, Viol and the worst pin.
pub fn progress_row(r: &Row<'_>, time_scale: f32) -> String {
    let prefix = format!(
        "{: >9} | {: >7} | {: >7} | {: >8} | {: >6} | {: >5} | {: >+7.1}% | {: >8}",
        r.iter,
        r.removed,
        r.resized,
        r.inserted,
        r.cloned,
        r.swaps,
        r.area_growth_percent,
        delay_as_string(r.wns, 3, time_scale)
    );
    let st = r.st_tns.map_or(String::new(), |t| format!(" | {: >10}", delay_as_string(t, 1, time_scale)));
    format!("{prefix}{st} | {: >10} | {: >6} | {}", delay_as_string(r.en_tns, 1, time_scale), r.viol, r.worst)
}

/// The progress header and row 0 (`printProgress(0, …, '*')`): nothing moved yet, area unchanged.
pub fn row0(endpoints: &[Point], violating_endpoints: usize, startpoints: &[Point], violating_startpoints: &[Point], time_scale: f32) -> Vec<String> {
    row0_with(endpoints, violating_endpoints, startpoints, violating_startpoints, time_scale, false)
}

/// [`row0`]; with `use_startpoints` (the startpoint metrics), StTNS over every startpoint and the
/// Worst column `getWorstPin(true)`: the first violating startpoint of least slack (they are
/// stable-sorted by slack; a strict `<` keeps the first).
pub fn row0_with(endpoints: &[Point], violating_endpoints: usize, startpoints: &[Point], violating_startpoints: &[Point], time_scale: f32, use_startpoints: bool) -> Vec<String> {
    let (wns, worst_end) = worst_slack(endpoints);
    let worst = if use_startpoints { violating_startpoints.first() } else { worst_end };
    let mut lines = progress_header(use_startpoints);
    lines.push(progress_row(
        &Row {
            iter: "0*",
            removed: 0,
            resized: 0,
            inserted: 0,
            cloned: 0,
            swaps: 0,
            area_growth_percent: 0.0,
            wns,
            st_tns: use_startpoints.then(|| startpoint_tns(startpoints)),
            en_tns: total_negative_slack(endpoints),
            viol: violating_endpoints,
            worst: worst.map(|p| p.pin.as_str()).unwrap_or(""),
        },
        time_scale,
    ));
    lines
}

/// The search's endpoints (`Sta::endpoints`, in vertex order) and startpoints (input ports and
/// register outputs that are not clock pins, `walkStartpoints`), each with its slack.
///
/// An endpoint (`Search::isEndpoint`): a vertex with fanin that has timing checks, carries an
/// output delay, or has no fanout. One WITH fanout (an asynchronous reset pin: its recovery check,
/// and the clear arc on to the register's output) ranks by its vertex slack, the ends downstream
/// included, and counts toward the worst and total negative slack by its own ends'
/// (`Search::wnsSlacks`).
pub fn timing_points(g: &vyges_sta::graph::Graph<'_>, search: &vyges_sta::search::Search<'_, '_>, libs: &crate::preamble::Libs, clocks: &std::collections::BTreeSet<usize>) -> Result<(Vec<Point>, Vec<Point>), String> {
    let mut ends = Vec::new();
    let mut starts = Vec::new();
    for (v, vx) in g.vertices.iter().enumerate() {
        let port = vx.lib.is_none();
        // `Search::isEndpoint` (a path delay's internal pins included); an end whose fanout the
        // search still walks is refused — a path delay's internal `-to` pin breaks it.
        if search.is_endpoint(v) {
            ends.push(Point { pin: g.vname(v), slack: search.vertex_slack(v), wns_slack: search.wns_slack(v, true) });
        }
        if clocks.contains(&v) || !vx.is_driver {
            continue;
        }
        let register = vx.cell.as_deref().and_then(|c| libs.link_cell(c)).is_some_and(|c| !c.sequentials.is_empty() || c.has_seq_bank);
        if port || register {
            let slack = search.vertex_slack(v);
            starts.push(Point { pin: g.vname(v), slack, wns_slack: slack });
        }
    }
    Ok((ends, starts))
}

#[cfg(test)]
mod tests {
    /// Rule (`Search::worstSlack`): a slack no nearer than the fuzzy step does not replace the worst,
    /// and an unconstrained endpoint does not count. The read without names gives the list's answer.
    #[test]
    fn the_worst_of_the_slacks_alone_is_the_worst_of_the_points() {
        let sets: [&[f32]; 4] = [&[], &[SLACK_INIT, SLACK_INIT], &[0.3, SLACK_INIT, -0.2, -0.200_000_02, 0.1], &[1e-9, -2e-9, -2e-9]];
        for slacks in sets {
            let points: Vec<Point> = slacks.iter().map(|&s| Point { pin: String::new(), slack: 0.0, wns_slack: s }).collect();
            assert_eq!(worst_of(slacks.iter().copied()).to_bits(), worst_slack(&points).0.to_bits(), "{slacks:?}");
        }
    }

    /// Upstream rule (`Resizer::makeBufferedNet` under `ParasiticsSrc::kNone` returns no tree, and
    /// `estimateWireParasitic` makes nothing): with no estimate the repair is modelled only for a
    /// setup-only legacy run whose `-sequence` holds sizing moves alone.
    #[test]
    fn no_estimate_is_modelled_for_sizing_moves_only() {
        let p = |v: &[&str]| Args::parse(&v.iter().map(|s| s.to_string()).collect::<Vec<_>>()).unwrap();
        assert!(moves_read_no_buffered_net(&p(&["-setup", "-sequence", "vt_swap"]), false, false));
        assert!(moves_read_no_buffered_net(&p(&["-setup", "-sequence", "vt_swap,sizeup,swap"]), false, false));
        assert!(!moves_read_no_buffered_net(&p(&["-setup", "-sequence", "vt_swap,buffer"]), false, false));
        assert!(!moves_read_no_buffered_net(&p(&["-setup"]), false, false), "the default sequence buffers");
        assert!(!moves_read_no_buffered_net(&p(&["-setup", "-sequence", "vt_swap"]), true, false), "a -phases policy");
        assert!(!moves_read_no_buffered_net(&p(&["-setup", "-hold", "-sequence", "vt_swap"]), false, false));
    }

    /// Upstream `proc repair_timing` resolves `-phases` / `-policy` / `-policies` to one value and
    /// counts how many of the three NAMES were given: more than one is `utl::error RSZ 222`. One
    /// name repeated is one key whose last value wins (`parse_key_args` sets the array twice).
    #[test]
    fn more_than_one_phases_alias_is_rsz_0222() {
        let p = |v: &[&str]| Args::parse(&v.iter().map(|s| s.to_string()).collect::<Vec<_>>());
        let e = p(&["-setup", "-phases", "A", "-policy", "B"]).unwrap_err();
        assert!(e.starts_with("RSZ-0222"), "{e}");
        assert!(p(&["-policies", "A", "-phases", "B"]).unwrap_err().starts_with("RSZ-0222"));
        assert_eq!(p(&["-setup", "-phases", "A", "-phases", "B"]).unwrap().phases.as_deref(), Some("B"));
        assert_eq!(p(&["-setup", "-policy", "A"]).unwrap().phases.as_deref(), Some("A"));
    }

    /// Upstream `proc repair_timing` passes `-repair_tns` through `sta::check_percent`: a double
    /// outside [0, 100] is `sta_error 576`, before any work. The bounds themselves are accepted.
    #[test]
    fn repair_tns_outside_0_to_100_is_sta_0576() {
        let p = |v: &[&str]| Args::parse(&v.iter().map(|s| s.to_string()).collect::<Vec<_>>());
        for bad in ["-1", "100.5", "1000"] {
            let e = p(&["-setup", "-repair_tns", bad]).unwrap_err();
            assert_eq!(e, format!("STA-0576: -repair_tns '{bad}' is not between 0 and 100."));
        }
        assert_eq!(p(&["-setup", "-repair_tns", "0"]).unwrap().repair_tns_end_percent, 0.0);
        assert_eq!(p(&["-setup", "-repair_tns", "100"]).unwrap().repair_tns_end_percent, 1.0);
        assert_eq!(p(&["-setup", "-repair_tns", "50"]).unwrap().repair_tns_end_percent, 0.5);
    }

    /// Upstream `sta::parse_key_args`: a key given as the last word, with no value after it, is
    /// `sta_error 560` (`$cmd $key missing value.`), before the command runs.
    #[test]
    fn libraries_as_the_last_word_is_sta_0560() {
        let p = |v: &[&str]| Args::parse(&v.iter().map(|s| s.to_string()).collect::<Vec<_>>());
        assert_eq!(p(&["-setup", "-libraries"]).unwrap_err(), "STA-0560: repair_timing -libraries missing value.");
        assert!(p(&["-setup", "-libraries", "lib"]).is_ok());
    }

    /// Rule (Resizer.tcl `repair_timing`, OpenROAD #12428): `-libraries` warns RSZ-0063 after the
    /// keys are parsed; its value is ignored. Without it, no line.
    /// Rule (`resolvePathGroupName` / `PathGroupFilter`, OpenROAD #12376): a group the SDC names
    /// that is no built-in one is a user group; a built-in name stays built-in.
    #[test]
    fn a_name_the_sdc_defines_is_a_user_group() {
        assert!(is_sdc_user_group("critical", &["critical", "core_clk"]));
        assert!(is_sdc_user_group("core_clk", &["critical", "core_clk"]));
        assert!(!is_sdc_user_group("bogus", &["critical"]));
        assert!(!is_sdc_user_group("reg2reg", &["reg2reg"]));
    }

    #[test]
    fn libraries_warns_rsz_0063() {
        let p = |v: &[&str]| Args::parse(&v.iter().map(|s| s.to_string()).collect::<Vec<_>>()).unwrap();
        assert_eq!(libraries_warning(&p(&["-setup", "-libraries", "lib"])).as_deref(), Some("[WARNING RSZ-0063] -libraries is deprecated and its value is ignored."));
        assert_eq!(libraries_warning(&p(&["-setup"])), None);
    }

    /// Upstream rule (`proc repair_timing`, OpenROAD #12180): `-repair_power` alone runs neither
    /// setup nor hold; with `-recover_power` it is RSZ-3273; `-vt_budget` without it warns
    /// RSZ-3274 and the setup and hold defaults stand.
    #[test]
    fn repair_power_flags_select_the_runs_and_their_diagnostics() {
        let p = |v: &[&str]| Args::parse(&v.iter().map(|s| s.to_string()).collect::<Vec<_>>()).unwrap();
        let a = p(&["-repair_power", "-vt_budget", "*_SL 3"]);
        assert!(a.repair_power && !a.setup && !a.hold);
        assert_eq!(a.vt_budget.as_deref(), Some("*_SL 3"));
        assert_eq!(repair_power_arg_lines(&a), Ok(Vec::new()));
        let e = repair_power_arg_lines(&p(&["-recover_power", "10", "-repair_power"])).unwrap_err();
        assert_eq!(e.1, "[ERROR RSZ-3273] -recover_power and -repair_power cannot be used together.");
        let a = p(&["-setup", "-vt_budget", "*_SL 3"]);
        assert!(a.setup && !a.hold && !a.repair_power);
        assert_eq!(repair_power_arg_lines(&a).unwrap(), ["[WARNING RSZ-3274] -vt_budget has no effect without -repair_power."]);
        let a = p(&["-vt_budget", "x 1"]);
        assert!(a.setup && a.hold);
    }

    /// Rule (`moveTypeFromString`, OpenROAD #12418 at the b6cfa691 pin): an unknown `-sequence`
    /// word is `[ERROR RSZ-3282] -sequence: Invalid move type: <word>.` (it was an uncoded
    /// exception), the word as given.
    #[test]
    fn an_unknown_sequence_word_is_rsz_3282() {
        assert_eq!(parse_move_sequence("sizeup,bogus").unwrap_err(), "[ERROR RSZ-3282] -sequence: Invalid move type: bogus.");
        let p = |v: &[&str]| Args::parse(&v.iter().map(|s| s.to_string()).collect::<Vec<_>>());
        assert_eq!(p(&["-setup", "-sequence", "Bogus"]).unwrap_err(), "[ERROR RSZ-3282] -sequence: Invalid move type: Bogus.");
    }

    /// `moveTypeFromString` (upstream 94811999d3): `sizedown` is SizeDownFanout, as `size_down` and
    /// `size_down_fanout` are.
    #[test]
    fn sizedown_is_an_alias_of_size_down() {
        assert_eq!(parse_move_sequence("sizeup,sizedown").unwrap(), vec![Move::SizeUp, Move::SizeDownFanout]);
        assert_eq!(parse_move_sequence("SizeDown size_down").unwrap(), vec![Move::SizeDownFanout, Move::SizeDownFanout]);
    }

    use super::*;

    /// `Resizer::isPlacedNet` (upstream f60847a4c5): `!placed_net_ || placed_net_(net)`. Only
    /// global placement's repair installs the predicate (`-vyges_placed_nets`); without it every
    /// net passes, under it a net of a signal type the placer skips is turned away.
    #[test]
    fn the_placed_net_predicate_is_installed_only_by_its_flag() {
        assert!(!Args::parse(&["-setup".into()]).unwrap().placed_nets);
        let a = Args::parse(&["-setup".into(), "-vyges_placed_nets".into()]).unwrap();
        assert!(a.placed_nets);
        let mut info = crate::timing::NetInfo::default();
        info.unplaced_sig_type.insert("scan_en".to_string());
        assert!(crate::timing::is_placed_net(&info, "scan_en", false), "no predicate: every net");
        assert!(!crate::timing::is_placed_net(&info, "scan_en", a.placed_nets));
        assert!(crate::timing::is_placed_net(&info, "n1", a.placed_nets));
    }

    /// Rule (`resolvePathGroupName`, `findPathGroupType`, `pathGroupNames`): only the five names
    /// are groups, matched exactly; any other warns RSZ-0227, listing them in that order, and
    /// restricts nothing. No `-path_group`: no group, no line.
    #[test]
    fn an_unknown_path_group_warns_and_restricts_nothing() {
        let a = Args::parse(&["-setup".into(), "-path_group".into(), "bogus".into()]).unwrap();
        assert_eq!(a.path_group.as_deref(), Some("bogus"));
        let (g, lines) = resolve_path_group(a.path_group.as_deref());
        assert_eq!(g, None);
        assert_eq!(
            lines,
            ["[WARNING RSZ-0227] Unknown -path_group 'bogus'. Valid path groups are reg2reg, in2reg, reg2out, in2out, gated_clock or a group the SDC defines with group_path. Timing optimization is not restricted to a path group."]
        );
        assert_eq!(resolve_path_group(Some("Reg2reg")).0, None);
        for n in PATH_GROUP_NAMES {
            assert_eq!(resolve_path_group(Some(n)), (Some(n), Vec::new()));
        }
        assert_eq!(resolve_path_group(None), (None, Vec::new()));
    }

    /// Rule (proc repair_timing, Resizer.tcl): `-skip_crpr` disables CRPR for the repair
    /// (`sta::set_crpr_enabled 0` around `repair_setup` / `repair_hold`, the entry setting
    /// restored in `finally`), logging RSZ-0225 / RSZ-0226. Its witness is the rt case
    /// `repair_timing_crpr` (setup and hold steps exact, slacks taken with CRPR off under
    /// `set_timing_derate -early 0.9 -late 1.1`).
    #[test]
    fn effort_is_read_and_warns_without_parallel_eval() {
        // Upstream repair_timing: -effort low|medium|high (repairEffortFromString; else RSZ-3242),
        // default high; RSZ-3244 when -phases (toupper, lsearch -exact) has no PARALLEL_EVAL.
        let a = Args::parse(&["-setup".into(), "-phases".into(), "parallel_eval".into(), "-effort".into(), "low".into()]).unwrap();
        assert_eq!(a.effort, Some(Effort::Low));
        assert_eq!(effort_warning(&a), None, "upper-cased before the search");
        let b = Args::parse(&["-setup".into(), "-effort".into(), "medium".into()]).unwrap();
        assert_eq!(b.effort, Some(Effort::Medium));
        assert_eq!(effort_warning(&b).as_deref(), Some("[WARNING RSZ-3244] -effort has no effect unless -phases lists PARALLEL_EVAL."));
        let c = Args::parse(&["-setup".into(), "-phases".into(), "PARALLEL_EVAL_X".into(), "-effort".into(), "high".into()]).unwrap();
        assert!(effort_warning(&c).is_some(), "an exact list element, not a substring");
        assert_eq!(effort_warning(&Args::parse(&["-setup".into()]).unwrap()), None);
        assert!(Args::parse(&["-effort".into(), "max".into()]).unwrap_err().contains("RSZ-3242"));
    }

    #[test]
    fn skip_crpr_is_read_not_refused() {
        assert!(Args::parse(&["-setup".into(), "-skip_crpr".into()]).unwrap().skip_crpr);
        assert!(!Args::parse(&["-setup".into()]).unwrap().skip_crpr);
    }

    fn p(pin: &str, slack: f32) -> Point {
        Point { pin: pin.into(), slack, wns_slack: slack }
    }

    /// Rules (proc repair_timing, buildMainMoveSequence): neither flag means both; the default
    /// sequence drops what a -skip names; an explicit -sequence keeps its own order.
    /// Rule (Sta::slack over every scene's paths): the least, the earlier scene on a tie.
    #[test]
    fn a_points_slack_is_the_least_over_scenes() {
        let fast = vec![p("a", -1.0), p("b", 2.0)];
        let slow = vec![p("b", -3.0), p("a", -2.0)];
        let m = least_over_scenes(vec![&fast, &slow]).unwrap();
        assert_eq!(m, vec![p("a", -2.0), p("b", -3.0)]);
    }

    #[test]
    fn the_move_sequence_follows_the_flags() {
        let a = Args::parse(&["-setup".into(), "-skip_pin_swap".into(), "-skip_gate_cloning".into()]).unwrap();
        assert!(a.setup && !a.hold);
        let names: Vec<&str> = move_sequence(&a, false).iter().map(|m| m.name()).collect();
        assert_eq!(names, ["UnbufferMove", "SizeUpMove", "BufferMove", "SplitLoadMove"]);
        let both = Args::parse(&[]).unwrap();
        assert!(both.setup && both.hold);
        let s = Args::parse(&["-sequence".into(), "size_down_fanout sizeup".into()]).unwrap();
        assert_eq!(move_sequence(&s, false), [Move::SizeDownFanout, Move::SizeUp]);
        assert_eq!(parse_move_sequence("size").unwrap(), [Move::SizeUp, Move::SizeDownFanout]);
    }

    /// Rule (`SetupReroutePolicy::buildMainMoveSequence` overrides the base's): a REROUTE first
    /// phase logs and runs RerouteMove alone; REROUTE later in the list leaves the first phase's
    /// sequence, and `-sequence reroute` under LEGACY is the base's own list.
    #[test]
    fn a_reroute_first_phase_has_its_own_sequence() {
        let a = Args::parse(&["-setup".into(), "-phases".into(), "REROUTE".into(), "-sequence".into(), "sizeup".into()]).unwrap();
        assert_eq!(move_sequence(&a, true), [Move::Reroute]);
        let later = Args::parse(&["-setup".into(), "-phases".into(), "LEGACY REROUTE".into()]).unwrap();
        assert_eq!(move_sequence(&later, false).first(), Some(&Move::Unbuffer));
        let legacy = Args::parse(&["-setup".into(), "-phases".into(), "LEGACY".into(), "-sequence".into(), "reroute".into()]).unwrap();
        assert_eq!(move_sequence(&legacy, false), [Move::Reroute]);
    }

    /// Rule (SdcNetwork::staToSdc, what an endpoint vertex's name prints): a lone escape drops, an
    /// escaped escape stays.
    #[test]
    fn sdc_names_drop_lone_escapes() {
        assert_eq!(sta_to_sdc(r"dpath.a_reg.out\[7\]$_DFFE_PP_/D"), "dpath.a_reg.out[7]$_DFFE_PP_/D");
        assert_eq!(sta_to_sdc(r"a\\b"), r"a\\b");
        assert_eq!(sta_to_sdc(r"x\"), "x");
    }

    /// Rule (dbNetwork::stripParentPrefix): the last unescaped `/` splits; an escaped one does not.
    #[test]
    fn the_parent_prefix_strips_at_the_last_unescaped_slash() {
        assert_eq!(strip_parent_prefix("u1/u16"), "u16");
        assert_eq!(strip_parent_prefix("u16"), "u16");
        assert_eq!(strip_parent_prefix("a/b\\/c"), "b\\/c");
        assert_eq!(network_name("u1/u16", false), "u1/u16");
    }

    /// Rule (Unit::asString): INF past 1e29, and a value under 1e-6 in the unit prints as 0 —
    /// never `-0.000`.
    #[test]
    fn a_delay_prints_inf_and_never_negative_zero() {
        assert_eq!(delay_as_string(1e30, 3, 1e-9), "INF");
        assert_eq!(delay_as_string(-1e30, 3, 1e-9), "-INF");
        assert_eq!(delay_as_string(-1e-16, 3, 1e-9), "0.000");
        assert_eq!(delay_as_string(-0.0004e-9, 3, 1e-9), "-0.000");
        assert_eq!(delay_as_string(-0.088e-9, 3, 1e-9), "-0.088");
    }

    /// Rule (fmt `{}` on a float): shortest round-trip digits; fixed for exponents -4..6, else
    /// exponent form with a sign and two digits. Values from the reference's debug lines.
    #[test]
    fn floats_print_as_fmt_does() {
        assert_eq!(fmt_float(1.3929026e-10), "1.3929026e-10");
        assert_eq!(fmt_float(6.073e-14), "6.073e-14");
        assert_eq!(fmt_float(10.0), "10");
        assert_eq!(fmt_float(0.0001), "0.0001");
        assert_eq!(fmt_float(0.00001), "1e-05");
        assert_eq!(fmt_float(-2.5e-11), "-2.5e-11");
        assert_eq!(fmt_float(1.0e7), "1e+07");
        assert_eq!(fmt_float(0.0), "0");
    }

    /// Rule (prepareForPhasePipeline): RSZ-0099 repairs max(int(N × pct), 1) endpoints.
    #[test]
    fn the_summary_names_what_will_be_repaired() {
        let l = preamble(&[Move::SizeUp], 4, 1.0, None);
        assert_eq!(l[0], "[INFO RSZ-0100] Repair move sequence: SizeUpMove ");
        assert_eq!(l[2], "[INFO RSZ-0099] Repairing 4 out of 4 (100.00%) violating endpoints...");
        assert_eq!(preamble(&[], 3, 0.1, None)[2], "[INFO RSZ-0099] Repairing 1 out of 3 (10.00%) violating endpoints...");
        assert_eq!(preamble(&[], 0, 1.0, Some("LEGACY"))[1], "[INFO RSZ-0098] No setup violations found");
        // RSZ-0221 only after a violation summary (`prepareForPhasePipeline` returns before it).
        assert_eq!(preamble(&[], 2, 1.0, Some("LEGACY"))[3], "[INFO RSZ-0221] Using custom phase sequence: LEGACY");
        assert_eq!(preamble(&[], 0, 1.0, Some("LEGACY")).len(), 2);
    }

    /// Rules (worstSlack, collectViolating*): the FIRST strictly worse endpoint wins a tie; the
    /// violators keep the timer's order among equal slacks.
    #[test]
    fn ties_keep_the_timers_order() {
        let ends = [p("a/D", -1e-10), p("b/D", -3e-10), p("c/D", -3e-10), p("d/D", 1e-10)];
        assert_eq!(worst_slack(&ends).1.unwrap().pin, "b/D");
        let v = collect_violating(&ends, 0.0);
        assert_eq!(v.iter().map(|x| x.pin.as_str()).collect::<Vec<_>>(), ["b/D", "c/D", "a/D"]);
        let row = row0(&ends, 3, &[], &[], 1e-9);
        assert_eq!(row[3], "       0* |       0 |       0 |        0 |      0 |     0 |    +0.0% |   -0.300 |       -0.7 |      3 | b/D");
    }

    /// Rules (`printProgressHeader`, `printProgress`, `getOverallStartpointTns`): without the
    /// startpoint metrics the table has no StTNS column and its last header reads `Endpoint`;
    /// with them, StTNS sums EVERY startpoint's negative slack in walk order — a startpoint with
    /// slack between 0 and the margin adds nothing, the order is the walk's, not the slack sort's.
    #[test]
    fn the_progress_table_shows_sttns_only_for_startpoint_phases() {
        assert_eq!(progress_header(false)[1].trim_end(), "          | Buffers |  Gates  | Buffers  |  Gates | Swaps |          |          |            | Endpts | Endpoint");
        assert!(progress_header(true)[0].contains("|   StTNS    |    TNS     |"));
        let ends = [p("a/D", -3e-10)];
        let starts = [p("in1", 1e-10), p("r1/Q", -1e-10), p("r2/Q", -2e-10)];
        let violating = collect_violating(&starts, 0.0);
        let row = row0_with(&ends, 1, &starts, &violating, 1e-9, true);
        assert_eq!(row[3], "       0* |       0 |       0 |        0 |      0 |     0 |    +0.0% |   -0.300 |       -0.3 |       -0.3 |      1 | r2/Q");
        assert_eq!(startpoint_tns(&starts), -1e-10f32 + -2e-10f32);
    }

    /// Rules (`Optimizer::run`): an empty list errors with RSZ-0223; an unknown FIRST phase with
    /// RSZ-0217 (text from the reference's repair_setup_invalid_phase.ok at 4155ac3); tokens split on space
    /// and tab only.
    #[test]
    fn phase_plans() {
        assert!(matches!(phase_plan(" "), PhasePlan::Error { code: "RSZ-0223", .. }));
        let PhasePlan::Error { line, .. } = phase_plan("BAD_PHASE WNS") else { panic!() };
        assert_eq!(line, "[ERROR RSZ-0217] Unknown phase name 'BAD_PHASE'. Valid phase names are: LEGACY, WNS, WNS_PATH, WNS_CONE, TNS, ENDPOINT_FANIN, STARTPOINT_FANOUT, LAST_GASP, CRIT_VT_SWAP, CAPTURE_VT_SWAP, REROUTE, GLOBAL_SIZING, PARALLEL_EVAL (experimental)");
        assert_eq!(phase_plan("WNS_PATH BAD_PHASE LAST_GASP"), PhasePlan::LegacyPreamble { startpoints: false });
        assert_eq!(phase_plan("LEGACY"), PhasePlan::Legacy);
        assert_eq!(phase_plan("\tLEGACY "), PhasePlan::Legacy);
        assert_eq!(phase_plan("GLOBAL_SIZING"), PhasePlan::GlobalSizing);
        assert_eq!(phase_plan("GLOBAL_SIZING LEGACY"), PhasePlan::Other);
        // Upstream c4fef946416 removed the MT1, MEASURED_VT_SWAP and LEGACY_MT policies: their
        // tokens are unknown phases now (RSZ-0217 as the first phase), and LEGACY_MT no longer
        // counts as legacy-compatible (no implicit CRIT_VT_SWAP after it).
        // Upstream 32b4e4d06d7: PARALLEL_EVAL is a known phase (its own policy, no legacy
        // preamble, no implicit CRIT_VT_SWAP), and both error lists end with it.
        assert_eq!(phase_plan("PARALLEL_EVAL"), PhasePlan::ParallelEval);
        assert_eq!(phase_plan("PARALLEL_EVAL LEGACY"), PhasePlan::Other);
        assert_eq!(phase_names(Some("PARALLEL_EVAL")), vec!["PARALLEL_EVAL"]);
        assert!(!phases_modelled("LEGACY PARALLEL_EVAL"));
        let PhasePlan::Error { line, .. } = phase_plan("") else { panic!("empty list") };
        assert!(line.ends_with("REROUTE, GLOBAL_SIZING, PARALLEL_EVAL (experimental)"), "{line}");
        for gone in ["MT1", "MEASURED_VT_SWAP", "LEGACY_MT"] {
            let PhasePlan::Error { code, line } = phase_plan(gone) else { panic!("{gone}") };
            assert_eq!((code, line.contains(&format!("Unknown phase name '{gone}'"))), ("RSZ-0217", true), "{gone}");
            assert_eq!(phase_names(Some(gone)), vec![gone.to_string()], "{gone}");
        }
        assert_eq!(phase_plan("WNS LEGACY LAST_GASP"), PhasePlan::LegacyPreamble { startpoints: false });
        assert_eq!(phase_plan("STARTPOINT_FANOUT"), PhasePlan::LegacyPreamble { startpoints: true });
    }

    /// Rule (`appendImplicitCritVtSwapForLegacyPhases`): the default list, and any list with a
    /// legacy-compatible phase, ends with CRIT_VT_SWAP unless it names one.
    #[test]
    fn phase_lists() {
        assert_eq!(phase_names(None), vec!["LEGACY", "LAST_GASP", "CRIT_VT_SWAP"]);
        assert_eq!(phase_names(Some("WNS LEGACY LAST_GASP")), vec!["WNS", "LEGACY", "LAST_GASP", "CRIT_VT_SWAP"]);
        assert_eq!(phase_names(Some("CRIT_VT_SWAP WNS")), vec!["CRIT_VT_SWAP", "WNS"]);
        assert_eq!(phase_names(Some("GLOBAL_SIZING")), vec!["GLOBAL_SIZING"]);
        assert!(phases_modelled("WNS LEGACY LAST_GASP"));
        assert!(phases_modelled("TNS"));
        assert!(phases_modelled("ENDPOINT_FANIN STARTPOINT_FANOUT"));
        assert!(!phases_modelled("WNS_CONE"));
        // Upstream rule (`Optimizer::run` makes each phase's policy as the loop reaches it): an
        // unknown name ends the call there (RSZ-0217) after the phases before it ran, so what
        // follows it is never read. Witness: repair_setup_invalid_phase call 2.
        assert!(phases_modelled("WNS_PATH BAD_PHASE LAST_GASP"));
        assert!(phases_modelled("WNS_PATH BAD_PHASE WNS_CONE"));
        assert!(!phases_modelled("WNS_CONE BAD_PHASE"), "a known unmodelled phase before it still runs");
    }

    /// Rule (`dbNetwork::name(Net*)`): the module prefix of the net's first output driver is
    /// removed; a driver at the top, or none, leaves the hierarchical name whole (the reference's
    /// `u_mid2/l3_out` driven from the top).
    #[test]
    fn db_net_names() {
        assert_eq!(db_net_name("u_mid2/l3_out", Some("u_mid2/buf0/Z"), true), "l3_out");
        assert_eq!(db_net_name("u_mid2/l3_out", Some("l3/Z"), true), "u_mid2/l3_out");
        assert_eq!(db_net_name("u_mid2/l3_out", None, true), "u_mid2/l3_out");
        assert_eq!(db_net_name("n1", Some("u_mid2/buf1/Z"), true), "n1");
        assert_eq!(db_net_name("u_mid2/l3_out", Some("u_mid2/buf0/Z"), false), "u_mid2/l3_out");
    }
}
