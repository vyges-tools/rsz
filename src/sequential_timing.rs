//! `SequentialTimingEstimator` (OpenROAD #12554): a flip-flop swap scored on every setup timing
//! point of the cell — the setup checks of its constrained inputs and the setup paths its outputs
//! launch — captured from the timer once (`prepare`), then each candidate cell replayed from the
//! Liberty tables alone (`estimate`): its input capacitances move the drivers of its input nets,
//! its clock-to-output arcs move the paths it launches, and its check tables move the margins.
//! The score is the change of the cell's worst setup slack or, when that does not drop, the
//! target's own gain bounded by the change of the points' summed negative slack.
//!
//! The functions are the reference's, in its order. `prepare` reads every scene's graph and
//! search after a timer update; `estimate` reads only the libraries and the prepared state.

use std::collections::{BTreeSet, HashMap};

use vyges_sta::graph::{EdgeKind, Graph, NetParasitics};
use vyges_sta::liberty::{ArcSet, Cell, Direction, Model, Role, FALL, MAX, RISE};
use vyges_sta::netlist::Conn;
use vyges_sta::search::{CheckEnd, Path, Search};
use vyges_sta::table::{AxisVar, Table};

use crate::delay_estimator::{arc_sets_for_ref_ports, fanin_side_loss, find_matching_arc, gate_delay_and_slew, min_max_compare, ContextOptions, FaninSideLoadOptions, FaninSideNet, OutputSlewMergeArc, PathPin, Reader};
use crate::preamble::Libs;

/// A check the estimator cannot model is skipped when its slack is at least this: a cell swap
/// moves a check margin by a few picoseconds at most (`kUnscoredCheckSlackGuard`).
pub const UNSCORED_CHECK_SLACK_GUARD: f32 = 25.0e-12;
/// A worst slack that moves by less than this is unchanged (`kWorstSlackTolerance`).
pub const WORST_SLACK_TOLERANCE: f64 = 1.0e-15;

/// A gate timing model: the arc (set, arc) of a scene cell.
#[derive(Debug, Clone, PartialEq)]
pub struct GateModelRef {
    pub scene: usize,
    pub cell: String,
    pub set: usize,
    pub arc: usize,
}

/// A check timing model: the check arc (set, arc) of a scene cell.
pub type CheckModelRef = GateModelRef;

/// `PinDriver`: what drives a prepared pin, which decides how its timing moves with the input
/// capacitance a candidate connects to the pin's net.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum PinDriver {
    /// No driver model: the timing holds only for an unchanged load.
    #[default]
    Unmodeled,
    /// An ideal clock: the timing never moves.
    IdealClock,
    /// A gate: its table models replay the load change.
    Gate,
    /// A top-level port: its drive resistance moves the arrival with the load; the slew stays.
    TopLevelPort,
    /// An output of the flip-flop itself: each candidate's clock-to-output model replays it.
    OwnClkToQ,
}

impl PinDriver {
    /// The printer's name.
    pub fn name(self) -> &'static str {
        match self {
            PinDriver::Unmodeled => "unmodeled",
            PinDriver::IdealClock => "ideal",
            PinDriver::Gate => "gate",
            PinDriver::TopLevelPort => "port",
            PinDriver::OwnClkToQ => "own",
        }
    }
}

/// The numbers of a driver's stage that the estimates replay (`DelayStageState`'s).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct DriverStage {
    pub input_slew: f32,
    pub load_cap: f32,
    pub current_model_delay: f32,
    pub current_model_slew: f32,
    pub output_slew_merge_arcs: Vec<OutputSlewMergeArc>,
}

/// `PreparedPinTiming`: the timing at a pin of the flip-flop and the models that replay it for
/// each candidate.
#[derive(Debug, Clone, PartialEq)]
pub struct PreparedPinTiming {
    /// `min_max`; none for a timing never prepared (the printer's `-`).
    pub mm: Option<usize>,
    pub driver: PinDriver,
    /// `Gate` and `OwnClkToQ`: the driver's stage at the current load.
    pub driver_stage: DriverStage,
    /// `Gate`: the stage arc's model, then each slew merge arc's.
    pub driver_gate_models: Vec<Option<GateModelRef>>,
    /// `OwnClkToQ`: each candidate's clock-to-output model, in candidate order.
    pub candidate_clk_to_q_models: Vec<Option<GateModelRef>>,
    pub candidate_connected_input_caps: Vec<f32>,
    pub current_connected_input_cap: f32,
    pub slew: f32,
    pub delay_derate: f32,
    /// `TopLevelPort`: the port's drive resistance.
    pub port_drive_resistance: f32,
}

impl Default for PreparedPinTiming {
    fn default() -> Self {
        PreparedPinTiming {
            mm: None,
            driver: PinDriver::Unmodeled,
            driver_stage: DriverStage::default(),
            driver_gate_models: Vec::new(),
            candidate_clk_to_q_models: Vec::new(),
            candidate_connected_input_caps: Vec::new(),
            current_connected_input_cap: 0.0,
            slew: 0.0,
            delay_derate: 1.0,
            port_drive_resistance: 0.0,
        }
    }
}

/// `PreparedSetupHoldCheck`.
#[derive(Debug, Clone, PartialEq)]
pub struct PreparedSetupHoldCheck {
    pub mm: usize,
    pub data: PreparedPinTiming,
    pub clock: PreparedPinTiming,
    /// A data input the flip-flop drives itself: the clock input on the launch side of that path.
    pub own_launch_clock: Option<PreparedPinTiming>,
    pub clock_check_slew_input: Option<PreparedPinTiming>,
    pub candidate_check_models: Vec<Option<CheckModelRef>>,
    pub related_out_cap: f32,
    pub baseline_check_margin: f32,
    pub check_derate: f32,
    pub baseline_slack: f64,
    pub setup: bool,
    /// A path-delay end that ignores clock latency: the capture clock's arrival is not in its
    /// required time.
    pub ignore_clock_latency: bool,
    /// A setup check of a capture-cell target's endpoint, one of the target's own points.
    pub gain_check: bool,
}

/// `PreparedLaunch`: one timed setup path an output of the flip-flop launches.
#[derive(Debug, Clone, PartialEq)]
pub struct PreparedLaunch {
    pub baseline_slack: f64,
    pub output_pin: String,
    pub launch_clock: PreparedPinTiming,
    /// `Unmodeled` (never prepared) for a path segmented at the output.
    pub clk_to_q: PreparedPinTiming,
}

/// `FlipFlopKind`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FlipFlopKind {
    /// The single-bit flip-flop that launches a path-driver target's path.
    LaunchCell,
    /// The single-bit flip-flop that captures a capture-cell target's endpoint.
    CaptureCell,
    /// A register bank, nominated by either kind of target.
    Bank,
}

impl FlipFlopKind {
    /// The enum's value, as the printer gives it.
    pub fn index(self) -> u8 {
        match self {
            FlipFlopKind::LaunchCell => 0,
            FlipFlopKind::CaptureCell => 1,
            FlipFlopKind::Bank => 2,
        }
    }
}

/// `SideSlackRules`: the side slack floor of the path-driver moves and the setup slack the repair
/// aims for.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SideSlackRules {
    pub side_slack_floor: f32,
    pub side_floor_margin: f32,
    pub fanin_side_loss_weight: f32,
    /// The flip-flop estimator counts a point below this slack as failing.
    pub slack_margin: f32,
}

impl Default for SideSlackRules {
    fn default() -> Self {
        SideSlackRules { side_slack_floor: f32::NEG_INFINITY, side_floor_margin: 1.0, fanin_side_loss_weight: 1.0, slack_margin: 0.0 }
    }
}

impl SideSlackRules {
    /// `sideSlackFloor(gain)`.
    pub fn side_slack_floor_for(&self, gain: f32) -> f32 {
        self.side_slack_floor - self.side_floor_margin * gain.max(0.0)
    }
}

/// `InputNetLoads`: the other loads of a swapped cell's input nets, and each candidate's cell in
/// the scene (by name, with the scene) whose input capacitances slow their drivers.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct InputNetLoads {
    pub side_nets: Vec<FaninSideNet>,
    pub scene: usize,
    pub candidate_scene_cells: Vec<Option<String>>,
}

/// `SequentialTimingEstimator` with its `PreparedFlipFlopTiming`.
#[derive(Debug, Clone, PartialEq)]
pub struct SequentialTimingEstimator {
    pub kind: FlipFlopKind,
    /// The candidates in the reference's `std::set<LibertyCell*>` order, approximated by library
    /// read order, then the cell's place in its library file (see [`candidate_cells`]).
    pub candidates: Vec<String>,
    pub checks: Vec<PreparedSetupHoldCheck>,
    pub prepare_failure: &'static str,
    pub rules: SideSlackRules,
    pub launches: Vec<PreparedLaunch>,
    /// A path-driver target's output: the paths it launches are the target's.
    pub target_pin: Option<String>,
    pub input_nets: InputNetLoads,
    pub keeps_output_limits: Vec<bool>,
    pub side_pins: Vec<String>,
    /// The constrained pins, the timed outputs and the gain pin, once the checks were prepared
    /// (the printer's `spins` line).
    pub prepared_pins: Option<(Vec<String>, Vec<String>, Option<String>)>,
}

/// `SequentialTimingEstimator::Result`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SequentialResult {
    pub legal: bool,
    /// The score, in seconds.
    pub gain: f32,
    /// The change of the worst setup slack over the cell's timing points.
    pub worst_gain: f32,
    /// The change of the worst setup slack at the target's own points.
    pub target_gain: f32,
    pub reason: &'static str,
}

impl SequentialResult {
    fn reject(reason: &'static str) -> SequentialResult {
        SequentialResult { legal: false, gain: 0.0, worst_gain: 0.0, target_gain: 0.0, reason }
    }
}

/// What `prepare` reads: the libraries, every scene's graph, search and parasitics, and what the
/// driver's `buildContext` needs (the equivalent cells, the dont_use list, pin ids, master pins),
/// and the constraints' limits.
pub struct Timer<'a, 's, 'g> {
    pub libs: &'a Libs,
    pub gs: &'a [Graph<'g>],
    pub ss: &'a [Search<'s, 'g>],
    pub parasitics: &'a dyn Fn(usize) -> &'a HashMap<String, NetParasitics>,
    pub equiv: &'a crate::sizing::EquivCells,
    pub dont_use: &'a BTreeSet<String>,
    pub clock_pins: &'a [BTreeSet<usize>],
    pub pin_id: &'a HashMap<String, u64>,
    pub master_pins: &'a HashMap<String, Vec<String>>,
    pub limits: &'a crate::timing::Limits,
    /// `Sta::slack(vertex[, rf], max)` over the scenes, of a vertex of that scene's graph.
    pub slack: &'a dyn Fn(usize, usize, Option<usize>) -> f32,
}

/// The target `prepare` scores: the instance, its cell, the pin naming it (a path-driver
/// target's output, or the output naming a capture-cell target), and a capture-cell target's
/// endpoint and scene.
pub struct TargetView<'t> {
    pub inst: &'t str,
    pub cell: &'t str,
    pub pin: &'t str,
    pub capture_cell: bool,
    pub endpoint_pin: &'t str,
    pub scene: Option<usize>,
}

/// `RegisterOutputReject`: why an output of a cell is not an edge-triggered register output
/// (`None` when it is). Decided from the cell's timing arcs, not its statetables.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RegisterOutputReject {
    None,
    NoCellOrOutput,
    ClockGate,
    LatchGroup,
    LatchArc,
    TransparentDataArc,
    NoClkToQ,
}

impl RegisterOutputReject {
    /// `registerOutputRejectName`: the label the debug output prints.
    pub fn name(self) -> &'static str {
        match self {
            RegisterOutputReject::None => "none",
            RegisterOutputReject::NoCellOrOutput => "no_cell_or_output",
            RegisterOutputReject::ClockGate => "clock_gate",
            RegisterOutputReject::LatchGroup => "latch_group",
            RegisterOutputReject::LatchArc => "latch_arc",
            RegisterOutputReject::TransparentDataArc => "transparent_data_arc",
            RegisterOutputReject::NoClkToQ => "no_clk_to_q",
        }
    }
}

/// `TimingRole::genericRole` of the roles read with arcs: a latch enable-to-output arc is a
/// clock-to-output arc, recovery and removal are setup and hold; the others are their own.
fn generic_role(role: Role) -> Role {
    match role {
        Role::LatchEnToQ => Role::RegClkToQ,
        Role::Recovery => Role::Setup,
        Role::Removal => Role::Hold,
        r => r,
    }
}

/// `registerOutputRejectReason(cell, output)`: a clock gate, or a cell with a latch group, has no
/// register output. Otherwise the arcs into the output decide: a latch arc rejects it, an arc
/// from an input that a setup or hold check constrains (other than a check or a preset/clear arc)
/// makes it transparent, and without a clock-to-output arc it is no register output. The roles
/// are compared after their generic mapping, under which a latch enable arc counts as
/// clock-to-output.
pub fn register_output_reject_reason(cell: Option<&Cell>, output: Option<&str>) -> RegisterOutputReject {
    let (Some(cell), Some(output)) = (cell, output) else { return RegisterOutputReject::NoCellOrOutput };
    if cell.is_clock_gate {
        return RegisterOutputReject::ClockGate;
    }
    if cell.sequentials.iter().any(|(_, is_register, _)| !is_register) {
        return RegisterOutputReject::LatchGroup;
    }
    // The constrained data inputs: the ports a setup or hold check (exactly, not recovery or
    // removal) lands on.
    let data_ports: BTreeSet<&str> = cell.arc_sets.iter().filter(|s| matches!(s.role, Role::Setup | Role::Hold)).map(|s| s.to.as_str()).collect();
    let mut has_clock_to_q = false;
    for set in cell.arc_sets.iter().filter(|s| s.to == output) {
        let role = generic_role(set.role);
        if matches!(role, Role::LatchEnToQ | Role::LatchDtoQ) {
            return RegisterOutputReject::LatchArc;
        }
        if role == Role::RegClkToQ {
            has_clock_to_q = true;
        } else if !role.is_timing_check() && role != Role::RegSetClr && data_ports.contains(set.from.as_str()) {
            return RegisterOutputReject::TransparentDataArc;
        }
    }
    if has_clock_to_q { RegisterOutputReject::None } else { RegisterOutputReject::NoClkToQ }
}

/// `isRegisterOutput`.
pub fn is_register_output(cell: Option<&Cell>, output: Option<&str>) -> bool {
    register_output_reject_reason(cell, output) == RegisterOutputReject::None
}

/// `SequentialTimingEstimator::isFlipFlop`: a cell that stores a bit (sequential groups or a
/// statetable) whose output bits are each a register output or have no clock-to-output arc, with
/// at least one register output. A statetable register therefore counts; a latch, a clock gate or
/// a transparent output does not.
pub fn is_flip_flop(cell: Option<&Cell>) -> bool {
    let Some(c) = cell else { return false };
    if c.sequentials.is_empty() && !c.has_statetable {
        return false;
    }
    let mut has_register_output = false;
    for port in c.ports.iter().filter(|p| matches!(p.direction, Direction::Output | Direction::Tristate | Direction::Bidirect)) {
        match register_output_reject_reason(Some(c), Some(&port.name)) {
            RegisterOutputReject::None => has_register_output = true,
            RegisterOutputReject::NoClkToQ => {}
            _ => return false,
        }
    }
    has_register_output
}

/// `RepairTargetCollector::isCaptureCellPin` for the cell's `port`: a flip-flop or register bank,
/// not a clock gate (its swap would move every register it gates), with a Liberty setup check
/// (exactly setup, not recovery) into the port.
pub fn is_capture_cell_port(cell: &Cell, port: &str) -> bool {
    !cell.is_clock_gate && is_flip_flop(Some(cell)) && cell.arc_sets.iter().any(|s| s.to == port && s.role == Role::Setup)
}

/// `SequentialTimingEstimator::isRegisterBank`: a flip-flop with more than one storage bit (the
/// reference expands an `ff_bank` into one sequential per bit).
pub fn is_register_bank(cell: Option<&Cell>) -> bool {
    cell.is_some_and(|c| c.sequentials.len() > 1) && is_flip_flop(cell)
}

/// `matchingArc(reference, cell)`: over the cell's arc sets between the reference's ports, the
/// first exactly matching arc whose set has the same related output (this library model has none
/// on any set, so every set agrees).
pub fn matching_arc(ref_set: &ArcSet, ref_arc: usize, cell: &Cell) -> Option<(usize, usize)> {
    arc_sets_for_ref_ports(cell, ref_set).into_iter().find_map(|(si, set)| find_matching_arc(ref_set, ref_arc, set).map(|a| (si, a)))
}

/// `candidateGateModels` / `candidateCheckModels`: the model of the reference arc on each
/// candidate's scene cell, in candidate order; none for a candidate without the arc.
fn candidate_models(libs: &Libs, scene: usize, ref_set: &ArcSet, ref_arc: usize, candidates: &[String]) -> Vec<Option<GateModelRef>> {
    candidates
        .iter()
        .map(|c| {
            let cand = libs.scene_cell(scene, c)?;
            matching_arc(ref_set, ref_arc, cand).map(|(set, arc)| GateModelRef { scene, cell: cand.name.clone(), set, arc })
        })
        .collect()
}

/// `pinCapacitance(cell, port, scene, rf, min_max, pvt)`: the scene cell's port capacitance (no
/// PVT scaling: a scene's library is its PVT); NaN without the port, or when the value is not a
/// finite non-negative number. (This library model keeps no "capacitance exists" flag: a port
/// with none reads 0, which the reference reads as missing.)
pub fn pin_capacitance(libs: &Libs, cell: &str, port: &str, scene: usize, rf: usize, mm: usize) -> f32 {
    let Some(p) = libs.scene_cell(scene, cell).and_then(|c| c.port(port)) else { return f32::NAN };
    let cap = p.capacitance[rf][mm];
    if cap.is_finite() && cap >= 0.0 {
        cap
    } else {
        f32::NAN
    }
}

/// `tableDelay(model, pvt, slew, cap)`: the gate table's delay and slew; false without a model,
/// or with a delay or slew that is not finite, or a negative slew.
pub fn table_delay(libs: &Libs, model: Option<&GateModelRef>, slew: f32, cap: f32) -> Option<(f32, f32)> {
    let m = model?;
    let cell = libs.scene_cell(m.scene, &m.cell)?;
    let (delay, out_slew) = gate_delay_and_slew(cell, m.set, m.arc, slew, cap)?;
    (delay.is_finite() && out_slew.is_finite() && out_slew >= 0.0).then_some((delay, out_slew))
}

/// The vertex of pin `name` in `g` (a driver or a load, as asked).
fn vertex_of(g: &Graph<'_>, name: &str, driver: bool) -> Option<usize> {
    (0..g.vertices.len()).find(|&x| g.vertices[x].is_driver == driver && g.vname_is(x, name))
}

/// The pins of the net holding vertex `v`, in the net's order, each with whether it drives and
/// whether it loads the net (`Network::isDriver` / `isLoad`: a vertex of each kind).
fn net_pins(g: &Graph<'_>, v: usize) -> Vec<(String, bool, bool)> {
    let Some(net) = g.vertex_net[v] else { return Vec::new() };
    g.netlist.nets[net]
        .pins
        .iter()
        .map(|c| {
            let name = g.netlist.pin_name(c);
            let driver = vertex_of(g, &name, true).is_some();
            let load = vertex_of(g, &name, false).is_some();
            (name, driver, load)
        })
        .collect()
}

/// The instance of a pin's vertex, none for a top-level port.
fn vertex_inst(g: &Graph<'_>, v: usize) -> Option<String> {
    if !matches!(g.vertices[v].conn, Conn::Inst(..)) {
        return None;
    }
    g.vname(v).rsplit_once('/').map(|(i, _)| i.to_string())
}

/// Whether a path reaches its pin through a wire (`Path::prevArc(sta)->role()->isWire()`).
fn prev_is_wire(g: &Graph<'_>, path: &Path) -> bool {
    path.prev.is_some_and(|prev| matches!(g.edges[prev.edge].kind, EdgeKind::Wire))
}

/// `GraphDelayCalc::edgeFromSlew` / `inputSlew`: an ideal clock pin's ideal slew, else the
/// graph's slew at the vertex.
fn input_slew(g: &Graph<'_>, v: usize, rf: usize, mm: usize) -> f32 {
    if g.ideal_clock.contains(&v) {
        crate::timing::ideal_clk_slew(g, v, rf, mm)
    } else {
        g.slew[v][rf][mm]
    }
}

/// The flip-flop a swap replaces and the cells that may replace it (`FlipFlopSwap`).
struct FlipFlopSwap<'x, 'a, 's, 'g> {
    t: &'x Timer<'a, 's, 'g>,
    inst: &'x str,
    cell: &'x str,
    candidates: &'x [String],
}

/// `prepareInputCaps`: over the pin's net, every load pin of the instance — not just the selected
/// D or CK — its capacitance on the current cell and on each candidate, at the path's
/// transition; usable with one driver on the net and a load port found (or the pin a driver).
fn prepare_input_caps(swap: &FlipFlopSwap<'_, '_, '_, '_>, scene: usize, v: usize, path: &Path, context: &mut PreparedPinTiming) -> bool {
    let (t, g) = (swap.t, &swap.t.gs[scene]);
    let rf = path.tag.rf;
    let mm = context.mm.unwrap_or(MAX);
    let mut drivers = 0;
    let mut found_load_port = false;
    for (pin, is_driver, is_load) in net_pins(g, v) {
        drivers += i32::from(is_driver);
        let Some((pin_inst, port)) = pin.rsplit_once('/') else { continue };
        if pin_inst != swap.inst || !is_load {
            continue;
        }
        found_load_port = true;
        context.current_connected_input_cap += pin_capacitance(t.libs, swap.cell, port, scene, rf, mm);
        for (k, candidate) in swap.candidates.iter().enumerate() {
            context.candidate_connected_input_caps[k] += pin_capacitance(t.libs, candidate, port, scene, rf, mm);
        }
    }
    drivers == 1 && (found_load_port || g.vertices[v].is_driver) && context.current_connected_input_cap.is_finite()
}

/// `PathExpanded(path)`: the path's pins root first, and its start index (the pin after a
/// clock-to-output arc; a latch's D -> Q keeps the latch's D path and stops there).
fn expanded(search: &Search<'_, '_>, g: &Graph<'_>, v: usize, path: &Path) -> (Vec<PathPin>, usize) {
    let mut chain = vec![(v, *path)];
    let mut p = *path;
    while let Some((pv, prev)) = search.prev_path(&p) {
        chain.push((pv, *prev));
        p = *prev;
    }
    let role = |e: usize| match g.edges[e].kind {
        EdgeKind::Gate { set } => Some(g.arc_set(e, set).role),
        _ => None,
    };
    let mut start_from_end = None;
    for (i, (_, p)) in chain.iter().enumerate() {
        let Some(prev) = p.prev else { continue };
        match role(prev.edge) {
            Some(Role::RegClkToQ | Role::LatchEnToQ) => {
                start_from_end = Some(i);
                break;
            }
            Some(Role::LatchDtoQ) => {
                start_from_end = Some(i);
                chain.truncate(i + 2);
                break;
            }
            _ => {}
        }
    }
    let n = chain.len();
    let start = n - 1 - start_from_end.unwrap_or(n - 1);
    chain.reverse();
    (chain.iter().map(|(v, p)| PathPin { vertex: *v, in_edge: p.prev.map(|x| (x.edge, x.arc)) }).collect(), start)
}

/// `prepareInputDriver` (`Gate`): the gate driving the input — `DelayEstimator::buildContext` on
/// the driver path at the input's min/max with no window (levels 0) — its table models at the
/// input transition's load and its cell-delay derate, so `estimate` can replay a load change.
fn prepare_input_driver(t: &Timer<'_, '_, '_>, scene: usize, path: &Path, dv: usize, driver_path: &Path, context: &mut PreparedPinTiming) -> bool {
    let (g, search) = (&t.gs[scene], &t.ss[scene]);
    let mm = context.mm.unwrap_or(MAX);
    let (pins, start) = expanded(search, g, dv, driver_path);
    let no_slack = |_: usize, _: Option<usize>| f32::INFINITY;
    let reader = Reader { libs: t.libs, g, parasitics: (t.parasitics)(scene), scene, equiv: t.equiv, dont_use: t.dont_use, slack: &no_slack, clock_pins: &t.clock_pins[scene], pin_id: t.pin_id, master_pins: t.master_pins, mm };
    let options = ContextOptions { delay_levels: 0, use_sta_slew_bias: false, latch_data_path: None, fanin_side_loads: None, dual_rf_eval: false };
    let Ok(prepared) = reader.build_context(&pins, start, pins.len() - 1, &options) else { return false };
    let target = prepared.target().clone();
    context.driver = PinDriver::Gate;
    let mut stage = DriverStage { input_slew: target.input_slew, load_cap: g.load_cap_rf(dv, (t.parasitics)(scene), path.tag.rf, mm), current_model_delay: 0.0, current_model_slew: 0.0, output_slew_merge_arcs: target.output_slew_merge_arcs.clone() };
    let model = |set: usize, arc: usize| Some(GateModelRef { scene, cell: target.arc.cell.clone(), set, arc });
    context.driver_gate_models.push(model(target.arc.set, target.arc.arc));
    let Some((delay, slew)) = table_delay(t.libs, context.driver_gate_models[0].as_ref(), stage.input_slew, stage.load_cap) else {
        context.driver_stage = stage;
        return false;
    };
    stage.current_model_delay = delay;
    stage.current_model_slew = slew;
    for k in 0..stage.output_slew_merge_arcs.len() {
        let (set, arc, merge_input_slew) = (stage.output_slew_merge_arcs[k].set, stage.output_slew_merge_arcs[k].arc, stage.output_slew_merge_arcs[k].input_slew);
        let m = model(set, arc);
        let Some((_, merge_slew)) = table_delay(t.libs, m.as_ref(), merge_input_slew, stage.load_cap) else {
            context.driver_stage = stage;
            return false;
        };
        stage.output_slew_merge_arcs[k].current_model_slew = merge_slew;
        context.driver_gate_models.push(m);
        if min_max_compare(mm, merge_slew, stage.current_model_slew) {
            stage.current_model_slew = merge_slew;
        }
    }
    // `timingDerateInstance(driver input pin, cell_delay, clk or data, the arc's input
    // transition, min_max)`: the derate of the driver path's own arc.
    let (e, k) = pins[pins.len() - 1].in_edge.expect("buildContext found the driver's arc");
    context.delay_derate = g.timing_derate(e, k, driver_path.tag.is_clock, mm);
    let finite = stage.load_cap.is_finite() && context.delay_derate.is_finite();
    context.driver_stage = stage;
    finite
}

/// `prepareOwnClkToQ` (`OwnClkToQ`): a pin the flip-flop's own output drives — the clock-to-output
/// arc of the current cell and of each candidate at the current launch slew and output load.
/// `dv` and `driver_path` are the output's vertex and path.
fn prepare_own_clk_to_q(swap: &FlipFlopSwap<'_, '_, '_, '_>, scene: usize, dv: usize, driver_path: &Path, context: &mut PreparedPinTiming) -> bool {
    let t = swap.t;
    let (g, search) = (&t.gs[scene], &t.ss[scene]);
    let mm = context.mm.unwrap_or(MAX);
    let (Some(prev), Some((cv, _))) = (driver_path.prev, search.prev_path(driver_path)) else { return false };
    let EdgeKind::Gate { set } = g.edges[prev.edge].kind else { return false };
    let arc_set = g.arc_set(prev.edge, set);
    if !matches!(arc_set.role, Role::RegClkToQ | Role::RegSetClr) {
        return false;
    }
    let arc = &arc_set.arcs[prev.arc];
    let mut stage = DriverStage { input_slew: input_slew(g, cv, arc.from_rf, mm), load_cap: g.load_cap_rf(dv, (t.parasitics)(scene), driver_path.tag.rf, mm), ..DriverStage::default() };
    let Some(cell) = g.vertices[dv].cell.as_deref().and_then(|c| t.libs.scene_cell(scene, c)) else { return false };
    let own = GateModelRef { scene, cell: cell.name.clone(), set, arc: prev.arc };
    let Some((delay, slew)) = table_delay(t.libs, Some(&own), stage.input_slew, stage.load_cap) else { return false };
    stage.current_model_delay = delay;
    stage.current_model_slew = slew;
    context.candidate_clk_to_q_models = candidate_models(t.libs, scene, arc_set, prev.arc, swap.candidates);
    // `timingDerateInstance(clock pin, cell_delay, data, the arc's clock transition, min_max)`.
    context.delay_derate = g.timing_derate(prev.edge, prev.arc, false, mm);
    context.driver = PinDriver::OwnClkToQ;
    let finite = stage.load_cap.is_finite() && context.delay_derate.is_finite();
    context.driver_stage = stage;
    finite
}

/// `Resizer::driveResistance(top-level port)`: its driving cell's `-pin` port's drive resistance
/// (the larger over the edges and min/max, one value here); none is 0.
fn port_drive_resistance(t: &Timer<'_, '_, '_>, g: &Graph<'_>, v: usize) -> f32 {
    match g.sdc.input_drive.get(&g.vname(v)) {
        Some(d) => t.libs.link_cell(&d.cell).map_or(0.0, |cell| cell.drive_resistance(&d.to_port)),
        None => 0.0,
    }
}

/// `prepareInput`: the input's check slew; an ideal clock input needs nothing more; else the
/// connected input caps, then — through a wire — the driver: the flip-flop itself, a top-level
/// port at its drive resistance, or another gate. A path that does not reach the pin through a
/// wire, or starts at another instance's pin, holds only for an unchanged load.
fn prepare_input(swap: &FlipFlopSwap<'_, '_, '_, '_>, scene: usize, v: usize, path: &Path, check_slew: f32, mm: usize, context: &mut PreparedPinTiming) -> bool {
    let (t, g, search) = (swap.t, &swap.t.gs[scene], &swap.t.ss[scene]);
    context.mm = Some(mm);
    context.slew = check_slew;
    context.candidate_connected_input_caps.resize(swap.candidates.len(), 0.0);
    if !check_slew.is_finite() || check_slew < 0.0 {
        return false;
    }
    if path.tag.is_clock && g.ideal_clock.contains(&v) {
        context.driver = PinDriver::IdealClock;
        return true;
    }
    if !prepare_input_caps(swap, scene, v, path, context) {
        return false;
    }
    let Some((dv, driver_path)) = search.prev_path(path).filter(|_| prev_is_wire(g, path)) else { return true };
    let driver_path = *driver_path;
    if vertex_inst(g, dv).as_deref() == Some(swap.inst) {
        return prepare_own_clk_to_q(swap, scene, dv, &driver_path, context);
    }
    if driver_path.prev.is_none() {
        if g.is_port(dv) {
            context.driver = PinDriver::TopLevelPort;
            context.port_drive_resistance = port_drive_resistance(t, g, dv);
        }
        return true;
    }
    prepare_input_driver(t, scene, path, dv, &driver_path, context)
}

/// `CheckTableModel::checkDelay(pvt, clock_slew, data_slew, related_out_cap)`: the check table at
/// the related (clock) and constrained (data) pin transitions and the related output's load.
fn check_delay(table: &Table, clock_slew: f32, data_slew: f32, related_out_cap: f32) -> f32 {
    let pick = |a: usize| match table.axes.get(a).map(|x| x.var) {
        Some(AxisVar::RelatedPinTransition) => clock_slew,
        Some(AxisVar::ConstrainedPinTransition) => data_slew,
        Some(AxisVar::RelatedOutTotalOutputNetCapacitance) => related_out_cap,
        _ => 0.0,
    };
    table.find_value(pick(0), pick(1), pick(2))
}

/// `checkMargin(model, context, data_slew, clock_slew)`: the check model's margin; false without
/// a model or with a margin that is not finite.
fn check_margin(libs: &Libs, model: Option<&CheckModelRef>, related_out_cap: f32, data_slew: f32, clock_slew: f32) -> Option<f32> {
    let m = model?;
    let cell = libs.scene_cell(m.scene, &m.cell)?;
    let Model::Check(table) = &cell.arc_sets[m.set].arcs[m.arc].model else { return None };
    let margin = check_delay(table, clock_slew, data_slew, related_out_cap);
    margin.is_finite().then_some(margin)
}

/// `prepareLaunchClock`: the clock input that launches an `OwnClkToQ` output, at the slew the
/// clock-to-output arc was prepared with, on its own clock path.
fn prepare_launch_clock(swap: &FlipFlopSwap<'_, '_, '_, '_>, scene: usize, cv: usize, launch: &Path, clk_to_q: &PreparedPinTiming, launch_clock: &mut PreparedPinTiming) -> bool {
    prepare_input(swap, scene, cv, launch, clk_to_q.driver_stage.input_slew, launch.tag.mm, launch_clock)
}

/// `prepareCheckInputs`: the data and clock inputs of the check at the slews it reads, the launch
/// clock of a path the flip-flop launches into its own input, and the clock input again for the
/// check-slew analysis when its min/max differs from the capture arrival's.
#[allow(clippy::too_many_arguments)]
fn prepare_check_inputs(swap: &FlipFlopSwap<'_, '_, '_, '_>, scene: usize, d_v: usize, data: &Path, tgt_v: usize, clock: &Path, data_slew: f32, clock_slew: f32, context: &mut PreparedSetupHoldCheck) -> bool {
    let search = &swap.t.ss[scene];
    let clock_mm = clock.tag.mm;
    let waveform_mm = 1 - context.mm;
    if !prepare_input(swap, scene, d_v, data, data_slew, context.mm, &mut context.data) || !prepare_input(swap, scene, tgt_v, clock, clock_slew, clock_mm, &mut context.clock) {
        return false;
    }
    if context.data.driver == PinDriver::OwnClkToQ {
        // A path the flip-flop launches into its own input: the clock path at its clock input.
        let Some((_, q)) = search.prev_path(data) else { return false };
        let Some((cv, launch)) = search.prev_path(q) else { return false };
        let launch = *launch;
        let mut own = PreparedPinTiming::default();
        let ok = prepare_launch_clock(swap, scene, cv, &launch, &context.data, &mut own);
        context.own_launch_clock = Some(own);
        if !ok {
            return false;
        }
    }
    if waveform_mm != clock_mm && context.clock.driver != PinDriver::IdealClock {
        let mut input = PreparedPinTiming::default();
        let ok = prepare_input(swap, scene, tgt_v, clock, clock_slew, waveform_mm, &mut input);
        context.clock_check_slew_input = Some(input);
        if !ok {
            return false;
        }
    }
    true
}

/// `prepareSetupHoldCheck`: one setup or hold end at the instance — its check arc on the scene
/// cell and on each candidate, its slack, derate and margin now, and its data and clock inputs.
/// None when the end cannot be prepared.
fn prepare_setup_hold_check(swap: &FlipFlopSwap<'_, '_, '_, '_>, scene: usize, d_v: usize, end: &CheckEnd) -> Option<PreparedSetupHoldCheck> {
    let t = swap.t;
    let (g, search) = (&t.gs[scene], &t.ss[scene]);
    let data = search.paths[d_v][end.path];
    let clock = search.paths[end.tgt_vertex][end.tgt_path];
    let mm = data.tag.mm;
    let scene_cell = t.libs.scene_cell(scene, swap.cell)?;
    let EdgeKind::Gate { set } = g.edges[end.edge].kind else { return None };
    let ref_set = g.arc_set(end.edge, set);
    let (cs, ca) = matching_arc(ref_set, end.arc, scene_cell)?;
    let check_set = &scene_cell.arc_sets[cs];
    let mut check = PreparedSetupHoldCheck {
        mm,
        data: PreparedPinTiming::default(),
        clock: PreparedPinTiming::default(),
        own_launch_clock: None,
        clock_check_slew_input: None,
        candidate_check_models: candidate_models(t.libs, scene, check_set, ca, swap.candidates),
        related_out_cap: 0.0,
        baseline_check_margin: 0.0,
        // `timingDerateInstance(clock pin, cell_check, data, the data transition, min_max)`.
        check_derate: g.timing_derate(end.edge, end.arc, false, mm),
        baseline_slack: f64::from(end.slack(&data)),
        setup: check_set.role == Role::Setup,
        ignore_clock_latency: end.ignore_clk_latency,
        gain_check: false,
    };
    // The check's clock slew: an ideal clock's, else the graph's, at `checkClkSlewMinMax` (the
    // opposite min/max, as the graph times its checks).
    let tgt_v = end.tgt_vertex;
    let clock_slew = input_slew(g, tgt_v, check_set.arcs[ca].from_rf, 1 - mm);
    let data_slew = g.slew[d_v][data.tag.rf][mm];
    // `prepareRelatedOutputCap`: no arc set of this library model names a related output pin, so
    // the related output load stays 0.
    if !prepare_check_inputs(swap, scene, d_v, &data, tgt_v, &clock, data_slew, clock_slew, &mut check) {
        return None;
    }
    if !(check.baseline_slack.is_finite() && check.check_derate.is_finite() && check.related_out_cap.is_finite()) {
        return None;
    }
    let own = CheckModelRef { scene, cell: scene_cell.name.clone(), set: cs, arc: ca };
    check.baseline_check_margin = check_margin(t.libs, Some(&own), check.related_out_cap, data_slew, clock_slew)?;
    Some(check)
}

/// `SetupHoldCheckCollector::visit` over `VisitPathEnds::visitPathEnds(vertex, max)`: every
/// scene's setup check ends at the data pin, scene by scene. A check that cannot be prepared is
/// skipped when its slack is at least [`UNSCORED_CHECK_SLACK_GUARD`]; otherwise it is the
/// failure and ends the visit.
fn collect_setup_hold_checks(swap: &FlipFlopSwap<'_, '_, '_, '_>, pin: &str, gain_check: bool, checks: &mut Vec<PreparedSetupHoldCheck>, failure: &mut &'static str) {
    for (scene, (g, search)) in swap.t.gs.iter().zip(swap.t.ss).enumerate() {
        let Some(d_v) = vertex_of(g, pin, false) else { continue };
        // A set_max_delay end at a register input (`PathEndPathDelay` with a check arc) keeps the
        // check's margin and capture clock: `check_ends` lists it in the check's place, and it is
        // scored like the check (its required, and `ignoreClkLatency`, its own).
        for end in search.check_ends(d_v) {
            if !failure.is_empty() {
                return;
            }
            if search.paths[d_v][end.path].tag.mm != MAX {
                continue;
            }
            let EdgeKind::Gate { set } = g.edges[end.edge].kind else { continue };
            if !matches!(g.arc_set(end.edge, set).role, Role::Setup | Role::Hold) {
                continue;
            }
            match prepare_setup_hold_check(swap, scene, d_v, &end) {
                Some(mut check) if !(check.ignore_clock_latency && check.own_launch_clock.is_some()) => {
                    check.gain_check = gain_check && check.setup;
                    checks.push(check);
                }
                _ => {
                    let slack = end.slack(&search.paths[d_v][end.path]);
                    if slack.is_finite() && slack >= UNSCORED_CHECK_SLACK_GUARD {
                        continue;
                    }
                    *failure = "sequential_missing_check_context";
                    return;
                }
            }
        }
    }
}

/// Where the reference's `std::set<LibertyCell*>` puts a cell: it iterates by ADDRESS, which is
/// an allocator outcome, not a rule of the source, and is not reproducible from the inputs. Within
/// one library the cells sit in file order. Across libraries it varies with the run: asap7 read
/// RVT, LVT, SLVT iterates RVT, LVT, SLVT with the six INVBUF/SEQ libraries
/// (repair_setup_capture_vt_parallel_eval's second repair_timing) but SLVT, LVT, RVT with all
/// fifteen (repair_setup_parallel_eval_default_sequence, _effort). Taken here as the library read
/// order, then the file order. Only the order the trace prints moves: the estimator keys every
/// per-candidate value by the cell, so no estimate or decision reads the order.
fn cell_read_position(libs: &Libs, name: &str) -> (usize, usize) {
    libs.libs.iter().enumerate().find_map(|(k, l)| l.cells.contains_key(name).then(|| (k, l.cell_order.iter().position(|c| c == name).unwrap_or(usize::MAX)))).unwrap_or((usize::MAX, usize::MAX))
}

/// `candidateCells`: the current cell and its size and VT alternatives of the same kind — for a
/// launch cell, a register output of the same name; else a flip-flop — in the reference's set
/// order (`std::set<LibertyCell*>`: allocation order, taken as [`cell_read_position`]).
pub fn candidate_cells(libs: &Libs, cell: &str, kind: FlipFlopKind, output: &str, swappable: &[String], vt_equiv: &[String]) -> Vec<String> {
    let same_kind = |c: &str| {
        let lc = libs.link_cell(c);
        if kind != FlipFlopKind::LaunchCell {
            is_flip_flop(lc)
        } else {
            is_register_output(lc, lc.and_then(|l| l.port(output)).map(|_| output))
        }
    };
    let mut set: Vec<String> = vec![cell.to_string()];
    for c in swappable.iter().chain(vt_equiv) {
        if same_kind(c) && !set.contains(c) {
            set.push(c.clone());
        }
    }
    set.sort_by_key(|c| cell_read_position(libs, c));
    set
}

/// `prepareChecks`: the setup checks of every constrained input of the cell — the ports a setup or
/// hold arc lands on, in the cell's port order (the reference's set is pointer-ordered, its ports
/// allocated in that order); those of `gain_pin` are the target's. Returns the constrained pins.
fn prepare_checks(swap: &FlipFlopSwap<'_, '_, '_, '_>, gain_pin: Option<&str>, checks: &mut Vec<PreparedSetupHoldCheck>, failure: &mut &'static str, unmodelled: &mut Option<String>) -> Vec<String> {
    let Some(link) = swap.t.libs.link_cell(swap.cell) else { return Vec::new() };
    let data_ports: Vec<&str> = link.ports.iter().filter(|p| link.arc_sets.iter().any(|s| matches!(s.role, Role::Setup | Role::Hold) && s.to == p.name)).map(|p| p.name.as_str()).collect();
    let mut pins = Vec::new();
    for port in &data_ports {
        let pin = format!("{}/{port}", swap.inst);
        if !swap.t.gs.first().is_some_and(|g| vertex_of(g, &pin, false).is_some()) {
            *failure = "sequential_missing_data_pin";
            break;
        }
        collect_setup_hold_checks(swap, &pin, gain_pin == Some(pin.as_str()), checks, failure);
        pins.push(pin);
        if !failure.is_empty() || unmodelled.is_some() {
            break;
        }
    }
    if data_ports.is_empty() && failure.is_empty() {
        *failure = "sequential_missing_check_context";
    }
    pins
}

/// `estimateInputTimingForCap`: the input's arrival delta and slew with a candidate's connected
/// input cap — unchanged for an ideal clock or an equal cap; a top-level port moves the arrival by
/// its drive resistance; a gate's table delay at the changed load (the measured wire contribution
/// kept) moves both; any other driver cannot be scored.
pub fn estimate_input_timing_for_cap(libs: &Libs, context: &PreparedPinTiming, candidate_connected_input_cap: f32) -> Option<(f64, f32)> {
    let slew = context.slew;
    if context.driver == PinDriver::IdealClock {
        return Some((0.0, slew));
    }
    if !candidate_connected_input_cap.is_finite() {
        return None;
    }
    let delta_cap = candidate_connected_input_cap - context.current_connected_input_cap;
    if delta_cap == 0.0 {
        return Some((0.0, slew));
    }
    match context.driver {
        PinDriver::TopLevelPort => return Some((f64::from(context.port_drive_resistance * delta_cap), slew)),
        PinDriver::Gate => {}
        PinDriver::Unmodeled | PinDriver::IdealClock | PinDriver::OwnClkToQ => return None,
    }
    let driver = &context.driver_stage;
    let load_cap = driver.load_cap + delta_cap;
    if !load_cap.is_finite() || load_cap < 0.0 {
        return None;
    }
    let mm = context.mm.unwrap_or(MAX);
    let (delay, mut model_slew) = table_delay(libs, context.driver_gate_models.first().and_then(Option::as_ref), driver.input_slew, load_cap)?;
    for (k, arc) in driver.output_slew_merge_arcs.iter().enumerate() {
        let (_, merge_slew) = table_delay(libs, context.driver_gate_models.get(k + 1).and_then(Option::as_ref), arc.input_slew, load_cap)?;
        if min_max_compare(mm, merge_slew, model_slew) {
            model_slew = merge_slew;
        }
    }
    driver_table_delta(context, delay, model_slew)
}

/// `driverTableDelta`: the arrival and slew change at the pin when its driver's table gives
/// `delay` and `model_slew` — only the driver table's change moves.
fn driver_table_delta(context: &PreparedPinTiming, delay: f32, model_slew: f32) -> Option<(f64, f32)> {
    let driver = &context.driver_stage;
    let arrival_delta = (f64::from(delay) - f64::from(driver.current_model_delay)) * f64::from(context.delay_derate);
    let slew = (context.slew + model_slew - driver.current_model_slew).max(0.0);
    (arrival_delta.is_finite() && slew.is_finite()).then_some((arrival_delta, slew))
}

/// `estimateOwnClkToQ`: an `OwnClkToQ` pin when candidate `index` launches it — its clock-to-output
/// delay at the changed load and the moved clock slew, after the moved clock arrival.
fn estimate_own_clk_to_q(libs: &Libs, context: &PreparedPinTiming, index: usize, clock_delta: f64, clock_slew_delta: f32) -> Option<(f64, f32)> {
    let driver = &context.driver_stage;
    let load_cap = driver.load_cap + context.candidate_connected_input_caps[index] - context.current_connected_input_cap;
    if !load_cap.is_finite() || load_cap < 0.0 {
        return None;
    }
    let (delay, model_slew) = table_delay(libs, context.candidate_clk_to_q_models.get(index).and_then(Option::as_ref), (driver.input_slew + clock_slew_delta).max(0.0), load_cap)?;
    let (arrival_delta, slew) = driver_table_delta(context, delay, model_slew)?;
    let arrival_delta = arrival_delta + clock_delta;
    arrival_delta.is_finite().then_some((arrival_delta, slew))
}

/// `estimateOwnLaunch`: the launch clock's change first, then the clock-to-output arc replayed at
/// that clock.
fn estimate_own_launch(libs: &Libs, launch_clock: &PreparedPinTiming, clk_to_q: &PreparedPinTiming, index: usize) -> Option<(f64, f32)> {
    let (clock_delta, clock_slew) = estimate_input_timing_for_cap(libs, launch_clock, launch_clock.candidate_connected_input_caps[index])?;
    estimate_own_clk_to_q(libs, clk_to_q, index, clock_delta, clock_slew - launch_clock.slew)
}

/// `checkSlackDelta`: the slack change of a check when candidate `index` replaces the cell
/// (setup = clock − data − margin, hold = data − clock − margin; an end that ignores clock
/// latency takes no clock arrival change); none when unscorable.
fn check_slack_delta(libs: &Libs, check: &PreparedSetupHoldCheck, index: usize) -> Option<f64> {
    let (mut clock_delta, mut clock_slew) = estimate_input_timing_for_cap(libs, &check.clock, check.clock.candidate_connected_input_caps[index])?;
    let (data_delta, data_slew) = match &check.own_launch_clock {
        Some(own) => estimate_own_launch(libs, own, &check.data, index)?,
        None => estimate_input_timing_for_cap(libs, &check.data, check.data.candidate_connected_input_caps[index])?,
    };
    if let Some(input) = &check.clock_check_slew_input {
        clock_slew = estimate_input_timing_for_cap(libs, input, input.candidate_connected_input_caps[index])?.1;
    }
    let candidate_check_margin = check_margin(libs, check.candidate_check_models[index].as_ref(), check.related_out_cap, data_slew, clock_slew)?;
    let margin_delta = (f64::from(candidate_check_margin) - f64::from(check.baseline_check_margin)) * f64::from(check.check_derate);
    if check.ignore_clock_latency {
        clock_delta = 0.0;
    }
    Some((if check.setup { clock_delta - data_delta } else { data_delta - clock_delta }) - margin_delta)
}

/// `WorstSlack`: the worst of a set of slacks before and after a swap.
#[derive(Debug, Clone, Copy)]
struct WorstSlack {
    before: f64,
    after: f64,
}

impl WorstSlack {
    fn new() -> Self {
        WorstSlack { before: f64::INFINITY, after: f64::INFINITY }
    }

    fn add(&mut self, before: f64, after: f64) {
        self.before = self.before.min(before);
        self.after = self.after.min(after);
    }
}

/// `NegativeSlackGain`: the change of the summed slack below the margin of a set of points.
#[derive(Debug, Clone, Copy)]
struct NegativeSlackGain {
    margin: f64,
    gain: f64,
}

impl NegativeSlackGain {
    fn add(&mut self, before: f64, after: f64) {
        self.gain += (after - self.margin).min(0.0) - (before - self.margin).min(0.0);
    }
}

/// `launchVertices`: a direct output-to-own-input path is scored at the input already, so with
/// one only the output's other loads are observed; otherwise the driver covers its whole fanout.
fn launch_vertices(g: &Graph<'_>, driver: usize, data_pins: &[String]) -> Vec<usize> {
    let mut feeds_bank = false;
    let mut external = Vec::new();
    // `VertexOutEdgeIterator`: newest edge first.
    for &e in g.out_edges[driver].iter().rev() {
        if matches!(g.edges[e].kind, EdgeKind::Wire) {
            let load = g.edges[e].to;
            if data_pins.iter().any(|p| g.vname_is(load, p)) {
                feeds_bank = true;
            } else {
                external.push(load);
            }
        }
    }
    if feeds_bank {
        external
    } else {
        vec![driver]
    }
}

/// `timedOutputPins`: the instance's pins (in its master's pin order) that drive and have a
/// driver vertex.
fn timed_output_pins(t: &Timer<'_, '_, '_>, inst: &str, cell: &str) -> Vec<String> {
    let Some(g) = t.gs.first() else { return Vec::new() };
    let ports: Vec<String> = match t.master_pins.get(cell) {
        Some(ps) => ps.clone(),
        None => t.libs.link_cell(cell).map(|c| c.ports.iter().map(|p| p.name.clone()).collect()).unwrap_or_default(),
    };
    ports.iter().map(|p| format!("{inst}/{p}")).filter(|pin| vertex_of(g, pin, true).is_some()).collect()
}

/// `prepareLaunches`: each timed max path from the outputs with a required time, with its own
/// launch clock, edge and scene; a path segmented at the output has no clock-to-output model.
fn prepare_launches(swap: &FlipFlopSwap<'_, '_, '_, '_>, data_pins: &[String], output_pins: &[String], launches: &mut Vec<PreparedLaunch>) -> bool {
    for pin in output_pins {
        for (scene, (g, search)) in swap.t.gs.iter().zip(swap.t.ss).enumerate() {
            let Some(driver) = vertex_of(g, pin, true) else { continue };
            for vertex in launch_vertices(g, driver, data_pins) {
                for path in &search.paths[vertex] {
                    if path.tag.mm != MAX || crate::delay_estimator::delay_inf(path.required) {
                        continue;
                    }
                    let mut launch = PreparedLaunch { baseline_slack: f64::from(path.required - path.arrival), output_pin: pin.clone(), launch_clock: PreparedPinTiming::default(), clk_to_q: PreparedPinTiming::default() };
                    let output = if driver == vertex { Some((vertex, path)) } else { search.prev_path(path) };
                    let Some((ov, output)) = output else { continue };
                    if ov != driver {
                        continue;
                    }
                    let output = *output;
                    let Some((cv, clock)) = search.prev_path(&output) else {
                        launches.push(launch);
                        continue;
                    };
                    let clock = *clock;
                    launch.clk_to_q.mm = Some(output.tag.mm);
                    launch.clk_to_q.candidate_connected_input_caps.resize(swap.candidates.len(), 0.0);
                    let mut clk_to_q = std::mem::take(&mut launch.clk_to_q);
                    let ok = prepare_own_clk_to_q(swap, scene, driver, &output, &mut clk_to_q) && prepare_input_caps(swap, scene, driver, &output, &mut clk_to_q) && prepare_launch_clock(swap, scene, cv, &clock, &clk_to_q, &mut launch.launch_clock);
                    launch.clk_to_q = clk_to_q;
                    if !ok {
                        return false;
                    }
                    launches.push(launch);
                }
            }
        }
    }
    true
}

/// `launchArrivalDelta`: the arrival change of a launch for candidate `index`; zero for a path
/// segmented at the output.
fn launch_arrival_delta(libs: &Libs, launch: &PreparedLaunch, index: usize) -> Option<f64> {
    if launch.clk_to_q.driver != PinDriver::OwnClkToQ {
        return Some(0.0);
    }
    estimate_own_launch(libs, &launch.launch_clock, &launch.clk_to_q, index).map(|(d, _)| d)
}

/// `checkInputNetLoads`: none of the other loads of the input nets may fall below the side slack
/// floor for the swap's gain. False when the candidate has no cell in the scene.
fn check_input_net_loads(libs: &Libs, input_nets: &InputNetLoads, rules: &SideSlackRules, index: usize, result: &mut SequentialResult) -> bool {
    if input_nets.side_nets.is_empty() {
        return true;
    }
    let Some(cell) = input_nets.candidate_scene_cells[index].as_deref().and_then(|c| libs.scene_cell(input_nets.scene, c)) else { return false };
    let side = fanin_side_loss(&input_nets.side_nets, cell, 0.0, 0.0, true);
    if side.worst_slack_after < rules.side_slack_floor_for(result.gain) {
        result.legal = false;
        result.reason = crate::delay_estimator::FailReason::SideSlackFloorViolation.name();
    }
    true
}

/// `OutputLimitSlacks`: the max-capacitance slack, and the max-slew slack of each edge, of an
/// output at its loads; infinite for a limit that does not bind.
#[derive(Debug, Clone, Copy, PartialEq)]
struct OutputLimitSlacks {
    cap: f32,
    slew: [f32; 2],
}

impl OutputLimitSlacks {
    /// `worsens`: a limit the candidate makes fail, or fail by more than the current cell does.
    fn worsens(&self, current: &OutputLimitSlacks) -> bool {
        let worse = |candidate: f32, current: f32| candidate < 0.0 && candidate < current;
        worse(self.cap, current.cap) || worse(self.slew[0], current.slew[0]) || worse(self.slew[1], current.slew[1])
    }
}

/// `Resizer::outputMaxCap(port, scene)`: the tighter of the design's limit and the scene port's
/// own; 0 without either. (No cell-level limit or library default is modelled.)
fn output_max_cap(t: &Timer<'_, '_, '_>, scene: usize, cell: &str, port: &str) -> f32 {
    let own = t.libs.scene_cell(scene, cell).and_then(|c| c.port(port)).and_then(|p| p.max_capacitance);
    crate::timing::tighter_max(t.limits.design_max_capacitance, own).unwrap_or(0.0)
}

/// `edgeSlewLimits`: for each edge of output `dv`, the port's (or the design's) max-slew limit,
/// or the clock-scoped limit of the pin for that edge when tighter
/// ([`crate::timing::clock_slew_limit`], the pin's clock domains in this scene's search). INF
/// without either.
fn edge_slew_limits(t: &Timer<'_, '_, '_>, scene: usize, dv: usize, cell: &str, port: &str) -> [f32; 2] {
    let port_limit = (|| {
        let lib = t.libs.scene_library(scene, cell)?;
        let p = lib.cells.get(cell).and_then(|c| c.port(port)).or_else(|| t.libs.scene_cell(scene, cell).and_then(|c| c.port(port)))?;
        let (limit, exists) = crate::timing::find_slew_limit(lib, p.direction, p.max_transition, t.limits);
        exists.then_some(limit)
    })();
    let ideal_clock = t.gs[scene].ideal_clock.contains(&dv);
    [RISE, FALL].map(|rf| {
        let limit = t.ss.get(scene).map_or(crate::timing::INF, |s| crate::timing::clock_slew_limit(t.limits, s, dv, ideal_clock, rf));
        port_limit.map_or(limit, |p| limit.min(p))
    })
}

/// `worstEdgeSlews`: the worst slew of each output edge of `port` (of `cell`) over the arcs into
/// it, each arc at the load of its output edge and the slew at the instance's pin of its own
/// related port; -INF for an edge no arc drives. Checks and preset/clear arcs are not timed.
fn worst_edge_slews(swap: &FlipFlopSwap<'_, '_, '_, '_>, scene: usize, cell: &str, port: &str, loads: [f32; 2]) -> [f32; 2] {
    let (t, g) = (swap.t, &swap.t.gs[scene]);
    let mut slews = [f32::NEG_INFINITY; 2];
    let Some(c) = t.libs.scene_cell(scene, cell) else { return slews };
    for (si, set) in c.arc_sets.iter().enumerate() {
        if set.to != port || set.role.is_timing_check() || set.role == Role::RegSetClr {
            continue;
        }
        let Some(from_v) = vertex_of(g, &format!("{}/{}", swap.inst, set.from), false) else { continue };
        for (ai, arc) in set.arcs.iter().enumerate() {
            let in_slew = input_slew(g, from_v, arc.from_rf, MAX);
            if let Some((_, slew)) = gate_delay_and_slew(c, si, ai, in_slew, loads[arc.to_rf]) {
                slews[arc.to_rf] = slews[arc.to_rf].max(slew);
            }
        }
    }
    slews
}

/// `outputLimitSlacks`: the max capacitance against the larger edge load, and each edge's max
/// slew against the worst slew over the arcs into the port.
fn output_limit_slacks(swap: &FlipFlopSwap<'_, '_, '_, '_>, scene: usize, dv: usize, cell: &str, port: &str, loads: [f32; 2]) -> OutputLimitSlacks {
    let mut slacks = OutputLimitSlacks { cap: f32::INFINITY, slew: [f32::INFINITY; 2] };
    let cap_limit = output_max_cap(swap.t, scene, cell, port);
    if cap_limit > 0.0 {
        slacks.cap = cap_limit - loads[0].max(loads[1]);
    }
    let limits = edge_slew_limits(swap.t, scene, dv, cell, port);
    if limits.iter().all(|&l| l >= crate::timing::INF) {
        return slacks;
    }
    let slews = worst_edge_slews(swap, scene, cell, port, loads);
    for rf in 0..2 {
        if limits[rf] < crate::timing::INF && slews[rf].is_finite() {
            slacks.slew[rf] = limits[rf] - slews[rf];
        }
    }
    slacks
}

/// `ownLoadDelta`: the pin capacitance a candidate adds to an output's net for each edge, through
/// the instance's pins on that net (the output itself and any input it loads); a missing
/// capacitance counts as zero.
fn own_load_delta(swap: &FlipFlopSwap<'_, '_, '_, '_>, scene: usize, dv: usize, candidate: &str) -> [f32; 2] {
    let (t, g) = (swap.t, &swap.t.gs[scene]);
    let mut delta = [0.0f32; 2];
    for (pin, _, _) in net_pins(g, dv) {
        let Some((pin_inst, port)) = pin.rsplit_once('/') else { continue };
        if pin_inst != swap.inst || t.libs.link_cell(swap.cell).and_then(|c| c.port(port)).is_none() {
            continue;
        }
        for (rf, d) in delta.iter_mut().enumerate() {
            let before = pin_capacitance(t.libs, swap.cell, port, scene, rf, MAX);
            let after = pin_capacitance(t.libs, candidate, port, scene, rf, MAX);
            *d += (if after.is_finite() { after } else { 0.0 }) - (if before.is_finite() { before } else { 0.0 });
        }
    }
    delta
}

/// `keepsOutputLimits`: for each candidate, whether it keeps the max-capacitance and max-slew
/// limits of the connected outputs in every scene — it may not make a limit fail, or fail by more
/// than the current cell does; a candidate without the output does not keep them.
fn keeps_output_limits(swap: &FlipFlopSwap<'_, '_, '_, '_>, output_pins: &[String]) -> Vec<bool> {
    let t = swap.t;
    let mut keeps = vec![true; swap.candidates.len()];
    for (scene, g) in t.gs.iter().enumerate() {
        for pin in output_pins {
            let Some(dv) = vertex_of(g, pin, true) else { continue };
            let loads = [0, 1].map(|rf| g.load_cap_rf(dv, (t.parasitics)(scene), rf, MAX));
            let port = pin.rsplit_once('/').map_or("", |(_, p)| p);
            if t.libs.scene_cell(scene, swap.cell).and_then(|c| c.port(port)).is_none() || g.vertex_net[dv].is_none() {
                continue;
            }
            let current = output_limit_slacks(swap, scene, dv, swap.cell, port, loads);
            for (i, candidate) in swap.candidates.iter().enumerate() {
                if !keeps[i] {
                    continue;
                }
                if t.libs.link_cell(candidate).and_then(|c| c.port(port)).is_none() || t.libs.scene_cell(scene, candidate).and_then(|c| c.port(port)).is_none() {
                    keeps[i] = false;
                    continue;
                }
                let delta = own_load_delta(swap, scene, dv, candidate);
                let candidate_loads = [loads[0] + delta[0], loads[1] + delta[1]];
                if output_limit_slacks(swap, scene, dv, candidate, port, candidate_loads).worsens(&current) {
                    keeps[i] = false;
                }
            }
        }
    }
    keeps
}

/// `SequentialTimingEstimator::replacementKeepsOutputLimits`: `keepsOutputLimits` for the one
/// replacement, at the loads the outputs carry NOW. The estimate checked them at the loads before
/// the batch; a load swapped earlier in the batch can raise them. The caller's timer must hold the
/// output nets' wire parasitics (the reference estimates them again first, `ensureWireParasitic`:
/// a swapped load drops them and would leave pin capacitances only).
pub fn replacement_keeps_output_limits(t: &Timer<'_, '_, '_>, inst: &str, cell: &str, replacement: &str) -> bool {
    let output_pins = timed_output_pins(t, inst, cell);
    let candidates = [replacement.to_string()];
    let swap = FlipFlopSwap { t, inst, cell, candidates: &candidates };
    keeps_output_limits(&swap, &output_pins)[0]
}

/// `kindFor`: a capture-cell target's single-bit flip-flop; otherwise a register output (a bank
/// needs no clock-to-output arc at the naming output) — a bank, else a launch cell. None when the
/// cell is not a register the estimator can score.
pub fn kind_for(cell: Option<&Cell>, capture_cell: bool, output: Option<&str>) -> Result<FlipFlopKind, RegisterOutputReject> {
    let bank = is_register_bank(cell);
    if capture_cell && !bank {
        return if is_flip_flop(cell) { Ok(FlipFlopKind::CaptureCell) } else { Err(register_output_reject_reason(cell, output)) };
    }
    let reject = register_output_reject_reason(cell, output);
    if reject != RegisterOutputReject::None && !(bank && reject == RegisterOutputReject::NoClkToQ) {
        return Err(reject);
    }
    Ok(if bank { FlipFlopKind::Bank } else { FlipFlopKind::LaunchCell })
}

impl SequentialTimingEstimator {
    /// `PreparedFlipFlopTiming::prepareSwap`: the setup checks (a capture-cell target needs one at
    /// its endpoint), then the paths the outputs launch, the side pins and each candidate's output
    /// limits, and, with fanin side loads, the other loads of the input nets.
    fn prepare_swap(&mut self, swap: &FlipFlopSwap<'_, '_, '_, '_>, gain_pin: Option<&str>, scene: Option<usize>, fanin_side_loads: Option<&FaninSideLoadOptions<'_>>, unmodelled: &mut Option<String>) {
        let constrained_pins = prepare_checks(swap, gain_pin, &mut self.checks, &mut self.prepare_failure, unmodelled);
        if unmodelled.is_some() {
            return;
        }
        if gain_pin.is_some() && self.prepare_failure.is_empty() && !self.checks.iter().any(|c| c.gain_check) {
            self.prepare_failure = "sequential_missing_endpoint_check";
        }
        if !self.prepare_failure.is_empty() {
            return;
        }
        let output_pins = timed_output_pins(swap.t, swap.inst, swap.cell);
        self.prepared_pins = Some((constrained_pins.clone(), output_pins.clone(), gain_pin.map(str::to_string)));
        if !prepare_launches(swap, &constrained_pins, &output_pins, &mut self.launches) {
            self.prepare_failure = "sequential_missing_output_context";
        }
        self.side_pins.extend(constrained_pins.iter().filter(|p| Some(p.as_str()) != gain_pin).cloned());
        let target = self.target_pin.clone();
        self.side_pins.extend(output_pins.iter().filter(|p| Some(*p) != target.as_ref()).cloned());
        self.keeps_output_limits = keeps_output_limits(swap, &output_pins);
        if let (true, Some(options), Some(scene)) = (self.prepare_failure.is_empty(), fanin_side_loads, scene) {
            self.input_nets = prepare_input_net_loads(swap, scene, options);
            for net in &self.input_nets.side_nets {
                self.side_pins.extend(net.loads.iter().filter(|l| !l.on_target).map(|l| l.pin.clone()));
            }
        }
    }

    /// `SequentialTimingEstimator::prepare`: none (with the reject) for a target the estimator
    /// cannot score; else the estimator — failed for a cell that sources a clock, a capture-cell
    /// target without a scene, or a prepare stage that failed. `Err` names what this port does
    /// not model.
    #[allow(clippy::too_many_arguments)]
    pub fn prepare(t: &Timer<'_, '_, '_>, target: &TargetView<'_>, rules: SideSlackRules, fanin_side_loads: Option<&FaninSideLoadOptions<'_>>, clock_source: bool, swappable: &[String], vt_equiv: &[String]) -> Result<Result<SequentialTimingEstimator, RegisterOutputReject>, String> {
        let cell = t.libs.link_cell(target.cell);
        let output = target.pin.rsplit_once('/').map(|(_, p)| p);
        let kind = match kind_for(cell, target.capture_cell, output) {
            Ok(kind) => kind,
            Err(reject) => return Ok(Err(reject)),
        };
        let mut out = SequentialTimingEstimator { kind, candidates: Vec::new(), checks: Vec::new(), prepare_failure: "", rules, launches: Vec::new(), target_pin: (!target.capture_cell).then(|| target.pin.to_string()), input_nets: InputNetLoads::default(), keeps_output_limits: Vec::new(), side_pins: Vec::new(), prepared_pins: None };
        let mut unmodelled = None;
        if clock_source {
            out.prepare_failure = "sequential_clock_source";
        } else if kind == FlipFlopKind::CaptureCell && target.scene.is_none() {
            out.prepare_failure = "sequential_unsupported_target_context";
        } else {
            out.candidates = candidate_cells(t.libs, target.cell, kind, output.unwrap_or(""), swappable, vt_equiv);
            let candidates = out.candidates.clone();
            let swap = FlipFlopSwap { t, inst: target.inst, cell: target.cell, candidates: &candidates };
            out.prepare_swap(&swap, target.capture_cell.then_some(target.endpoint_pin), target.scene, fanin_side_loads, &mut unmodelled);
        }
        match unmodelled {
            Some(what) => Err(what),
            None => Ok(Ok(out)),
        }
    }

    /// `candidateIndex`: a failed prepare leaves every candidate unscorable.
    fn candidate_index(&self, candidate_cell: &str) -> Result<usize, &'static str> {
        if !self.prepare_failure.is_empty() {
            return Err(self.prepare_failure);
        }
        self.candidates.iter().position(|c| c == candidate_cell).ok_or("sequential_missing_candidate_cell")
    }

    /// `SequentialTimingEstimator::estimate`, with each point's delta reported to `point` (`true`
    /// for a check, `false` for a launch; none when unscorable) for the printer.
    pub fn estimate_traced(&self, libs: &Libs, candidate_cell: &str, point: &mut dyn FnMut(bool, usize, Option<f64>)) -> SequentialResult {
        let index = match self.candidate_index(candidate_cell) {
            Ok(i) => i,
            Err(reason) => return SequentialResult::reject(reason),
        };
        if !self.keeps_output_limits[index] {
            return SequentialResult::reject("sequential_output_limit");
        }
        let missing = SequentialResult::reject("sequential_missing_candidate_model");
        let mut worst = WorstSlack::new();
        let mut target = WorstSlack::new();
        let mut negative = NegativeSlackGain { margin: f64::from(self.rules.slack_margin), gain: 0.0 };
        for (k, check) in self.checks.iter().enumerate() {
            let delta = check_slack_delta(libs, check, index);
            point(true, k, delta);
            let Some(delta) = delta else { return missing };
            let after = check.baseline_slack + delta;
            worst.add(check.baseline_slack, after);
            negative.add(check.baseline_slack, after);
            if check.gain_check {
                target.add(check.baseline_slack, after);
            }
        }
        for (k, launch) in self.launches.iter().enumerate() {
            let delta = launch_arrival_delta(libs, launch, index);
            point(false, k, delta);
            let Some(arrival_delta) = delta else { return missing };
            let after = launch.baseline_slack - arrival_delta;
            worst.add(launch.baseline_slack, after);
            negative.add(launch.baseline_slack, after);
            if self.target_pin.as_deref() == Some(launch.output_pin.as_str()) {
                target.add(launch.baseline_slack, after);
            }
        }
        if !target.before.is_finite() || !target.after.is_finite() {
            return SequentialResult::reject("sequential_missing_endpoint_check");
        }
        let worst_gain = worst.after - worst.before;
        let target_gain = target.after - target.before;
        let keeps_worst = worst_gain >= -WORST_SLACK_TOLERANCE;
        let mut result = SequentialResult {
            legal: true,
            gain: (if keeps_worst { worst_gain.max(target_gain.min(negative.gain)) } else { worst_gain }) as f32,
            worst_gain: worst_gain as f32,
            target_gain: target_gain as f32,
            reason: "sequential_estimate_legal",
        };
        if !check_input_net_loads(libs, &self.input_nets, &self.rules, index, &mut result) {
            return missing;
        }
        result
    }

    /// `SequentialTimingEstimator::estimate`.
    pub fn estimate(&self, libs: &Libs, candidate_cell: &str) -> SequentialResult {
        self.estimate_traced(libs, candidate_cell, &mut |_, _, _| {})
    }
}

/// `prepareInputNetLoads`: the other loads of the swapped cell's input nets that the options
/// select (`collectFaninSideNets`), priced by the candidates' cells in the scene.
fn prepare_input_net_loads(swap: &FlipFlopSwap<'_, '_, '_, '_>, scene: usize, options: &FaninSideLoadOptions<'_>) -> InputNetLoads {
    let t = swap.t;
    let g = &t.gs[scene];
    let slack = |v: usize, rf: Option<usize>| (t.slack)(scene, v, rf);
    let reader = Reader { libs: t.libs, g, parasitics: (t.parasitics)(scene), scene, equiv: t.equiv, dont_use: t.dont_use, slack: &slack, clock_pins: &t.clock_pins[scene], pin_id: t.pin_id, master_pins: t.master_pins, mm: MAX };
    InputNetLoads { side_nets: reader.collect_fanin_side_nets(swap.inst, options), scene, candidate_scene_cells: swap.candidates.iter().map(|c| t.libs.scene_cell(scene, c).map(|s| s.name.clone())).collect() }
}

#[cfg(test)]
mod tests {
    use super::*;
    use vyges_sta::liberty::MAX;

    /// A library of small registers, latches and a clock gate, each timing group with a scalar
    /// table, for the register classification rules.
    fn register_library() -> vyges_sta::liberty::Library {
        let t = |kind: &str| format!("{kind} (scalar) {{ values (\"0.1\") ; }}");
        let gate = format!("{} {} {} {}", t("cell_rise"), t("cell_fall"), t("rise_transition"), t("fall_transition"));
        let check = format!("{} {}", t("rise_constraint"), t("fall_constraint"));
        let edge = |from: &str| format!("timing () {{ related_pin : \"{from}\" ; timing_type : rising_edge ; {gate} }}");
        let comb = |from: &str| format!("timing () {{ related_pin : \"{from}\" ; timing_sense : positive_unate ; {gate} }}");
        let setup = |clk: &str| format!("timing () {{ related_pin : \"{clk}\" ; timing_type : setup_rising ; {check} }} timing () {{ related_pin : \"{clk}\" ; timing_type : hold_rising ; {check} }}");
        let input = |p: &str, extra: &str| format!("pin ({p}) {{ direction : input ; capacitance : 0.001 ; {extra} }}");
        let text = format!(
            r#"library (l) {{ delay_model : table_lookup ; time_unit : "1ns" ; capacitive_load_unit (1, pf) ;
            cell (FF) {{ ff (IQ, IQN) {{ clocked_on : "CK" ; next_state : "D" ; }} {ck} {d}
              pin (Q) {{ direction : output ; function : "IQ" ; {e} }} }}
            cell (STFF) {{ statetable ("CK D", "IQ") {{ table : "R L : - : L, R H : - : H, ~R - : - : N" ; }} {ck} {d}
              pin (Q) {{ direction : output ; function : "IQ" ; {e} }} }}
            cell (LAT) {{ latch (IQ, IQN) {{ enable : "G" ; data_in : "D" ; }} {g} {d2}
              pin (Q) {{ direction : output ; function : "IQ" ; {eg} {cd} }} }}
            cell (STLAT) {{ statetable ("G D", "IQ") {{ table : "H L : - : L, H H : - : H, L - : - : N" ; }} {g} {d2}
              pin (Q) {{ direction : output ; function : "IQ" ; {eg} {cd} }} }}
            cell (CG) {{ clock_gating_integrated_cell : latch_posedge ; statetable ("CK E", "IQ") {{ table : "L L : - : L, L H : - : H, H - : - : N" ; }}
              pin (CK) {{ direction : input ; clock : true ; clock_gate_clock_pin : true ; capacitance : 0.001 ; }}
              pin (E) {{ direction : input ; clock_gate_enable_pin : true ; capacitance : 0.001 ; {sck} }}
              pin (GCK) {{ direction : output ; clock_gate_out_pin : true ; state_function : "CK * IQ" ; {e} }} }}
            cell (FFR) {{ ff (IQ, IQN) {{ clocked_on : "CK" ; next_state : "D" ; clear : "!RN" ; }} {ck} {d}
              pin (RN) {{ direction : input ; capacitance : 0.001 ; timing () {{ related_pin : "CK" ; timing_type : recovery_rising ; {chk} }} }}
              pin (Q) {{ direction : output ; function : "IQ" ; {e} timing () {{ related_pin : "RN" ; timing_type : clear ; timing_sense : positive_unate ; {gate} }} }} }}
            cell (MACRO) {{ {ck} {d} pin (Q) {{ direction : output ; {e} }} }}
            cell (BUF) {{ pin (A) {{ direction : input ; capacitance : 0.001 ; }} pin (Z) {{ direction : output ; function : "A" ; {ca} }} }}
            }}"#,
            ck = input("CK", "clock : true ;"),
            d = input("D", &setup("CK")),
            d2 = input("D", &setup("G")),
            g = input("G", ""),
            sck = setup("CK"),
            e = edge("CK"),
            eg = edge("G"),
            cd = comb("D"),
            ca = comb("A"),
            chk = check,
            gate = gate,
        );
        vyges_sta::liberty::Library::read(&vyges_sta::liberty_parse::parse(&text).unwrap()).unwrap()
    }

    /// Rules (`registerOutputRejectReason`, `isFlipFlop`, `isRegisterBank`): an ff register and a
    /// statetable register (no ff group) are flip-flops — the arcs into the output decide, not
    /// the statetable. A latch is rejected for its latch group; a statetable latch, whose enable
    /// arc reads as clock-to-output, is rejected by its data-to-output arc from the checked data
    /// input. A clock gate is never a register; a cell with a clocked output and neither a
    /// sequential group nor a statetable (a macro) is not a flip-flop although its output is a
    /// register output; a combinational output has no clock-to-output arc; no cell or no output
    /// is its own reason. An asynchronous clear (a recovery check, a clear arc) is no
    /// transparency. A single-bit register is not a bank.
    #[test]
    fn the_arcs_into_an_output_decide_a_register() {
        let lib = register_library();
        let c = |n: &str| lib.cells.get(n);
        let why = |n: &str, o: &str| register_output_reject_reason(c(n), Some(o));
        assert_eq!(why("FF", "Q"), RegisterOutputReject::None);
        assert_eq!(why("STFF", "Q"), RegisterOutputReject::None);
        assert_eq!(why("FFR", "Q"), RegisterOutputReject::None, "a recovery check and a clear arc are not transparency");
        assert!(is_flip_flop(c("FF")) && is_flip_flop(c("STFF")));
        assert_eq!(why("LAT", "Q"), RegisterOutputReject::LatchGroup);
        assert_eq!(why("STLAT", "Q"), RegisterOutputReject::TransparentDataArc);
        assert!(!is_flip_flop(c("LAT")) && !is_flip_flop(c("STLAT")));
        assert_eq!(why("CG", "GCK"), RegisterOutputReject::ClockGate);
        assert!(!is_flip_flop(c("CG")));
        assert_eq!(why("MACRO", "Q"), RegisterOutputReject::None);
        assert!(!is_flip_flop(c("MACRO")));
        assert_eq!(why("BUF", "Z"), RegisterOutputReject::NoClkToQ);
        assert!(!is_flip_flop(c("BUF")));
        assert_eq!(register_output_reject_reason(None, Some("Q")), RegisterOutputReject::NoCellOrOutput);
        assert_eq!(register_output_reject_reason(c("FF"), None), RegisterOutputReject::NoCellOrOutput);
        assert!(!is_flip_flop(None));
        assert!(!is_register_bank(c("FF")));
        assert_eq!(RegisterOutputReject::TransparentDataArc.name(), "transparent_data_arc");
    }

    /// Rule (the arc-based register classifier, OpenROAD #12554 statetable registers): the
    /// statetable rows are never read. A shorthand table (an `H/L` input and next state standing
    /// for two rows, as multi-bit vendor libraries write it) classifies as its arcs do: a
    /// clock-edge flip-flop is a register, the same shorthand at a level is a latch by its
    /// data-to-output arc. A two-bit register whose last statetable is a scan lockup latch is
    /// still a register through the clock-to-output arcs of both outputs.
    #[test]
    fn shorthand_and_lockup_statetables_classify_by_their_arcs() {
        let t = |kind: &str| format!("{kind} (scalar) {{ values (\"0.1\") ; }}");
        let gate = format!("{} {} {} {}", t("cell_rise"), t("cell_fall"), t("rise_transition"), t("fall_transition"));
        let check = format!("{} {}", t("rise_constraint"), t("fall_constraint"));
        let edge = |from: &str| format!("timing () {{ related_pin : \"{from}\" ; timing_type : rising_edge ; {gate} }}");
        let data = |p: &str, clk: &str, kind: &str| format!("pin ({p}) {{ direction : input ; capacitance : 0.001 ; timing () {{ related_pin : \"{clk}\" ; timing_type : {kind} ; {check} }} }}");
        let input = |p: &str| format!("pin ({p}) {{ direction : input ; capacitance : 0.001 ; }}");
        let text = format!(
            r#"library (st) {{ delay_model : table_lookup ; time_unit : "1ns" ; capacitive_load_unit (1, pf) ;
            cell (HLFF) {{ statetable ("D CK", "IQ") {{ table : " -  ~R : - : N , H/L  R : - : H/L " ; }} {ck} {d}
              pin (Q) {{ direction : output ; function : "IQ" ; {eck} }} }}
            cell (HLLAT) {{ statetable ("D G", "IQ") {{ table : "H/L H : - : H/L , - L : - : N" ; }} {g} {dg}
              pin (Q) {{ direction : output ; function : "IQ" ; timing () {{ related_pin : "D" ; timing_sense : positive_unate ; {gate} }} {eg} }} }}
            cell (MBLU) {{ statetable ("D0 D1 CK", "IQ0 IQ1") {{ table : "H/L H/L R : - - : H/L H/L , - - ~R : - - : N N" ; }}
              statetable ("IQ1 CK", "LQ") {{ table : "H/L L : - : H/L , - H : - : N" ; }} {ck} {d0} {d1}
              pin (Q0) {{ direction : output ; function : "IQ0" ; {eck} }} pin (Q1) {{ direction : output ; function : "IQ1" ; {eck} }} }}
            }}"#,
            ck = "pin (CK) { direction : input ; clock : true ; capacitance : 0.001 ; }",
            d = data("D", "CK", "setup_rising"),
            d0 = data("D0", "CK", "setup_rising"),
            d1 = data("D1", "CK", "setup_rising"),
            g = input("G"),
            dg = data("D", "G", "setup_falling"),
            eck = edge("CK"),
            eg = edge("G"),
        );
        let lib = vyges_sta::liberty::Library::read(&vyges_sta::liberty_parse::parse(&text).unwrap()).unwrap();
        let c = |n: &str| lib.cells.get(n);
        assert!(c("HLFF").is_some_and(|c| c.has_statetable && c.sequentials.is_empty()));
        assert_eq!(register_output_reject_reason(c("HLFF"), Some("Q")), RegisterOutputReject::None);
        assert!(is_flip_flop(c("HLFF")));
        assert_eq!(register_output_reject_reason(c("HLLAT"), Some("Q")), RegisterOutputReject::TransparentDataArc);
        assert!(!is_flip_flop(c("HLLAT")));
        assert!(is_register_output(c("MBLU"), Some("Q0")) && is_register_output(c("MBLU"), Some("Q1")));
        assert!(is_flip_flop(c("MBLU")));
    }

    /// Rule (`TimingRole::genericRole`): a latch enable arc is a clock-to-output arc, so a latch
    /// output is rejected by its data arc (a latch arc), never by its enable arc.
    #[test]
    fn a_latch_enable_arc_reads_as_clock_to_output() {
        assert_eq!(generic_role(Role::LatchEnToQ), Role::RegClkToQ);
        assert_eq!(generic_role(Role::LatchDtoQ), Role::LatchDtoQ);
        assert_eq!(generic_role(Role::Recovery), Role::Setup);
        assert_eq!(generic_role(Role::RegSetClr), Role::RegSetClr);
    }

    /// Rule (`RepairTargetCollector::isCaptureCellPin`): a capture cell is a flip-flop (a
    /// statetable register included) that is not a clock gate, at a port with an exact setup
    /// check into it — a recovery check on an asynchronous clear does not make one, nor does a
    /// latch's data input or a macro's.
    #[test]
    fn a_capture_cell_port_has_a_setup_check_on_a_flip_flop() {
        let lib = register_library();
        let at = |cell: &str, port: &str| is_capture_cell_port(&lib.cells[cell], port);
        assert!(at("FF", "D"));
        assert!(at("STFF", "D"));
        assert!(at("FFR", "D"));
        assert!(!at("FFR", "RN"), "recovery is not setup");
        assert!(!at("FF", "CK"));
        assert!(!at("LAT", "D"), "a latch is no flip-flop");
        assert!(!at("CG", "E"), "a clock gate is never a capture cell");
        assert!(!at("MACRO", "D"), "no register function");
    }


    fn libs_of(lib: vyges_sta::liberty::Library) -> Libs {
        Libs { libs: vec![lib], scenes: vec!["default".into()], ..Default::default() }
    }

    /// Rule (`candidateCells`): the current cell and its swappable and VT-equivalent cells of the
    /// same kind, in the reference's `std::set<LibertyCell*>` order — allocation order, which is
    /// the library's file order, not name order. A capture-cell or bank candidate must be a
    /// flip-flop; a launch-cell candidate needs a register output of the target's name.
    #[test]
    fn candidates_follow_the_file_order_of_their_library() {
        let libs = libs_of(register_library());
        let none: [String; 0] = [];
        let names = |v: &[&str]| v.iter().map(|s| s.to_string()).collect::<Vec<String>>();
        assert_eq!(candidate_cells(&libs, "FFR", FlipFlopKind::CaptureCell, "Q", &names(&["STFF", "BUF"]), &names(&["FF"])), ["FF", "STFF", "FFR"]);
        assert_eq!(candidate_cells(&libs, "FF", FlipFlopKind::LaunchCell, "Q", &names(&["BUF", "MACRO", "LAT"]), &none), ["FF", "MACRO"]);
        assert_eq!(candidate_cells(&libs, "FF", FlipFlopKind::CaptureCell, "Q", &names(&["MACRO", "FF"]), &none), ["FF"]);
        // Across libraries: the read order (the reference's address order is not reproducible).
        let mut two = libs_of(register_library());
        let mut second = register_library();
        second.cells = second.cells.into_iter().map(|(k, mut c)| { c.name = format!("{k}_L"); (format!("{k}_L"), c) }).collect();
        second.cell_order = second.cell_order.iter().map(|c| format!("{c}_L")).collect();
        two.libs.push(second);
        assert_eq!(candidate_cells(&two, "FF", FlipFlopKind::CaptureCell, "Q", &names(&["FF_L", "STFF"]), &none), ["FF", "STFF", "FF_L"]);
    }

    /// A library with a two-bit register (two ff groups, one clock-to-output arc per bit) and a
    /// single-bit one.
    fn bank_library() -> vyges_sta::liberty::Library {
        let t = |kind: &str| format!("{kind} (scalar) {{ values (\"0.1\") ; }}");
        let gate = format!("{} {} {} {}", t("cell_rise"), t("cell_fall"), t("rise_transition"), t("fall_transition"));
        let check = format!("{} {}", t("rise_constraint"), t("fall_constraint"));
        let edge = format!("timing () {{ related_pin : \"CK\" ; timing_type : rising_edge ; {gate} }}");
        let d = |p: &str| format!("pin ({p}) {{ direction : input ; capacitance : 0.001 ; timing () {{ related_pin : \"CK\" ; timing_type : setup_rising ; {check} }} }}");
        let text = format!(
            r#"library (b) {{ delay_model : table_lookup ; time_unit : "1ns" ; capacitive_load_unit (1, pf) ;
            cell (MB) {{ ff (IQ0, IQN0) {{ clocked_on : "CK" ; next_state : "D0" ; }} ff (IQ1, IQN1) {{ clocked_on : "CK" ; next_state : "D1" ; }}
              pin (CK) {{ direction : input ; clock : true ; capacitance : 0.001 ; }} {d0} {d1}
              pin (Q0) {{ direction : output ; function : "IQ0" ; {edge} }} pin (Q1) {{ direction : output ; function : "IQ1" ; {edge} }}
              pin (T) {{ direction : output ; function : "D0" ; }} }}
            }}"#,
            d0 = d("D0"),
            d1 = d("D1"),
        );
        vyges_sta::liberty::Library::read(&vyges_sta::liberty_parse::parse(&text).unwrap()).unwrap()
    }

    /// Rule (`kindFor`): a capture-cell target's single-bit flip-flop is a capture cell; a bank is
    /// a bank whichever pin nominated it, even an output without a clock-to-output arc; a
    /// path-driver target needs a register output, else the reject names why.
    #[test]
    fn the_kind_comes_from_the_target_view_and_the_bits() {
        let regs = register_library();
        let bank = bank_library();
        assert_eq!(kind_for(regs.cells.get("FF"), true, Some("Q")), Ok(FlipFlopKind::CaptureCell));
        assert_eq!(kind_for(regs.cells.get("FF"), false, Some("Q")), Ok(FlipFlopKind::LaunchCell));
        assert_eq!(kind_for(regs.cells.get("BUF"), false, Some("Z")), Err(RegisterOutputReject::NoClkToQ));
        assert_eq!(kind_for(regs.cells.get("LAT"), true, Some("Q")), Err(RegisterOutputReject::LatchGroup));
        assert!(is_register_bank(bank.cells.get("MB")));
        assert_eq!(kind_for(bank.cells.get("MB"), true, Some("Q0")), Ok(FlipFlopKind::Bank));
        assert_eq!(kind_for(bank.cells.get("MB"), false, Some("Q1")), Ok(FlipFlopKind::Bank));
        // A bank is excused only the missing clock-to-output arc, not another reject.
        assert_eq!(kind_for(bank.cells.get("MB"), false, None), Err(RegisterOutputReject::NoCellOrOutput));
    }

    /// A data pin driven by a top-level port of 1 kOhm, with a candidate that adds `dcap`.
    fn port_input(dcap: f32) -> PreparedPinTiming {
        PreparedPinTiming { mm: Some(MAX), driver: PinDriver::TopLevelPort, port_drive_resistance: 1e3, current_connected_input_cap: 1e-15, candidate_connected_input_caps: vec![1e-15, 1e-15 + dcap], slew: 2e-12, ..PreparedPinTiming::default() }
    }

    fn ideal_clock() -> PreparedPinTiming {
        PreparedPinTiming { mm: Some(vyges_sta::liberty::MIN), driver: PinDriver::IdealClock, candidate_connected_input_caps: vec![0.0, 0.0], ..PreparedPinTiming::default() }
    }

    /// Rules (`estimateInputTimingForCap`): an ideal clock never moves; an unchanged load moves
    /// nothing whatever the driver; a top-level port moves the arrival by its drive resistance
    /// times the load change and keeps the slew; an unmodelled driver, or the flip-flop's own
    /// output, cannot be scored for a changed load.
    #[test]
    fn a_port_driver_moves_the_arrival_by_its_drive_resistance() {
        let libs = libs_of(register_library());
        assert_eq!(estimate_input_timing_for_cap(&libs, &ideal_clock(), f32::NAN), Some((0.0, 0.0)));
        let port = port_input(1e-14);
        assert_eq!(estimate_input_timing_for_cap(&libs, &port, 1e-15), Some((0.0, 2e-12)));
        let (delta, slew) = estimate_input_timing_for_cap(&libs, &port, 1.1e-14).unwrap();
        assert!((delta - 1e-11).abs() < 1e-15 && slew == 2e-12, "{delta} {slew}");
        let unmodeled = PreparedPinTiming { driver: PinDriver::Unmodeled, ..port.clone() };
        assert_eq!(estimate_input_timing_for_cap(&libs, &unmodeled, 1.1e-14), None);
        let own = PreparedPinTiming { driver: PinDriver::OwnClkToQ, ..port };
        assert_eq!(estimate_input_timing_for_cap(&libs, &own, 1.1e-14), None);
    }

    /// An estimator of FF's setup checks, each `(baseline slack, data load change, gain check)`,
    /// its candidates FF (unchanged) and FFX (the changes).
    fn checks_estimator(libs: &Libs, points: &[(f64, f32, bool)]) -> SequentialTimingEstimator {
        let ff = libs.link_cell("FF").unwrap();
        let set = ff.arc_sets.iter().position(|s| s.role == Role::Setup && s.to == "D").unwrap();
        let model = GateModelRef { scene: 0, cell: "FF".into(), set, arc: 0 };
        let margin = check_margin(libs, Some(&model), 0.0, 2e-12, 0.0).unwrap();
        let checks = points
            .iter()
            .map(|&(base, dcap, gain)| PreparedSetupHoldCheck { mm: MAX, data: port_input(dcap), clock: ideal_clock(), own_launch_clock: None, clock_check_slew_input: None, candidate_check_models: vec![Some(model.clone()), Some(model.clone())], related_out_cap: 0.0, baseline_check_margin: margin, check_derate: 1.0, baseline_slack: base, setup: true, ignore_clock_latency: false, gain_check: gain })
            .collect();
        SequentialTimingEstimator { kind: FlipFlopKind::CaptureCell, candidates: vec!["FF".into(), "FFX".into()], checks, prepare_failure: "", rules: SideSlackRules::default(), launches: Vec::new(), target_pin: None, input_nets: InputNetLoads::default(), keeps_output_limits: vec![true, true], side_pins: Vec::new(), prepared_pins: None }
    }

    fn close(a: f32, b: f64) -> bool {
        (f64::from(a) - b).abs() < 1e-16
    }

    /// Rules (`estimate`): the score is the change of the worst slack over every point; when that
    /// does not drop, the larger of it and the target's own gain bounded by the change of the
    /// points' summed slack below the margin. A swap that lowers the worst point scores that drop.
    #[test]
    fn the_score_is_the_worst_slack_or_the_bounded_target_gain() {
        let libs = libs_of(register_library());
        let r = checks_estimator(&libs, &[(-100e-12, -2e-14, true), (-180e-12, 0.0, false)]).estimate(&libs, "FFX");
        assert!(r.legal && r.reason == "sequential_estimate_legal");
        assert!(close(r.worst_gain, 0.0) && close(r.target_gain, 20e-12) && close(r.gain, 20e-12), "{r:?}");
        let r = checks_estimator(&libs, &[(-100e-12, -2e-14, true), (-180e-12, 0.0, false), (-50e-12, 1.5e-14, false)]).estimate(&libs, "FFX");
        assert!(close(r.gain, 5e-12), "another failing point's loss bounds the gain: {r:?}");
        let r = checks_estimator(&libs, &[(-100e-12, -2e-14, true), (-180e-12, 1e-14, false)]).estimate(&libs, "FFX");
        assert!(r.legal && close(r.worst_gain, -10e-12) && close(r.gain, -10e-12), "a lower worst slack is the score: {r:?}");
        let r = checks_estimator(&libs, &[(-100e-12, -2e-14, true)]).estimate(&libs, "FF");
        assert!(close(r.gain, 0.0), "the current cell moves nothing: {r:?}");
    }

    /// Rule (`NegativeSlackGain` at `SideSlackRules::slack_margin`): a point below the setup
    /// margin counts as failing, so lifting a point at +5 ps under a 15 ps margin is a gain.
    #[test]
    fn a_point_below_the_setup_margin_is_failing() {
        let libs = libs_of(register_library());
        let mut e = checks_estimator(&libs, &[(5e-12, -2e-14, true), (-180e-12, 0.0, false)]);
        assert!(close(e.estimate(&libs, "FFX").gain, 0.0));
        e.rules.slack_margin = 15e-12;
        assert!(close(e.estimate(&libs, "FFX").gain, 10e-12), "{:?}", e.estimate(&libs, "FFX"));
    }

    /// Rules (`estimate`, `candidateIndex`): a prepare failure is every candidate's reason; a cell
    /// that is not a candidate is `sequential_missing_candidate_cell`; a candidate that breaks an
    /// output limit is `sequential_output_limit`; without a point of the target's own the swap is
    /// `sequential_missing_endpoint_check`; an unscorable point is
    /// `sequential_missing_candidate_model`.
    #[test]
    fn unscorable_swaps_name_their_reason() {
        let libs = libs_of(register_library());
        let e = checks_estimator(&libs, &[(-100e-12, -2e-14, true)]);
        assert_eq!(e.estimate(&libs, "BUF").reason, "sequential_missing_candidate_cell");
        let mut failed = e.clone();
        failed.prepare_failure = "sequential_clock_source";
        assert_eq!(failed.estimate(&libs, "FFX"), SequentialResult::reject("sequential_clock_source"));
        let mut limited = e.clone();
        limited.keeps_output_limits = vec![true, false];
        assert_eq!(limited.estimate(&libs, "FFX").reason, "sequential_output_limit");
        assert_eq!(limited.estimate(&libs, "FF").reason, "sequential_estimate_legal");
        assert_eq!(checks_estimator(&libs, &[(-100e-12, -2e-14, false)]).estimate(&libs, "FFX").reason, "sequential_missing_endpoint_check");
        let mut unmodeled = e;
        unmodeled.checks[0].data.driver = PinDriver::Unmodeled;
        assert_eq!(unmodeled.estimate(&libs, "FFX").reason, "sequential_missing_candidate_model");
    }

    /// Rule (`OutputLimitSlacks::worsens`): a candidate may not make a limit fail, or fail by
    /// more than the current cell does; a limit already failing by as much, or still met, is kept.
    #[test]
    fn an_output_limit_may_not_fail_or_fail_more() {
        let slacks = |cap: f32, rise: f32| OutputLimitSlacks { cap, slew: [rise, f32::INFINITY] };
        assert!(slacks(-1.0, f32::INFINITY).worsens(&slacks(f32::INFINITY, f32::INFINITY)));
        assert!(slacks(-2.0, 1.0).worsens(&slacks(-1.0, 1.0)));
        assert!(!slacks(-1.0, 1.0).worsens(&slacks(-1.0, 1.0)));
        assert!(!slacks(0.5, 0.0).worsens(&slacks(1.0, 1.0)));
        assert!(slacks(1.0, -0.1).worsens(&slacks(1.0, 1.0)));
    }

    /// Rule (`replacementKeepsOutputLimits`, OpenROAD #12554, at apply): the replacement's output
    /// limits are checked again at the loads the output drives now, not those of the estimate. A
    /// smaller-limit flip-flop that fit two light loads no longer fits once a load earlier in the
    /// batch was swapped to a heavier cell; the current cell, with its larger limit, still does.
    #[test]
    fn the_output_limits_are_checked_again_at_the_loads_now() {
        let gate = "cell_rise (scalar) { values (\"0.1\") ; } cell_fall (scalar) { values (\"0.1\") ; } rise_transition (scalar) { values (\"0.1\") ; } fall_transition (scalar) { values (\"0.1\") ; }";
        let check = "rise_constraint (scalar) { values (\"0.1\") ; } fall_constraint (scalar) { values (\"0.1\") ; }";
        let ff = |name: &str, max_cap: f32| {
            format!(
                "cell ({name}) {{ ff (IQ, IQN) {{ clocked_on : \"CK\" ; next_state : \"D\" ; }} pin (CK) {{ direction : input ; clock : true ; capacitance : 0.001 ; }}
                 pin (D) {{ direction : input ; capacitance : 0.001 ; timing () {{ related_pin : \"CK\" ; timing_type : setup_rising ; {check} }} }}
                 pin (Q) {{ direction : output ; function : \"IQ\" ; max_capacitance : {max_cap} ; timing () {{ related_pin : \"CK\" ; timing_type : rising_edge ; {gate} }} }} }}"
            )
        };
        let buf = |name: &str, cap: f32| format!("cell ({name}) {{ pin (A) {{ direction : input ; capacitance : {cap} ; }} pin (Z) {{ direction : output ; function : \"A\" ; timing () {{ related_pin : \"A\" ; timing_sense : positive_unate ; {gate} }} }} }}");
        let text = format!(
            "library (o) {{ delay_model : table_lookup ; time_unit : \"1ns\" ; capacitive_load_unit (1, pf) ; {} {} {} {} }}",
            ff("FF", 0.010),
            ff("FFS", 0.005),
            buf("BUF", 0.002),
            buf("BIGBUF", 0.004)
        );
        let libs = libs_of(vyges_sta::liberty::Library::read(&vyges_sta::liberty_parse::parse(&text).unwrap()).unwrap());
        use vyges_sta::netlist::{inst, Net, Netlist, PortDir};
        let design = |load: &str| {
            let i = |k: usize, p: &str| Conn::Inst(k, p.into());
            Netlist {
                insts: vec![inst("r1", "FF"), inst("b1", "BUF"), inst("b2", load)],
                ports: vec![("clk".into(), PortDir::Input), ("d".into(), PortDir::Input)],
                nets: vec![
                    Net { name: "clk".into(), pins: vec![Conn::Port(0), i(0, "CK")] }.into(),
                    Net { name: "d".into(), pins: vec![Conn::Port(1), i(0, "D")] }.into(),
                    Net { name: "q".into(), pins: vec![i(0, "Q"), i(1, "A"), i(2, "A")] }.into(),
                ],
            }
        };
        let none = HashMap::new();
        let (equiv, dont_use, pin_id, master_pins, limits) = (Default::default(), BTreeSet::new(), HashMap::new(), HashMap::new(), Default::default());
        let slack = |_: usize, _: usize, _: Option<usize>| f32::INFINITY;
        let keeps = |load: &str, replacement: &str| {
            let netlist = design(load);
            let gs = [Graph::build(&libs.libs, &netlist).unwrap()];
            let parasitics = |_: usize| &none;
            let t = Timer { libs: &libs, gs: &gs, ss: &[], parasitics: &parasitics, equiv: &equiv, dont_use: &dont_use, clock_pins: &[], pin_id: &pin_id, master_pins: &master_pins, limits: &limits, slack: &slack };
            replacement_keeps_output_limits(&t, "r1", "FF", replacement)
        };
        // Two 2 fF loads: 4 fF fits the 5 fF limit.
        assert!(keeps("BUF", "FFS"));
        // A load swapped to 4 fF: 6 fF breaks it, where the current 10 fF limit holds.
        assert!(!keeps("BIGBUF", "FFS"));
        assert!(keeps("BIGBUF", "FF"));
    }

    /// Rule (`Resizer::driveResistance` of a top-level port, read by the flip-flop estimator for
    /// a port-driven data input, OpenROAD #12554): a port with a driving cell takes the drive
    /// resistance of the cell's `-pin` port; a port without one (`set_drive 0`, the only drive
    /// `read_sdc` passes here) moves nothing: 0.
    #[test]
    fn a_driving_cell_gives_a_port_its_drive_resistance() {
        let text = r#"library (p) { delay_model : table_lookup ; time_unit : "1ns" ; capacitive_load_unit (1, pf) ;
            lu_table_template (t) { variable_1 : input_net_transition ; variable_2 : total_output_net_capacitance ; index_1 ("0, 1") ; index_2 ("0, 2") ; }
            cell (DRV) { pin (A) { direction : input ; capacitance : 0.001 ; }
              pin (Z) { direction : output ; function : "A" ; timing () { related_pin : "A" ; timing_sense : positive_unate ;
                cell_rise (t) { values ("1, 1", "1, 1") ; } cell_fall (t) { values ("1, 1", "1, 1") ; }
                rise_transition (t) { values ("1, 3", "5, 9") ; } fall_transition (t) { values ("1, 5", "5, 9") ; } } } }
            cell (BUF) { pin (A) { direction : input ; capacitance : 0.001 ; } pin (Z) { direction : output ; function : "A" ; } } }"#;
        let libs = libs_of(vyges_sta::liberty::Library::read(&vyges_sta::liberty_parse::parse(text).unwrap()).unwrap());
        use vyges_sta::netlist::{inst, Net, Netlist, PortDir};
        let netlist = Netlist {
            insts: vec![inst("b1", "BUF"), inst("b2", "BUF")],
            ports: vec![("driven".into(), PortDir::Input), ("bare".into(), PortDir::Input)],
            nets: vec![Net { name: "driven".into(), pins: vec![Conn::Port(0), Conn::Inst(0, "A".into())] }.into(), Net { name: "bare".into(), pins: vec![Conn::Port(1), Conn::Inst(1, "A".into())] }.into()],
        };
        let mut g = Graph::build(&libs.libs, &netlist).unwrap();
        g.sdc.input_drive.insert("driven".into(), vyges_sta::graph::InputDrive { cell: "DRV".into(), from_port: Some("A".into()), to_port: "Z".into(), from_slews: [0.0; 2] });
        let none = HashMap::new();
        let parasitics = |_: usize| &none;
        let (equiv, dont_use, pin_id, master_pins, limits) = (Default::default(), BTreeSet::new(), HashMap::new(), HashMap::new(), Default::default());
        let slack = |_: usize, _: usize, _: Option<usize>| f32::INFINITY;
        let gs = [g];
        let t = Timer { libs: &libs, gs: &gs, ss: &[], parasitics: &parasitics, equiv: &equiv, dont_use: &dont_use, clock_pins: &[], pin_id: &pin_id, master_pins: &master_pins, limits: &limits, slack: &slack };
        let g = &gs[0];
        let port = |name: &str| (0..g.vertices.len()).find(|&v| g.is_port(v) && g.vname_is(v, name)).unwrap();
        // The larger edge: fall, 5 ns over 2 pF.
        assert_eq!(port_drive_resistance(&t, g, port("driven")), 5e-9f32 / 2e-12f32);
        assert_eq!(port_drive_resistance(&t, g, port("bare")), 0.0);
    }

    /// Rule (`edgeSlewLimits`, OpenROAD #12554): each edge of a register output is held at the
    /// port's limit or, when tighter, the clock-scoped limit of the output pin for that edge — the
    /// data-path limit of the clocks of its paths. A swap to a cell whose output slews past it
    /// does not keep the output limits; under a limit of the other edge only, or none, it does.
    #[test]
    fn a_clock_data_path_limit_binds_a_flip_flop_swap() {
        use crate::timed_fixture as fx;
        let libs = libs_of(fx::library());
        let (netlist, sdc) = (fx::netlist(), fx::sdc());
        let gs = [fx::graph(&libs.libs, &netlist, &sdc)];
        let ss = [fx::search(&gs[0], &sdc)];
        let none = HashMap::new();
        let parasitics = |_: usize| &none;
        let (equiv, dont_use, pin_id, master_pins) = (Default::default(), BTreeSet::new(), HashMap::new(), HashMap::new());
        let slack = |_: usize, _: usize, _: Option<usize>| f32::INFINITY;
        // dff's Q slews 0.1 ns, dff_slow's 0.2 ns.
        let cases: [(crate::timing::EdgeKindLimits, bool, &str); 5] = [
            ([[None; 2]; 2], true, "no clock limit"),
            ([[None; 2], [Some(0.15e-9), None]], false, "a rise-only data-path limit binds the rise edge"),
            ([[None; 2], [None, Some(0.15e-9)]], false, "a fall-only data-path limit binds the fall edge"),
            ([[Some(0.15e-9); 2], [None; 2]], true, "a clock-path limit does not bind a data pin"),
            ([[None; 2], [Some(0.25e-9); 2]], true, "a looser data-path limit"),
        ];
        let limits: Vec<crate::timing::Limits> = cases
            .iter()
            .map(|(c, _, _)| {
                let mut l = crate::timing::Limits::default();
                if *c != [[None; 2]; 2] {
                    l.clock_slew_limits.insert("c".into(), *c);
                }
                l
            })
            .collect();
        for ((_, want, why), limits) in cases.iter().zip(&limits) {
            let t = Timer { libs: &libs, gs: &gs, ss: &ss, parasitics: &parasitics, equiv: &equiv, dont_use: &dont_use, clock_pins: &[], pin_id: &pin_id, master_pins: &master_pins, limits, slack: &slack };
            assert_eq!(replacement_keeps_output_limits(&t, "f1", "dff", "dff_slow"), *want, "{why}");
        }
    }

    /// Rule (a `PathEndPathDelay` with a check arc, OpenROAD #12554): a set_max_delay ending at a
    /// register's data input is collected in the place of that input's setup check and scored
    /// like it — its baseline slack is the path delay's end slack and it carries the path delay's
    /// `-ignore_clock_latency` flag — and it is no failure of the visit.
    #[test]
    fn a_max_delay_end_at_a_register_input_is_scored_as_its_check() {
        use crate::timed_fixture as fx;
        let libs = libs_of(fx::library());
        let netlist = fx::netlist();
        let none = HashMap::new();
        let (equiv, dont_use, pin_id, master_pins, limits) = (Default::default(), BTreeSet::new(), HashMap::new(), HashMap::new(), Default::default());
        let slack = |_: usize, _: usize, _: Option<usize>| f32::INFINITY;
        let candidates = ["dff_slow".to_string()];
        let setup_checks = |path_delay: Option<bool>| {
            let mut sdc = fx::sdc();
            if let Some(ignore) = path_delay {
                sdc.path_delays.push(vyges_sta::sdc::PathDelay { from_pins: Vec::new(), from_clock: false, to_pins: vec!["f2/D".into()], to_clock: false, min_max: MAX, ignore_clk_latency: ignore, break_path: true, delay: 0.6e-9, false_path: false, multicycle: None, thrus: Vec::new(), group: None });
            }
            let gs = [fx::graph(&libs.libs, &netlist, &sdc)];
            let ss = [fx::search(&gs[0], &sdc)];
            let parasitics = |_: usize| &none;
            let cps = [gs[0].ideal_clock.iter().copied().collect::<BTreeSet<usize>>()];
            let t = Timer { libs: &libs, gs: &gs, ss: &ss, parasitics: &parasitics, equiv: &equiv, dont_use: &dont_use, clock_pins: &cps, pin_id: &pin_id, master_pins: &master_pins, limits: &limits, slack: &slack };
            let swap = FlipFlopSwap { t: &t, inst: "f2", cell: "dff", candidates: &candidates };
            let (mut checks, mut failure) = (Vec::new(), "");
            collect_setup_hold_checks(&swap, "f2/D", false, &mut checks, &mut failure);
            assert_eq!(failure, "", "a path-delay end is no failure");
            let worst = ss[0].slack_of(fx::vertex(&gs[0], "f2/D", false), MAX, None);
            checks.into_iter().filter(|c| c.setup).map(|c| (c.baseline_slack, c.ignore_clock_latency, f64::from(worst))).collect::<Vec<_>>()
        };
        let plain = setup_checks(None);
        assert!(!plain.is_empty() && plain.iter().all(|&(_, ignore, _)| !ignore));
        for ignore in [false, true] {
            let checks = setup_checks(Some(ignore));
            assert!(!checks.is_empty());
            assert!(checks.iter().all(|&(_, i, _)| i == ignore), "the check carries the path delay's flag");
            let base = checks.iter().map(|c| c.0).fold(f64::INFINITY, f64::min);
            assert_eq!(base, checks[0].2, "the baseline is the path delay end's slack");
            assert_ne!(base, plain.iter().map(|c| c.0).fold(f64::INFINITY, f64::min), "the 0.6 ns path delay, not the 1 ns clock, is checked");
        }
    }

    /// Rules (upstream TestDelayEstimatorMt `FlipFlopSwapScoresItsWorstSetupSlack` and
    /// `FlipFlopDrivingItsOwnDataInputIsScored`, on the clock-timed fixture): a launch flip-flop's
    /// estimator scores its own cell as no change (legal, every gain 0) and a candidate the same on
    /// every call and from every thread; a flip-flop whose Q drives its own D is still estimated —
    /// its launch is replayed — rather than given up for a missing check context or model.
    #[test]
    fn a_launch_flip_flop_estimate_is_stable_and_covers_its_own_feedback() {
        use crate::timed_fixture as fx;
        let libs = libs_of(fx::library());
        let sdc = fx::sdc();
        let none = HashMap::new();
        let (equiv, dont_use, pin_id, master_pins, limits) = (Default::default(), BTreeSet::new(), HashMap::new(), HashMap::new(), Default::default());
        let swappable = ["dff".to_string(), "dff_slow".to_string()];
        for feedback in [false, true] {
            let mut netlist = fx::netlist();
            if feedback {
                // f1/D leaves `in` for f1's own output net q1.
                let d = Conn::Inst(1, "D".into());
                for net in netlist.nets.iter_mut() {
                    let pins: Vec<Conn> = net.pins.iter().filter(|c| **c != d).cloned().collect();
                    let q1 = net.name == "q1";
                    *net = vyges_sta::netlist::Net { name: net.name.clone(), pins: if q1 { pins.into_iter().chain([d.clone()]).collect() } else { pins } }.into();
                }
            }
            let gs = [fx::graph(&libs.libs, &netlist, &sdc)];
            let ss = [fx::search(&gs[0], &sdc)];
            let parasitics = |_: usize| &none;
            let cps = [gs[0].ideal_clock.iter().copied().collect::<BTreeSet<usize>>()];
            let slack = |k: usize, v: usize, rf: Option<usize>| ss[k].slack_of(v, MAX, rf);
            let t = Timer { libs: &libs, gs: &gs, ss: &ss, parasitics: &parasitics, equiv: &equiv, dont_use: &dont_use, clock_pins: &cps, pin_id: &pin_id, master_pins: &master_pins, limits: &limits, slack: &slack };
            let target = TargetView { inst: "f1", cell: "dff", pin: "f1/Q", capture_cell: false, endpoint_pin: "", scene: None };
            let est = SequentialTimingEstimator::prepare(&t, &target, SideSlackRules::default(), None, false, &swappable, &[]).unwrap().unwrap();
            assert_eq!(est.kind, FlipFlopKind::LaunchCell, "feedback {feedback}");
            let identity = est.estimate(&libs, "dff");
            assert!(identity.legal, "feedback {feedback}: {}", identity.reason);
            assert_eq!((identity.gain, identity.target_gain), (0.0, 0.0), "feedback {feedback}");
            let swap = est.estimate(&libs, "dff_slow");
            assert_ne!(swap.reason, "sequential_missing_check_context", "feedback {feedback}");
            assert_ne!(swap.reason, "sequential_missing_candidate_model", "feedback {feedback}");
            let again: Vec<SequentialResult> = std::thread::scope(|sc| (0..4).map(|_| sc.spawn(|| est.estimate(&libs, "dff_slow"))).collect::<Vec<_>>().into_iter().map(|h| h.join().unwrap()).collect());
            for r in again {
                assert_eq!((r.legal, r.gain.to_bits(), r.target_gain.to_bits(), r.reason), (swap.legal, swap.gain.to_bits(), swap.target_gain.to_bits(), swap.reason), "feedback {feedback}");
            }
        }
    }
}
