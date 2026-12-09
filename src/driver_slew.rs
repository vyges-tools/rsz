// SPDX-License-Identifier: Apache-2.0
//! A driver's own slew violation: `RepairDesign::repairDriverSlew` (the smallest size of the
//! driver that fits the limit, else the one that violates least) and, when the violation stays,
//! `RepairDesign::findSlewLoadCap` (the load the driver may see, which then caps the buffered net).

use vyges_sta::graph::Graph;
use vyges_sta::liberty::{Cell, Model, Role, MAX};

use crate::order;
use crate::sizing::Sizing;
use crate::timing::{self, Limits};
use crate::trace::{g9, Trace};
use crate::Stop;

/// What `repairDriverSlew` reads about the driver's instance besides the graph.
pub struct Driver<'a> {
    /// The instance, its current cell, and the driver pin's port name.
    pub inst: &'a str,
    pub cell: &'a str,
    pub port: &'a str,
    /// `dontTouch(inst)`, and `isLogicStdCell(inst)`: a master of type CORE exactly.
    pub dont_touch: bool,
    /// Placed FIRM / LOCKED / COVER: it keeps its master (buffering repairs the net).
    pub fixed: bool,
    pub logic_std_cell: bool,
    /// `Resizer::clockSlewLimit(drvr_pin, corner)`: INF without a clock-scoped limit.
    pub clk_limit: f32,
}

/// A size candidate's slew limit in `repairDriverSlew`: its port's (`findSlewLimit`, design and
/// Liberty limits only), unless the driver pin's clock-scoped limit is tighter than that — or there
/// is no port limit at all — when the clock limit binds every size alike.
pub fn candidate_slew_limit(port_limit: (f32, bool), clk_limit: f32) -> (f32, bool) {
    let (limit, exists) = port_limit;
    if clk_limit < (if exists { limit } else { timing::INF }) {
        (clk_limit, true)
    } else {
        (limit, exists)
    }
}

/// `RepairDesign::checkDriverArcSlew(corner, inst, arc, load_cap, limit, violation)`: the arc's
/// slew at the lumped load from the slew on the instance's own input pin (for a register
/// clock-to-Q arc from an ideal clock pin, the ideal clock's slew at max — `idealClkSlew`: its
/// `set_clock_transition`, else 0); over the limit, the violation is the larger excess.
///
/// The pin's vertex is `pinLoadVertex(in_pin)`: a bidirect pin's load side, any other pin's one
/// vertex — an OUTPUT's too, for a cell with an arc from one output to another (a half adder's
/// inverted carry to its sum).
#[allow(clippy::too_many_arguments)]
fn check_driver_arc_slew(g: &Graph<'_>, inst: &str, from: &str, role: Role, arc: &vyges_sta::liberty::Arc, load_cap: f32, limit: f32, clocks: &std::collections::HashSet<usize>, violation: &mut f32) {
    let Model::Gate(model) = &arc.model else { return };
    let pin = format!("{inst}/{from}");
    let Some(v) = crate::timing::vertex_named(g, &pin, false).or_else(|| crate::timing::vertex_named(g, &pin, true)) else { return };
    let in_slew = if role == Role::RegClkToQ && clocks.contains(&v) { crate::timing::ideal_clk_slew(g, v, arc.from_rf, MAX) } else { g.slew[v][arc.from_rf][MAX] };
    let (_, arc_slew) = model.gate_delay(in_slew, load_cap);
    if arc_slew > limit {
        *violation = (arc_slew - limit).max(*violation);
    }
}

/// One `repairDriverSlew` candidate: its worst slew excess, the cell, whether it is a VT change
/// (not in the sizing set), its liberty area and leakage (`cellLeakage`, 0 without one).
#[derive(Debug, Clone, Copy)]
pub struct SizeCandidate<'c> {
    pub violation: f32,
    pub cell: &'c str,
    pub vt_change: bool,
    pub area: f32,
    pub leakage: f32,
}

/// The candidates' order (OpenROAD #12230 at the b6cfa691 pin): a non-violating candidate before
/// a violating one; violating ones by the smaller violation; non-violating ones the sizing set
/// before a VT change, then the smaller area, then the lower leakage. (Before: two non-violating
/// by area, otherwise by violation.)
pub fn size_candidate_less(a: &SizeCandidate<'_>, b: &SizeCandidate<'_>) -> bool {
    let (a_ok, b_ok) = (a.violation == 0.0, b.violation == 0.0);
    if a_ok != b_ok {
        return a_ok;
    }
    if !a_ok {
        return a.violation < b.violation;
    }
    if a.vt_change != b.vt_change {
        return !a.vt_change;
    }
    if a.area != b.area {
        return a.area < b.area;
    }
    a.leakage < b.leakage
}

/// `RepairDesign::repairDriverSlew(corner, drvr_pin)`, from the load cap on (OpenROAD #12230 at the
/// b6cfa691 pin): the candidates are every swappable size of the driver's cell, in
/// `getSwappableCells` order, then each size's VT equivalents (`getVTEquivCells`: none below two
/// VT categories) not seen yet, each once. A candidate without the driver's port is skipped. Each
/// is scored by its worst slew excess over its own port's margined limit (0 with no limit), over
/// the arcs TO the driver's port only (`timingArcSetsTo`: a multi-output cell's other outputs see
/// other loads); `std::ranges::sort` by [`size_candidate_less`] and the first. Returns the cell
/// to swap to, or `None` (a top-level port, dont_touch, not a CORE master, no swappable size, or
/// the cell it has). No candidate at all is RSZ-0144.
///
/// At the violating `corner` (`g` is its timer): each candidate's limit is its CORNER port's
/// (`findSlewLimit(port, corner)`); its arcs and their models are the LINK cell's (`timingArcSets()`
/// on the link cell — not the corner's models); the input slews are the corner's.
#[allow(clippy::too_many_arguments)]
pub fn repair_driver_slew(g: &Graph<'_>, corner: usize, d: &Driver<'_>, load_cap: f32, sizing: &Sizing<'_>, vt_category_count: usize, limits: &Limits, slew_margin: f64, clocks: &std::collections::HashSet<usize>, trace: &mut Trace) -> Result<Option<String>, Stop> {
    if d.dont_touch || d.fixed || !d.logic_std_cell {
        return Ok(None);
    }
    let equiv_cells = sizing.swappable_cells(d.cell)?;
    if equiv_cells.is_empty() {
        return Ok(None);
    }
    let mut seen: std::collections::HashSet<String> = std::collections::HashSet::new();
    let mut candidates: Vec<(String, bool)> = Vec::new();
    for size_cell in &equiv_cells {
        if seen.insert(size_cell.clone()) {
            candidates.push((size_cell.clone(), false));
        }
    }
    for size_cell in &equiv_cells {
        for vt_cell in sizing.vt_equiv_cells(size_cell, vt_category_count) {
            if seen.insert(vt_cell.clone()) {
                candidates.push((vt_cell, true));
            }
        }
    }
    let mut sizes: Vec<SizeCandidate<'_>> = Vec::new();
    for (size_cell, vt_change) in &candidates {
        let c = sizing.libs.link_cell(size_cell).expect("a link cell");
        if c.port(d.port).is_none() {
            continue;
        }
        let lib = sizing.libs.scene_library(corner, size_cell).expect("its library");
        let mut violation = 0.0f32;
        let port = sizing.libs.scene_cell(corner, size_cell).and_then(|sc| sc.port(d.port));
        let (limit, limit_exists) = candidate_slew_limit(
            match port {
                Some(p) => timing::find_slew_limit(lib, p.direction, p.max_transition, limits),
                None => (0.0, false),
            },
            d.clk_limit,
        );
        if limit_exists {
            let limit_w_margin = (f64::from(limit) * (1.0 - slew_margin / 100.0)) as f32;
            // The arcs to the driver's port; not checks, not tristate enable/disable, not
            // clock-tree path arcs (those roles carry no arcs here).
            for set in c.arc_sets.iter().filter(|s| s.to == d.port && !s.role.is_timing_check()) {
                for arc in &set.arcs {
                    check_driver_arc_slew(g, d.inst, &set.from, set.role, arc, load_cap, limit_w_margin, clocks, &mut violation);
                }
            }
        }
        crate::tpush!(trace, "rdsc|{size_cell}|{limit_exists}|{}|{}|{}", g9(f64::from(if limit_exists { limit } else { 0.0 })), g9(f64::from(violation)), g9(f64::from(c.area)));
        sizes.push(SizeCandidate { violation, cell: size_cell, vt_change: *vt_change, area: c.area, leakage: crate::sizing::cell_leakage(c).unwrap_or(0.0) });
    }
    if sizes.is_empty() {
        return Err(Stop::error("RSZ-0144", format!("sizes list empty for cell {}\n", d.cell)));
    }
    // `std::ranges::sort`: libc++'s introsort, so a tie in a longer list is ordered by its
    // partitioning, not by input order.
    order::libcxx_sort_by(&mut sizes, size_candidate_less);
    let selected = sizes[0].cell;
    crate::tpush!(trace, "rdsel|{selected}");
    Ok((selected != d.cell).then(|| selected.to_string()))
}

/// `Resizer::gateDelays(drvr_port, load_cap, …)` as `gateSlewDiff` reads it: over the arcs into
/// the port (no checks), each at the target slew of its input transition, the larger slew per
/// output transition (from −INF); then the larger of rise and fall.
fn gate_slew(cell: &Cell, port: &str, load_cap: f32, tgt_slews: [f32; 2]) -> f32 {
    let mut slews = [-timing::INF; 2];
    for set in cell.arc_sets.iter().filter(|s| s.to == port && !s.role.is_timing_check()) {
        for arc in &set.arcs {
            if let Model::Gate(m) = &arc.model {
                let (_, slew) = m.gate_delay(tgt_slews[arc.from_rf], load_cap);
                slews[arc.to_rf] = slews[arc.to_rf].max(slew);
            }
        }
    }
    slews[0].max(slews[1])
}

/// `RepairDesign::findSlewLoadCap(drvr_port, slew, corner)`: with no drive resistance (the LINK
/// port's), INF; otherwise a bisection in double between 0 and `2 · slew / R` (doubled while the
/// slew still fits) to within 1 %, on `gateSlewDiff` — the load passed to the timer as float, the
/// arcs' models the CORNER's (`scene_cell`) — returning the lower bound.
pub fn find_slew_load_cap(link: &Cell, scene_cell: &Cell, port: &str, slew: f64, tgt_slews: [f32; 2], trace: &mut Trace) -> f64 {
    let cell = scene_cell;
    let drvr_res = f64::from(link.drive_resistance(port));
    if drvr_res == 0.0 {
        return f64::from(timing::INF);
    }
    let diff = |cap: f64| f64::from(gate_slew(cell, port, cap as f32, tgt_slews)) - slew;
    let mut cap1 = 0.0f64;
    let mut cap2 = slew / drvr_res * 2.0;
    let tol = 0.01;
    let mut diff1 = diff(cap2);
    crate::tpush!(trace, "slc0|{}|{}|{}|{}", g9(drvr_res), g17(slew), g17(cap2), g17(diff1));
    while (cap1 - cap2).abs() > cap1.max(cap2) * tol {
        crate::tpush!(trace, "slc|{}|{}|{}", g17(cap1), g17(cap2), g17(diff1));
        if diff1 < 0.0 {
            cap1 = cap2;
            cap2 *= 2.0;
            diff1 = diff(cap2);
        } else {
            let cap3 = (cap1 + cap2) / 2.0;
            let diff2 = diff(cap3);
            if diff2 < 0.0 {
                cap1 = cap3;
            } else {
                cap2 = cap3;
                diff1 = diff2;
            }
        }
    }
    cap1
}

fn g17(x: f64) -> String {
    crate::trace::g(x, 17)
}

#[cfg(test)]
mod tests {
    use super::*;
    use vyges_sta::liberty::Library;

    /// Upstream rule (`RepairDesign::repairDriverSlew`, OpenROAD #12554 era): `findSlewLimit` sees
    /// only design and Liberty limits; a clock `-data_path` / `-clock_path` limit on the driver
    /// binds every size the same way when tighter than the port's, or when the port has none.
    #[test]
    fn a_tighter_clock_slew_limit_binds_every_size() {
        assert_eq!(candidate_slew_limit((100.0, true), 40.0), (40.0, true));
        assert_eq!(candidate_slew_limit((30.0, true), 40.0), (30.0, true));
        assert_eq!(candidate_slew_limit((0.0, false), 40.0), (40.0, true));
        assert_eq!(candidate_slew_limit((0.0, false), timing::INF), (0.0, false));
        assert_eq!(candidate_slew_limit((100.0, true), timing::INF), (100.0, true));
    }
    use vyges_sta::liberty_parse::parse as lparse;

    fn cell(r: f32) -> Library {
        let text = format!(
            r#"library (t) {{ time_unit : "1ns" ; capacitive_load_unit (1, ff) ;
              lu_table_template (t) {{ variable_1 : input_net_transition ; variable_2 : total_output_net_capacitance ; index_1 ("0, 1") ; index_2 ("0, 10") ; }}
              cell (D) {{ pin (A) {{ direction : input ; }} pin (Z) {{ direction : output ; function : "A" ;
                timing () {{ related_pin : "A" ; timing_sense : positive_unate ;
                  cell_rise (t) {{ values ("0, {r}", "0, {r}") ; }} rise_transition (t) {{ values ("0, {r}", "0, {r}") ; }}
                  cell_fall (t) {{ values ("0, {r}", "0, {r}") ; }} fall_transition (t) {{ values ("0, {r}", "0, {r}") ; }} }} }} }} }}"#
        );
        Library::read(&lparse(&text).unwrap()).unwrap()
    }

    /// Rule (`repairDriverSlew` candidate order, OpenROAD #12230): non-violating first; among
    /// violating, the smaller violation; among non-violating, the sizing set before a VT change,
    /// then the smaller area, then the lower leakage.
    #[test]
    fn non_violating_sizes_first_then_the_sizing_set_area_and_leakage() {
        let c = |violation: f32, vt_change: bool, area: f32, leakage: f32| SizeCandidate { violation, cell: "x", vt_change, area, leakage };
        assert!(size_candidate_less(&c(0.0, true, 9.0, 9.0), &c(0.1, false, 1.0, 1.0)));
        assert!(!size_candidate_less(&c(0.2, false, 1.0, 1.0), &c(0.1, false, 9.0, 9.0)));
        assert!(size_candidate_less(&c(0.0, false, 9.0, 9.0), &c(0.0, true, 1.0, 1.0)));
        assert!(size_candidate_less(&c(0.0, true, 1.0, 9.0), &c(0.0, true, 2.0, 1.0)));
        assert!(size_candidate_less(&c(0.0, false, 1.0, 1.0), &c(0.0, false, 1.0, 2.0)));
        assert!(!size_candidate_less(&c(0.0, false, 1.0, 1.0), &c(0.0, false, 1.0, 1.0)));
    }

    // Rule (findSlewLoadCap): the bisection keeps the LOWER bound, and stops within 1 % — on a
    // linear slew of r·C/10 (ns per fF) the answer is just under the load that meets the slew.
    #[test]
    fn the_slew_load_cap_is_the_lower_bound_within_one_percent() {
        let lib = cell(1.0);
        let c = &lib.cells["D"];
        // Slew 0.1 ns per fF; a 0.5 ns limit ⇒ 5 fF.
        let cap = find_slew_load_cap(c, c, "Z", 0.5e-9, [0.0, 0.0], &mut Trace::default());
        assert!(cap <= 5e-15 && cap > 5e-15 * 0.99, "{cap}");
    }

    // Rule (checkDriverArcSlew reads `graph_->slew(graph_->pinLoadVertex(in_pin))`, and an output
    // pin's load vertex is its one vertex): an arc from an output to an output is scored, from that
    // output's slew. At 5 ns on CN the arc CN -> S gives 5 ns: 4 ns over a 1 ns limit.
    #[test]
    fn an_arc_from_an_output_is_scored_from_that_outputs_slew() {
        use vyges_sta::netlist::{Conn, Net, Netlist, PortDir};
        let text = r#"library (t) { time_unit : "1ns" ; capacitive_load_unit (1, ff) ;
              lu_table_template (t) { variable_1 : input_net_transition ; variable_2 : total_output_net_capacitance ; index_1 ("0, 10") ; index_2 ("0, 10") ; }
              cell (HA) { pin (A) { direction : input ; } pin (CN) { direction : output ; function : "!A" ;
                timing () { related_pin : "A" ; timing_sense : negative_unate ;
                  cell_rise (t) { values ("0, 0", "0, 0") ; } rise_transition (t) { values ("0, 0", "0, 0") ; }
                  cell_fall (t) { values ("0, 0", "0, 0") ; } fall_transition (t) { values ("0, 0", "0, 0") ; } } }
                pin (S) { direction : output ; function : "A" ;
                timing () { related_pin : "CN" ; timing_sense : negative_unate ;
                  cell_rise (t) { values ("0, 0", "0, 0") ; } rise_transition (t) { values ("0, 0", "10, 10") ; }
                  cell_fall (t) { values ("0, 0", "0, 0") ; } fall_transition (t) { values ("0, 0", "10, 10") ; } } } } }"#;
        let libs = vec![Library::read(&lparse(text).unwrap()).unwrap()];
        let i = |p: &str| Conn::Inst(0, p.into());
        let net = |n: &str, pins: Vec<Conn>| Net { name: n.into(), pins }.into();
        let netlist = Netlist {
            insts: vec![vyges_sta::netlist::inst("h", "HA")],
            ports: vec![("a".into(), PortDir::Input), ("cn".into(), PortDir::Output), ("s".into(), PortDir::Output)],
            nets: vec![net("a", vec![i("A"), Conn::Port(0)]), net("cn", vec![i("CN"), Conn::Port(1)]), net("s", vec![i("S"), Conn::Port(2)])],
        };
        let mut g = Graph::build(&libs, &netlist).unwrap();
        let cn = crate::timing::vertex_named(&g, "h/CN", true).unwrap();
        for at in g.slew[cn].iter_mut() {
            at[MAX] = 5e-9;
        }
        let set = libs[0].cells["HA"].arc_sets.iter().find(|s| s.from == "CN").expect("CN -> S");
        let mut violation = 0.0;
        for arc in &set.arcs {
            check_driver_arc_slew(&g, "h", &set.from, set.role, arc, 0.0, 1e-9, &Default::default(), &mut violation);
        }
        assert!((violation - 4e-9).abs() < 1e-15, "{violation}");
    }

    // Rule (findSlewLoadCap): no drive resistance ⇒ INF, no search.
    #[test]
    fn no_drive_resistance_is_no_limit() {
        let lib = cell(0.0);
        let mut t = Trace::default();
        assert_eq!(find_slew_load_cap(&lib.cells["D"], &lib.cells["D"], "Z", 0.5e-9, [0.0, 0.0], &mut t), f64::from(timing::INF));
        assert!(t.lines.is_empty());
    }
}
