//! `repair_power` (OpenROAD #12180): batched VT swaps that spend positive setup slack for less
//! power, and the VT budgets (`-vt_budget {lib_cells percent ...}`) that cap the share of logic
//! cells in a group of library cells.
//!
//! The pieces here follow the reference's names: `rsz::parse_vt_budget` (Resizer.tcl),
//! `VtBudgetCounts` and `reportVtBudgets` (VtBudget.cc), `higherVtCells`
//! (PowerVtSwapGenerator.cc).

use std::collections::HashSet;

/// `VtBudget`: library cells (by name) and the most of the design's logic cells, in percent,
/// that may be on them.
#[derive(Debug, Clone, PartialEq)]
pub struct VtBudget {
    pub cells: Vec<String>,
    pub max_percent: f32,
}

/// A Tcl list's words: braces group (one level kept as the word), whitespace separates.
pub fn tcl_list(s: &str) -> Vec<String> {
    let mut out = Vec::new();
    let b = s.as_bytes();
    let mut i = 0;
    while i < b.len() {
        if b[i].is_ascii_whitespace() {
            i += 1;
            continue;
        }
        if b[i] == b'{' {
            let (mut depth, mut j) = (1, i + 1);
            while j < b.len() && depth > 0 {
                match b[j] {
                    b'{' => depth += 1,
                    b'}' => depth -= 1,
                    _ => {}
                }
                j += 1;
            }
            out.push(s[i + 1..j.saturating_sub(1).max(i + 1)].to_string());
            i = j;
        } else {
            let j = (i..b.len()).find(|&j| b[j].is_ascii_whitespace()).unwrap_or(b.len());
            out.push(s[i..j].to_string());
            i = j;
        }
    }
    out
}

/// The outcome of `rsz::parse_vt_budget`: the budgets and the warnings printed on the way, or
/// the error that ends the command (its code, and every line printed up to and with it).
pub type ParsedVtBudgets = Result<(Vec<VtBudget>, Vec<String>), (&'static str, Vec<String>)>;

/// `rsz::parse_vt_budget`: the value must be a non-empty list of (cells, percent) pairs, else
/// RSZ-3271. Per pair, in order: the percent is checked first (`sta::check_percent`, STA-0576),
/// then the cells are looked up (`get_lib_cells_arg ... sta_warn`: each pattern that matches no
/// library cell warns STA-0122); a pair whose patterns match nothing is RSZ-3272. `find` gives a
/// pattern's matches over every library.
pub fn parse_vt_budget(value: &str, find: &dyn Fn(&str) -> Vec<String>) -> ParsedVtBudgets {
    let words = tcl_list(value);
    if words.is_empty() || !words.len().is_multiple_of(2) {
        return Err(("RSZ-3271", vec!["[ERROR RSZ-3271] -vt_budget must be pairs of library cells and a percent.".into()]));
    }
    let mut lines = Vec::new();
    let mut budgets = Vec::new();
    for pair in words.chunks(2) {
        let (cells, percent) = (&pair[0], &pair[1]);
        let p: Option<f64> = percent.trim().parse().ok().filter(|p: &f64| (0.0..=100.0).contains(p));
        let Some(p) = p else {
            lines.push(format!("[ERROR STA-0576] -vt_budget '{percent}' is not between 0 and 100."));
            return Err(("STA-0576", lines));
        };
        let mut found = Vec::new();
        for pattern in tcl_list(cells) {
            let m = find(&pattern);
            if m.is_empty() {
                lines.push(format!("[WARNING STA-0122] cell '{pattern}' not found."));
            }
            found.extend(m);
        }
        if found.is_empty() {
            lines.push(format!("[ERROR RSZ-3272] -vt_budget {cells} matches no library cell."));
            return Err(("RSZ-3272", lines));
        }
        budgets.push(VtBudget { cells: found, max_percent: p as f32 });
    }
    Ok((budgets, lines))
}

/// What `VtBudgetCounts::count` reads of one leaf instance.
#[derive(Debug, Clone)]
pub struct InstVt {
    pub cell: String,
    /// `isLogicStdCell`.
    pub logic: bool,
    /// `swappableDriverPins` is not empty.
    pub movable: bool,
    /// `higherVtCells` of its cell.
    pub higher: Vec<String>,
}

/// `VtBudgetCounts`: the logic cells on each budget's cells and which swaps keep the budgets. A
/// swap may not raise a group past its limit, nor one already past it; in a run that lowers the
/// budgets, a swap must also take its instance out of a group past its limit.
#[derive(Debug, Clone)]
pub struct VtBudgetCounts {
    groups: Vec<(HashSet<String>, f32)>,
    lowering: bool,
    total: i32,
    counts: Vec<i32>,
    locked: Vec<i32>,
}

impl VtBudgetCounts {
    pub fn new(budgets: &[VtBudget], lowering: bool) -> VtBudgetCounts {
        VtBudgetCounts {
            groups: budgets.iter().map(|b| (b.cells.iter().cloned().collect(), b.max_percent)).collect(),
            lowering,
            total: 0,
            counts: vec![0; budgets.len()],
            locked: vec![0; budgets.len()],
        }
    }

    pub fn empty(&self) -> bool {
        self.counts.is_empty()
    }

    pub fn lowering(&self) -> bool {
        self.lowering
    }

    fn contains(&self, group: usize, cell: &str) -> bool {
        self.groups[group].0.contains(cell)
    }

    /// `count`: over the leaf instances with a liberty cell that are logic cells, each counts in
    /// every group holding its cell; one that cannot leave a group (no swappable driver, or no
    /// higher VT outside the group) is locked there and raises that group's limit.
    pub fn count(&mut self, insts: &[InstVt]) {
        if self.empty() {
            return;
        }
        self.total = 0;
        self.counts.iter_mut().for_each(|c| *c = 0);
        self.locked.iter_mut().for_each(|c| *c = 0);
        for inst in insts.iter().filter(|i| i.logic) {
            self.total += 1;
            for g in 0..self.counts.len() {
                if !self.contains(g, &inst.cell) {
                    continue;
                }
                self.counts[g] += 1;
                let can_leave = inst.movable && inst.higher.iter().any(|to| !self.contains(g, to));
                if !can_leave {
                    self.locked[g] += 1;
                }
            }
        }
    }

    pub fn max_percent(&self, group: usize) -> f32 {
        self.groups[group].1
    }

    /// `limit`: the budget's share of the logic cells, rounded down (a hair above, so an exact
    /// share is not lost to the double's rounding).
    pub fn limit(&self, group: usize) -> i32 {
        (f64::from(self.max_percent(group)) / 100.0 * f64::from(self.total) + 1e-6).floor() as i32
    }

    fn effective_limit(&self, group: usize) -> i32 {
        self.limit(group).max(self.locked[group])
    }

    pub fn excess(&self) -> i32 {
        (0..self.counts.len()).map(|g| (self.counts[g] - self.effective_limit(g)).max(0)).sum()
    }

    pub fn met(&self) -> bool {
        self.excess() == 0
    }

    /// `admits`: a swap into a group at or past its limit is refused; while lowering, a swap
    /// must take its instance out of a group past its limit.
    pub fn admits(&self, from: &str, to: &str) -> bool {
        let mut lowers = false;
        for g in 0..self.counts.len() {
            let (was, is) = (self.contains(g, from), self.contains(g, to));
            if is && !was && self.counts[g] >= self.effective_limit(g) {
                return false;
            }
            if was && !is && self.counts[g] > self.effective_limit(g) {
                lowers = true;
            }
        }
        !self.lowering || lowers
    }

    /// `move`: the counts after one instance moves from one cell to the other.
    pub fn move_cell(&mut self, from: &str, to: &str) {
        for g in 0..self.counts.len() {
            self.counts[g] += i32::from(self.contains(g, to)) - i32::from(self.contains(g, from));
        }
    }

    pub fn size(&self) -> usize {
        self.counts.len()
    }

    pub fn group_count(&self, group: usize) -> i32 {
        self.counts[group]
    }

    pub fn total(&self) -> i32 {
        self.total
    }

    pub fn locked(&self, group: usize) -> i32 {
        self.locked[group]
    }
}

/// `reportVtBudgets`: before the run each budget's share (RSZ-3265), and RSZ-3268 when more of
/// its cells are locked than its limit; after it, RSZ-3266 when met, else RSZ-3269.
pub fn report_vt_budgets(c: &VtBudgetCounts, after_run: bool) -> Vec<String> {
    let mut out = Vec::new();
    for g in 0..c.size() {
        let count = c.group_count(g);
        let share = if c.total() > 0 { 100.0f32 * count as f32 / c.total() as f32 } else { 0.0 };
        if !after_run {
            out.push(format!("[INFO RSZ-3265] VT budget {}: {} of {} logic cells ({:.2}%), limit {}%.", g + 1, count, c.total(), share, c.max_percent(g)));
            if c.locked(g) > c.limit(g) {
                out.push(format!("[WARNING RSZ-3268] VT budget {}: {} of its cells cannot change VT, more than its limit of {}.", g + 1, c.locked(g), c.limit(g)));
            }
        } else if count > c.limit(g) {
            out.push(format!("[WARNING RSZ-3269] VT budget {} not met: {} of {} logic cells ({:.2}%), limit {}%.", g + 1, count, c.total(), share, c.max_percent(g)));
        } else {
            out.push(format!("[INFO RSZ-3266] VT budget {} met: {} of {} logic cells ({:.2}%).", g + 1, count, c.total(), share));
        }
    }
    out
}

/// `higherVtCells`: the VT equivalents (`getVTEquivCells`, least leakage first) before the cell
/// itself: those that leak less, slowest first. None when the cell is not among them.
pub fn higher_vt_cells(vt_equiv: &[String], cell: &str) -> Vec<String> {
    match vt_equiv.iter().position(|c| c == cell) {
        Some(k) => vt_equiv[..k].to_vec(),
        None => Vec::new(),
    }
}

/// `PowerModel::PinInput`: one pin of a prepared instance.
#[derive(Debug, Clone, PartialEq)]
pub struct PinInput {
    pub port: String,
    pub output: bool,
    /// Transitions per second (the activity read at `init`).
    pub density: f32,
    /// An input pin's slew per `[rise, fall]` (0 when not finite, negative or unbounded).
    pub slews: [f32; 2],
    /// An output pin's load (`loadCap(pin, scene, max)`).
    pub load_cap: f32,
}

/// `PowerModel::Anchor`: the timer's power of the instance at `init` and the cell it had then.
#[derive(Debug, Clone, PartialEq)]
pub struct Anchor {
    pub cell: String,
    pub leakage: f32,
    pub internal: f32,
}

/// `PowerModel::InstInput`: a prepared instance — its anchor, its cell now, the supply voltage
/// and its pins.
#[derive(Debug, Clone, PartialEq)]
pub struct InstInput {
    pub anchor: Anchor,
    pub cell: String,
    pub voltage: f32,
    pub pins: Vec<PinInput>,
}

/// `sanitize_slew` of `PowerModel::prepare`: a slew that is not finite, negative or at the
/// unbounded value reads 0.
pub fn sanitize_slew(slew: f32) -> f32 {
    if !slew.is_finite() || slew < 0.0 || slew >= crate::timing::INF * 0.5 {
        0.0
    } else {
        slew
    }
}

/// What the power model reads of the libraries: the scene cell of a cell name (its power groups,
/// arcs and pin capacitances), and the cell leakage (`Resizer::cellLeakage`) of a scene cell.
pub struct PowerLibs<'a> {
    pub scene_cell: &'a dyn Fn(&str) -> Option<&'a vyges_sta::liberty::Cell>,
    pub leakage: &'a dyn Fn(&vyges_sta::liberty::Cell) -> Option<f32>,
}

fn find_pin<'p>(inst: &'p InstInput, port: &str) -> Option<&'p PinInput> {
    inst.pins.iter().find(|p| p.port == port)
}

/// `PowerModel::energy`: the instance's table energy per second with `cell`. Per pin of the
/// instance the cell has, each internal power group's table energy is the mean of its rise and
/// fall values, read at the related pin's slew on the triggering edge (a negative-unate arc
/// flips it, a clock-to-output arc reads the active clock edge) and at the pin's load; groups
/// are averaged per related pin, and an output's transitions are split over its related pins by
/// their densities.
pub fn energy(inst: &InstInput, cell: &str, libs: &PowerLibs<'_>) -> f32 {
    use vyges_sta::liberty::{Role, FALL, RISE};
    let Some(sc) = (libs.scene_cell)(cell) else { return 0.0 };
    let mut energy = 0.0f32;
    for pin in &inst.pins {
        if sc.port(&pin.port).is_none() {
            continue;
        }
        let mut groups: Vec<(Option<&str>, f32, i32)> = Vec::new();
        for power in sc.internal_powers.iter().filter(|ip| ip.port == pin.port) {
            let related = power.related.as_deref();
            let from = match related {
                Some(r) if pin.output => find_pin(inst, r),
                _ => Some(pin),
            };
            let Some(from) = from else { continue };
            let (mut negative_unate, mut seq_clk_rf) = (false, None);
            if let (true, Some(r)) = (pin.output, related) {
                if let Some(k) = sc.arc_sets.iter().position(|a| a.from == r && a.to == pin.port) {
                    // `sense() == negative_unate`: every arc flips its edge (the sense as the
                    // reader made the arcs, stated or derived from the function).
                    let set = &sc.arc_sets[k];
                    negative_unate = !set.arcs.is_empty() && set.arcs.iter().all(|a| a.from_rf != a.to_rf);
                    if set.role == Role::RegClkToQ {
                        seq_clk_rf = set.arcs.first().map(|a| a.from_rf);
                    }
                }
            }
            let mut table_energy = 0.0f32;
            for rf in [RISE, FALL] {
                let from_rf = seq_clk_rf.unwrap_or(if negative_unate { 1 - rf } else { rf });
                let val = vyges_sta::power::internal_energy(power.models[rf].as_ref(), from.slews[from_rf], pin.load_cap);
                if val.is_finite() {
                    table_energy += val;
                }
            }
            match groups.iter_mut().find(|g| g.0 == related) {
                Some(g) => {
                    g.1 += table_energy / 2.0;
                    g.2 += 1;
                }
                None => groups.push((related, table_energy / 2.0, 1)),
            }
        }
        let mut density_sum = 0.0f32;
        if pin.output {
            for g in &groups {
                density_sum += g.0.and_then(|r| find_pin(inst, r)).map_or(0.0, |f| f.density);
            }
        }
        for g in &groups {
            let mut weight = 1.0f32;
            if let (true, Some(r), true) = (pin.output, g.0, density_sum > 0.0) {
                weight = find_pin(inst, r).map_or(0.0, |f| f.density) / density_sum;
            }
            energy += pin.density * weight * g.1 / g.2 as f32;
        }
    }
    energy
}

/// `PowerModel::gain`: the watts saved by swapping the prepared instance to `cell` (negative
/// when it costs). The anchor's leakage scaled by the cell leakage change, its internal power
/// scaled by the table energy change, and on each input pin the fanin net's switching power for
/// the pin capacitance change (`0.5 V^2 density dC`); not finite reads 0.
pub fn gain(inst: &InstInput, cell: &str, libs: &PowerLibs<'_>) -> f32 {
    let anchor = &inst.anchor;
    let leak = |c: &str| (libs.scene_cell)(c).and_then(|sc| (libs.leakage)(sc));
    let mut gain = 0.0f32;
    if let (Some(al), Some(l), Some(nl)) = (leak(&anchor.cell), leak(&inst.cell), leak(cell)) {
        if al > 0.0 {
            gain += anchor.leakage * (l - nl) / al;
        }
    }
    let anchor_energy = energy(inst, &anchor.cell, libs);
    if anchor_energy > 0.0 {
        let current = energy(inst, &inst.cell, libs);
        let new = energy(inst, cell, libs);
        if current.is_finite() && new.is_finite() {
            gain += anchor.internal * (current - new) / anchor_energy;
        }
    }
    if let (Some(cur), Some(new)) = ((libs.scene_cell)(&inst.cell), (libs.scene_cell)(cell)) {
        for pin in inst.pins.iter().filter(|p| !p.output) {
            if cur.port(&pin.port).is_some() && new.port(&pin.port).is_some() {
                let dc = crate::delay_estimator::port_capacitance(cur, &pin.port) - crate::delay_estimator::port_capacitance(new, &pin.port);
                gain += 0.5f32 * inst.voltage * inst.voltage * pin.density * dc;
            }
        }
    }
    if gain.is_finite() {
        gain
    } else {
        0.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn find(p: &str) -> Vec<String> {
        let all = ["INV_L", "INV_R", "INV_SL", "NAND_SL"];
        // `*` as the only wildcard, enough here
        let ok = |c: &str| match p.split_once('*') {
            Some((a, b)) => c.starts_with(a) && c.ends_with(b) && c.len() >= a.len() + b.len(),
            None => c == p,
        };
        all.iter().filter(|c| ok(c)).map(|c| c.to_string()).collect()
    }

    /// Upstream rule (`rsz::parse_vt_budget`): an odd or empty list is RSZ-3271; the percent is
    /// checked before the cells; a pattern matching nothing warns STA-0122 and a pair matching
    /// nothing at all is RSZ-3272; each pair is one budget over all its matches.
    #[test]
    fn vt_budget_pairs_are_parsed_with_the_references_diagnostics() {
        assert_eq!(parse_vt_budget("*_SL", &find).unwrap_err().0, "RSZ-3271");
        assert_eq!(parse_vt_budget("", &find).unwrap_err().0, "RSZ-3271");
        let e = parse_vt_budget("{NO_SUCH_CELL} 10", &find).unwrap_err();
        assert_eq!(e, ("RSZ-3272", vec!["[WARNING STA-0122] cell 'NO_SUCH_CELL' not found.".to_string(), "[ERROR RSZ-3272] -vt_budget NO_SUCH_CELL matches no library cell.".to_string()]));
        assert_eq!(parse_vt_budget("NO_SUCH 101", &find).unwrap_err().0, "STA-0576");
        let (b, w) = parse_vt_budget("{*_SL NOPE} 3 INV_L 2.5", &find).unwrap();
        assert_eq!(w, ["[WARNING STA-0122] cell 'NOPE' not found."]);
        assert_eq!(b, [VtBudget { cells: vec!["INV_SL".into(), "NAND_SL".into()], max_percent: 3.0 }, VtBudget { cells: vec!["INV_L".into()], max_percent: 2.5 }]);
    }

    fn inst(cell: &str, movable: bool, higher: &[&str]) -> InstVt {
        InstVt { cell: cell.into(), logic: true, movable, higher: higher.iter().map(|s| s.to_string()).collect() }
    }

    /// Upstream rule (`VtBudgetCounts::count/limit/admits`): the limit is the floor of the share
    /// of the logic cells; an instance that cannot leave a group raises its limit; a swap into a
    /// group at its limit is refused; while lowering, only a swap out of a group over its limit.
    #[test]
    fn vt_budget_counts_limit_lock_and_admit() {
        let b = [VtBudget { cells: vec!["INV_SL".into()], max_percent: 25.0 }];
        let mut insts: Vec<InstVt> = (0..6).map(|_| inst("INV_R", true, &["INV_L"])).collect();
        insts.push(inst("INV_SL", true, &["INV_R", "INV_L"]));
        insts.push(inst("INV_SL", false, &["INV_R"]));
        insts.push(InstVt { logic: false, ..inst("INV_SL", true, &[]) });
        let mut c = VtBudgetCounts::new(&b, false);
        c.count(&insts);
        assert_eq!((c.total(), c.group_count(0), c.locked(0), c.limit(0)), (8, 2, 1, 2));
        assert!(c.met());
        assert!(!c.admits("INV_R", "INV_SL"));
        assert!(c.admits("INV_SL", "INV_R"));
        let mut tight = VtBudgetCounts::new(&[VtBudget { cells: vec!["INV_SL".into()], max_percent: 10.0 }], true);
        tight.count(&insts);
        // limit 0, one locked: effective 1, count 2 → excess 1
        assert_eq!(tight.excess(), 1);
        assert!(tight.admits("INV_SL", "INV_R"));
        assert!(!tight.admits("INV_R", "INV_L"));
        tight.move_cell("INV_SL", "INV_R");
        assert!(tight.met());
        assert_eq!(report_vt_budgets(&tight, true), ["[WARNING RSZ-3269] VT budget 1 not met: 1 of 8 logic cells (12.50%), limit 10%."]);
        assert_eq!(report_vt_budgets(&c, false), ["[INFO RSZ-3265] VT budget 1: 2 of 8 logic cells (25.00%), limit 25%."]);
        // A movable instance whose every higher VT is in the group cannot leave it either.
        let both = [VtBudget { cells: vec!["INV_SL".into(), "INV_L".into()], max_percent: 0.0 }];
        let mut c = VtBudgetCounts::new(&both, false);
        c.count(&[inst("INV_SL", true, &["INV_L"]), inst("INV_SL", true, &["INV_R", "INV_L"])]);
        assert_eq!((c.group_count(0), c.locked(0), c.limit(0)), (2, 1, 0));
        assert_eq!(report_vt_budgets(&c, false)[1], "[WARNING RSZ-3268] VT budget 1: 1 of its cells cannot change VT, more than its limit of 0.");
    }

    fn two_vts() -> vyges_sta::liberty::Library {
        let cell = |name: &str, leak: &str, cap: &str, rise: &str, fall: &str| {
            format!(
                r#"cell ({name}) {{ cell_leakage_power : {leak} ; pin (A) {{ direction : input ; capacitance : {cap} ; }}
                pin (Y) {{ direction : output ; function : "!A" ;
                  timing () {{ related_pin : "A" ; timing_sense : negative_unate ;
                    cell_rise (t) {{ values ("1, 1", "1, 1") ; }} rise_transition (t) {{ values ("1, 1", "1, 1") ; }}
                    cell_fall (t) {{ values ("1, 1", "1, 1") ; }} fall_transition (t) {{ values ("1, 1", "1, 1") ; }} }}
                  internal_power () {{ related_pin : "A" ; rise_power (p) {{ values ({rise}) ; }} fall_power (p) {{ values ({fall}) ; }} }} }} }}"#
            )
        };
        let text = format!(
            r#"library (t) {{ time_unit : "1ns" ; capacitive_load_unit (1, ff) ; leakage_power_unit : "1nW" ; nom_voltage : 1 ;
              lu_table_template (t) {{ variable_1 : input_net_transition ; variable_2 : total_output_net_capacitance ; index_1 ("0, 10") ; index_2 ("0, 10") ; }}
              power_lut_template (p) {{ variable_1 : input_transition_time ; variable_2 : total_output_net_capacitance ; index_1 ("0, 10") ; index_2 ("0, 10") ; }}
              {} {} }}"#,
            cell("INV_R", "4", "2", r#""1, 1", "3, 3""#, r#""5, 5", "5, 5""#),
            cell("INV_H", "1", "1", r#""0.5, 0.5", "1.5, 1.5""#, r#""2, 2", "2, 2""#)
        );
        vyges_sta::liberty::Library::read(&vyges_sta::liberty_parse::parse(&text).unwrap()).unwrap()
    }

    fn prepared(anchor_leakage: f32, anchor_internal: f32) -> InstInput {
        InstInput {
            anchor: Anchor { cell: "INV_R".into(), leakage: anchor_leakage, internal: anchor_internal },
            cell: "INV_R".into(),
            voltage: 1.0,
            pins: vec![
                PinInput { port: "A".into(), output: false, density: 4.0, slews: [0.0, 10e-9], load_cap: 0.0 },
                PinInput { port: "Y".into(), output: true, density: 2.0, slews: [0.0; 2], load_cap: 0.0 },
            ],
        }
    }

    /// Upstream rule (`PowerModel::energy`): an output's group reads the related input's slew on
    /// the edge that triggers it (negative unate: the opposite one), averages rise and fall, and
    /// weighs by the output's density; an input without groups adds nothing.
    #[test]
    fn energy_reads_the_triggering_edge_of_a_negative_unate_arc() {
        let lib = two_vts();
        let find = |c: &str| lib.cells.get(c);
        let libs = PowerLibs { scene_cell: &find, leakage: &crate::sizing::cell_leakage };
        let scale = vyges_sta::power::internal_energy(lib.cells["INV_R"].internal_powers[0].models[1].as_ref(), 0.0, 0.0) / 5.0;
        let inst = prepared(0.0, 0.0);
        // rise reads the fall slew (10 ns): 3; fall reads the rise slew: 5; (3 + 5) / 2 x 2 /s
        assert!((energy(&inst, "INV_R", &libs) / scale - 8.0).abs() < 1e-4, "{}", energy(&inst, "INV_R", &libs) / scale);
        assert!((energy(&inst, "INV_H", &libs) / scale - 3.5).abs() < 1e-4);
    }

    /// Upstream rule (`PowerModel::gain`): the anchor's leakage scales by the cell leakage
    /// change, its internal power by the table energy change, and each input adds the fanin
    /// net's switching power for its capacitance change.
    #[test]
    fn gain_scales_the_anchor_power_and_adds_the_fanin_switching() {
        let lib = two_vts();
        let find = |c: &str| lib.cells.get(c);
        let libs = PowerLibs { scene_cell: &find, leakage: &crate::sizing::cell_leakage };
        // leakage 10 x (4 - 1) / 4 = 7.5; internal 8 x (8 - 3.5) / 8 = 4.5
        let g = gain(&prepared(10.0, 8.0), "INV_H", &libs);
        assert!((g - 12.0).abs() < 1e-4, "{g}");
        // 0.5 x 1 V^2 x 4 /s x (2 - 1) fF
        let g = gain(&prepared(0.0, 0.0), "INV_H", &libs);
        assert!((g / 2e-15 - 1.0).abs() < 1e-4, "{g}");
        assert_eq!(gain(&prepared(10.0, 8.0), "INV_R", &libs), 0.0);
    }

    /// Upstream rule (`higherVtCells`): the equivalents before the cell in the least-leakage-first
    /// order; none for a cell outside the list.
    #[test]
    fn higher_vt_cells_are_the_less_leaky_equivalents() {
        let eq: Vec<String> = ["X_R", "X_L", "X_SL"].iter().map(|s| s.to_string()).collect();
        assert_eq!(higher_vt_cells(&eq, "X_SL"), ["X_R", "X_L"]);
        assert!(higher_vt_cells(&eq, "X_R").is_empty());
        assert!(higher_vt_cells(&eq, "Y").is_empty());
    }
}
