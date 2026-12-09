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
    if words.is_empty() || words.len() % 2 != 0 {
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
