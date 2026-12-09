//! `repair_power` (OpenROAD #12180): batched VT swaps that spend positive setup slack for less
//! power, and the VT budgets (`-vt_budget {lib_cells percent ...}`) that cap the share of logic
//! cells in a group of library cells.
//!
//! The pieces here follow the reference's names: `rsz::parse_vt_budget` (Resizer.tcl),
//! `VtBudgetCounts` and `reportVtBudgets` (VtBudget.cc), `higherVtCells`
//! (PowerVtSwapGenerator.cc).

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
}
