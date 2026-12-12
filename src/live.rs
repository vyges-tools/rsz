// SPDX-License-Identifier: Apache-2.0
//! The run's message lines, on the terminal as they are made.
//!
//! A repair on a large design runs for minutes to hours, and its progress table is how anyone sees
//! that it moves. The lines are also kept for the report, where the command's run is recorded once
//! it ends; [`take`] says which of them have been printed, so none is printed twice.
//!
//! Off until [`start`]: a repair called as a library prints nothing.

use std::cell::RefCell;
use std::collections::VecDeque;

use serde_json::{json, Value};

thread_local! {
    static PRINTED: RefCell<Option<VecDeque<String>>> = const { RefCell::new(None) };
}

/// A command's repair begins: print what it said before it, then each [`line`] as it is made.
pub fn start(head: impl IntoIterator<Item = String>) {
    PRINTED.set(Some(VecDeque::new()));
    for l in head {
        line(&l);
    }
}

/// One line of the repair under way.
pub fn line(text: &str) {
    PRINTED.with_borrow_mut(|p| {
        if let Some(p) = p {
            say(&json!(text));
            p.push_back(text.to_string());
        }
    });
}

/// The command's run is recorded: the lines already printed. Printing is off again.
pub fn take() -> Printed {
    Printed(PRINTED.take().unwrap_or_default())
}

pub struct Printed(VecDeque<String>);

impl Printed {
    /// Print `line` unless it was; a line made twice is printed twice.
    pub fn rest(&mut self, line: &Value) {
        if !self.had(line) {
            say(line);
        }
    }

    fn had(&mut self, line: &Value) -> bool {
        let at = line.as_str().and_then(|l| self.0.iter().position(|p| p == l));
        at.and_then(|k| self.0.remove(k)).is_some()
    }
}

/// One line on the terminal: a coded one — `"[INFO RSZ-0100] …"` or `{code, severity, message}` —
/// as its event (text mode prints the reference form once); any other as itself.
pub fn say(line: &Value) {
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_line_is_printed_as_it_is_made_and_not_again_with_the_run() {
        line("nobody is listening");
        start(["head".to_string()]);
        line("row");
        line("---");
        line("---");
        let mut p = take();
        // the run adds a line of its own between them, and one more rule than was printed
        let had: Vec<bool> = ["head", "late", "row", "---", "---", "---"].iter().map(|l| p.had(&json!(l))).collect();
        assert_eq!(had, [true, false, true, true, true, false]);
        line("after the run");
        assert!(!take().had(&json!("after the run")));
    }
}
