// SPDX-License-Identifier: Apache-2.0
//! The timer's levels handed in memory ([`run_levels`]) give the same session as the JSON
//! hand-off ([`run_owned`]): the same report, and the levels the report would carry.
//!
//! Reference rule (OpenROAD `Replace::doNesterovPlace` → `Resizer::findResizeSlacks`): global
//! placement's reweights run on ONE timer, its incremental levels kept from one call to the
//! next. Our placer carries them between resizer jobs; how they travel (JSON or a map) must not
//! change a byte of what either call reports.
#![cfg(feature = "cli")]

use std::path::Path;

use serde_json::{json, Value};
use vyges_opendb::Db;
use vyges_rsz::job::{run_levels, run_owned, Levels};

/// The reweight's job on the example: a timed path in1 -> drv -> 1.9 mm wire -> load -> out1,
/// rebuffered with the slacks taken on the timer it leaves (`-vyges_resize_slacks`).
fn job(dir: &Path) -> Value {
    let example = Path::new(env!("CARGO_MANIFEST_DIR")).join("examples/long_wire");
    let p = |f: &str| example.join(f).to_string_lossy().into_owned();
    let sdc = dir.join("c.sdc");
    std::fs::write(&sdc, "create_clock -name clk -period 1\nset_input_delay 0 -clock clk [get_ports in1]\nset_output_delay 0 -clock clk [get_ports out1]\n").unwrap();
    json!({ "steps": [
        { "cmd": "read_lef", "args": [p("cells.lef")] },
        { "cmd": "read_def", "args": [p("long_wire.def")] },
        { "cmd": "read_liberty", "args": [p("cells.lib")] },
        { "cmd": "read_sdc", "args": [sdc.to_string_lossy()] },
        { "cmd": "set_wire_rc", "args": ["-resistance", "0.0008", "-capacitance", "0.0002"] },
        { "cmd": "estimate_parasitics", "args": ["-placement"] },
        { "cmd": "fully_rebuffer", "args": ["NULL", "-vyges_resize_slacks"] }
    ] })
}

fn dir(name: &str) -> std::path::PathBuf {
    let d = Path::new(env!("CARGO_TARGET_TMPDIR")).join(name);
    let _ = std::fs::remove_dir_all(&d);
    std::fs::create_dir_all(&d).unwrap();
    d
}

#[test]
fn levels_in_memory_answer_as_the_json_hand_off() {
    let d = dir("levels_in_memory");
    let j = job(&d);

    // first call: no levels carried in
    let (by_json, _) = run_owned(&j, Db::new()).expect("the JSON hand-off runs");
    let (in_memory, _, levels) = run_levels(&j, Db::new(), None).expect("the in-memory hand-off runs");
    let levels: Levels = levels.expect("the rebuffering leaves the timer's levels");
    assert!(!levels.is_empty(), "the example's pins are levelized");
    let mut without = by_json.clone();
    let carried = without.as_object_mut().unwrap().remove("sta_levels").expect("the JSON report carries the levels");
    assert_eq!(in_memory, without, "the same report, less the levels");
    assert_eq!(json!(levels), carried, "the same levels as the JSON report's");

    // second call: the levels of the first carried in, each way
    let mut j2 = j.clone();
    j2["sta_levels"] = carried;
    let (by_json2, _) = run_owned(&j2, Db::new()).expect("the JSON hand-off runs again");
    let (in_memory2, _, levels2) = run_levels(&j, Db::new(), Some(levels)).expect("the in-memory hand-off runs again");
    let mut without2 = by_json2.clone();
    let carried2 = without2.as_object_mut().unwrap().remove("sta_levels").expect("levels again");
    assert_eq!(in_memory2, without2, "carried levels: the same report");
    assert_eq!(json!(levels2.expect("levels again")), carried2, "carried levels: the same levels");
}

/// `run_levels` does not read the job's `sta_levels`: the map handed in stands for them.
#[test]
fn run_levels_ignores_the_jobs_own_levels() {
    let d = dir("levels_ignored");
    let mut j = job(&d);
    let (base, _, levels) = run_levels(&j, Db::new(), None).unwrap();
    j["sta_levels"] = json!({ "no/such_pin": 99 });
    let (again, _, levels2) = run_levels(&j, Db::new(), None).unwrap();
    assert_eq!(base, again, "the job's sta_levels field changes nothing");
    assert_eq!(levels, levels2);
}
