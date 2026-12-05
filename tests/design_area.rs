// SPDX-License-Identifier: Apache-2.0
//! `design_area` looks each master up once and still sums instance by instance, in the block's
//! order: the same value as the per-instance lookups it replaced.
//!
//! Reference rule (OpenROAD `Resizer::computeDesignArea`): over the block's instances in order,
//! each master's area (`Resizer::area(dbMaster)`, 0 when not core autoplaceable), fillers
//! (`CORE SPACER`) left out.
#![cfg(feature = "cli")]

use std::path::Path;

use vyges_opendb::Db;
use vyges_rsz::odb_design::{design_area, master_area};

/// The sum as it was: every instance's master looked up again.
fn per_instance(db: &Db) -> f64 {
    let mut area = 0.0f64;
    for inst in db.inst_names() {
        let master = db.inst_master(&inst);
        if db.master_get_type(&master).unwrap_or_default().replace(' ', "_") == "CORE_SPACER" {
            continue;
        }
        area += master_area(db, &master);
    }
    area
}

#[test]
fn design_area_by_master_is_the_per_instance_sum() {
    let example = Path::new(env!("CARGO_MANIFEST_DIR")).join("examples/long_wire");
    let mut db = Db::new();
    db.read_lef(example.join("cells.lef").to_str().unwrap()).expect("lef");
    db.read_def(example.join("long_wire.def").to_str().unwrap(), "default").expect("def");
    // more instances of the masters already used, and of one not used yet
    for (m, n) in [("BUF_X1", "a1"), ("BUF_X4", "a2"), ("BUF_X1", "a3"), ("BUF_X2", "a4")] {
        db.create_inst(m, n).unwrap();
    }
    let want = per_instance(&db);
    assert!(want > 0.0, "the instances have area");
    assert_eq!(design_area(&db).to_bits(), want.to_bits(), "bit for bit: {} vs {want}", design_area(&db));
}
