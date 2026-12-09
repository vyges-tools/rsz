// SPDX-License-Identifier: Apache-2.0
//! A clock-timed design for unit tests: a timing graph with its delays found and a search with
//! its arrivals and requireds, under an ideal clock, so a rule that reads a pin's clocks, its
//! paths or its slacks can be stated on a design small enough to reason about by hand.
//!
//! `clk -> b1 -> {f1, f2}/CLK` (clock `c`, 1 ns, ideal); `in -> f1/D` with an input delay on
//! `c` and one on the second clock `c2` (on the otherwise unused port `clk2`), so `in` and
//! `f1/D` are in two clock domains; `f1/Q -> q1 -> f2/D`; `f2/Q -> out` with an output delay.
//! `dff` and `dff_slow` differ only in their output transition (0.1 ns and 0.2 ns).

use std::collections::HashMap;

use vyges_sta::graph::Graph;
use vyges_sta::liberty::Library;
use vyges_sta::netlist::{inst, Conn, Net, Netlist, PortDir};
use vyges_sta::sdc::{Clock, PortDelay, Sdc};
use vyges_sta::search::Search;

pub const LIB: &str = r#"library (t) {
  time_unit : "1ns"; capacitive_load_unit (1, pf);
  cell (buf) {
    pin (A) { direction : input; capacitance : 0.001; }
    pin (X) { direction : output; function : "A";
      timing () { related_pin : "A"; timing_sense : positive_unate;
        cell_rise (scalar) { values ("0.1"); } rise_transition (scalar) { values ("0.05"); }
        cell_fall (scalar) { values ("0.1"); } fall_transition (scalar) { values ("0.05"); } } }
  }
  cell (dff) {
    ff (IQ, IQN) { clocked_on : "CLK"; next_state : "D"; }
    pin (CLK) { direction : input; capacitance : 0.001; clock : true; }
    pin (D) { direction : input; capacitance : 0.001;
      timing () { related_pin : "CLK"; timing_type : setup_rising;
        rise_constraint (scalar) { values ("0.05"); } fall_constraint (scalar) { values ("0.06"); } }
      timing () { related_pin : "CLK"; timing_type : hold_rising;
        rise_constraint (scalar) { values ("0.02"); } fall_constraint (scalar) { values ("0.03"); } } }
    pin (Q) { direction : output; function : "IQ";
      timing () { related_pin : "CLK"; timing_type : rising_edge;
        cell_rise (scalar) { values ("0.3"); } rise_transition (scalar) { values ("0.1"); }
        cell_fall (scalar) { values ("0.35"); } fall_transition (scalar) { values ("0.1"); } } }
  }
  cell (dff_slow) {
    ff (IQ, IQN) { clocked_on : "CLK"; next_state : "D"; }
    pin (CLK) { direction : input; capacitance : 0.001; clock : true; }
    pin (D) { direction : input; capacitance : 0.001;
      timing () { related_pin : "CLK"; timing_type : setup_rising;
        rise_constraint (scalar) { values ("0.05"); } fall_constraint (scalar) { values ("0.06"); } }
      timing () { related_pin : "CLK"; timing_type : hold_rising;
        rise_constraint (scalar) { values ("0.02"); } fall_constraint (scalar) { values ("0.03"); } } }
    pin (Q) { direction : output; function : "IQ";
      timing () { related_pin : "CLK"; timing_type : rising_edge;
        cell_rise (scalar) { values ("0.3"); } rise_transition (scalar) { values ("0.2"); }
        cell_fall (scalar) { values ("0.35"); } fall_transition (scalar) { values ("0.2"); } } }
  }
}"#;

pub fn library() -> Library {
    Library::read(&vyges_sta::liberty_parse::parse(LIB).unwrap()).unwrap()
}

pub fn netlist() -> Netlist {
    let i = |k: usize, p: &str| Conn::Inst(k, p.into());
    let net = |n: &str, pins: Vec<Conn>| Net { name: n.into(), pins }.into();
    Netlist {
        insts: vec![inst("b1", "buf"), inst("f1", "dff"), inst("f2", "dff")],
        ports: vec![("clk".into(), PortDir::Input), ("in".into(), PortDir::Input), ("out".into(), PortDir::Output), ("clk2".into(), PortDir::Input)],
        nets: vec![
            net("clk", vec![i(0, "A"), Conn::Port(0)]),
            net("cb", vec![i(0, "X"), i(1, "CLK"), i(2, "CLK")]),
            net("in", vec![i(1, "D"), Conn::Port(1)]),
            net("q1", vec![i(1, "Q"), i(2, "D")]),
            net("out", vec![i(2, "Q"), Conn::Port(2)]),
            net("clk2", vec![Conn::Port(3)]),
        ],
    }
}

pub fn sdc() -> Sdc {
    let mut in_c2 = PortDelay::uniform("in", 0.2e-9);
    in_c2.clock = 1;
    Sdc {
        clocks: vec![Clock::new("c", 1e-9, "clk", false), Clock::new("c2", 2e-9, "clk2", false)],
        input_delays: vec![PortDelay::uniform("in", 0.2e-9), in_c2],
        output_delays: vec![PortDelay::uniform("out", 0.2e-9)],
        path_delays: Vec::new(),
    }
}

/// The graph of `netlist` over `libs` with its ideal clock pins marked and its delays found
/// (ideal wires).
pub fn graph<'a>(libs: &'a [Library], netlist: &'a Netlist, sdc: &Sdc) -> Graph<'a> {
    let mut g = Graph::build(libs, netlist).unwrap();
    g.ideal_clock = vyges_sta::search::ideal_clock_pins(&g, sdc);
    g.find_delays(&HashMap::new(), None).unwrap();
    g
}

/// The search of `g`: arrivals and requireds found.
pub fn search<'g, 'a>(g: &'g Graph<'a>, sdc: &'g Sdc) -> Search<'g, 'a> {
    let mut s = Search::in_graph_order(g, sdc);
    s.find_arrivals().unwrap();
    s.find_requireds().unwrap();
    s
}

/// The vertex of pin `name`, its driver vertex when `driver`.
pub fn vertex(g: &Graph<'_>, name: &str, driver: bool) -> usize {
    (0..g.vertices.len()).find(|&v| g.vertices[v].is_driver == driver && g.vname_is(v, name)).unwrap_or_else(|| panic!("{name} (driver {driver}) not in the graph"))
}
