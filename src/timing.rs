// SPDX-License-Identifier: Apache-2.0
//! What `RepairDesign::repairDesign` asks the timer before it repairs anything: the slew limits,
//! the forward pass that holds over-limit load slews at their limit, and the driver order.
//!
//! One corner (the reference's scene is named `default`), max slews only, a flat netlist.

use std::cmp::Ordering;

use vyges_sta::graph::Graph;
use vyges_sta::liberty::{Direction, Library, FALL, MAX, RISE};
use vyges_sta::netlist::Conn;

/// `sta::INF`.
pub const INF: f32 = 1e30;

/// The constraints the limits read.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Limits {
    /// `set_max_transition V [current_design]`, seconds.
    pub design_max_transition: Option<f32>,
    /// `set_max_fanout V [current_design]` (`Sdc::fanoutLimit(top cell)`), unitless.
    pub design_max_fanout: Option<f32>,
    /// `set_max_capacitance V [current_design]` (`Sdc::capacitanceLimit(top cell)`), farads.
    pub design_max_capacitance: Option<f32>,
    /// `set_max_capacitance V [get_ports …]` (`Sdc::capacitanceLimit(port)`), farads, per top-level
    /// port; a later command on the same port replaces the value.
    pub port_max_capacitance: std::collections::BTreeMap<String, f32>,
    /// `set_max_transition [-clock_path] [-data_path] [-rise] [-fall] V [get_clocks …]`
    /// (`Clock::slewLimit(rf, clk_data, max)`), seconds, per clock name: `[CLK_PATH, DATA_PATH]`
    /// by `[rise, fall]`; a later command on the same clock, path kind and edge replaces the value.
    /// Empty: `Sdc::haveClkSlewLimits` is false and no check looks for a pin's clocks.
    pub clock_slew_limits: ClockSlewLimits,
}

/// One clock's slew limits: `[CLK_PATH, DATA_PATH]` by `[rise, fall]`, each set or not.
pub type EdgeKindLimits = [[Option<f32>; 2]; 2];

/// [`Limits::clock_slew_limits`]: per clock name.
pub type ClockSlewLimits = std::collections::BTreeMap<String, EdgeKindLimits>;

/// `PathClkOrData::clk`: the limit of a pin on an ideal clock network.
pub const CLK_PATH: usize = 0;
/// `PathClkOrData::data`: the limit of any other pin of the clock's domain.
pub const DATA_PATH: usize = 1;

/// `Search::clockDomains(pin, mode)`: the clocks of the paths at the vertex — every path, clock
/// and data, either edge and either analysis — as indices into the search's clocks, each once.
pub fn clock_domains(s: &vyges_sta::search::Search<'_, '_>, v: usize) -> Vec<usize> {
    let mut clks: Vec<usize> = s.paths.get(v).into_iter().flatten().filter_map(|p| p.tag.clk_edge).map(|e| e / 2).collect();
    clks.sort_unstable();
    clks.dedup();
    clks
}

/// `Resizer::clockSlewLimit(pin, scene, rf)`: INF unless the constraints set a clock-scoped slew
/// limit; else the smallest limit of edge `rf` over the pin's clock domains, the clock-path limit
/// on an ideal clock pin (`ClkNetwork::isIdealClock`) and the data-path limit elsewhere. A domain
/// without a limit of that kind and edge adds none.
pub fn clock_slew_limit(limits: &Limits, s: &vyges_sta::search::Search<'_, '_>, v: usize, ideal_clock: bool, rf: usize) -> f32 {
    if limits.clock_slew_limits.is_empty() {
        return INF;
    }
    clock_slew_limit_over(limits, clock_domains(s, v).into_iter().filter_map(|c| s.sdc.clocks.get(c).map(|clk| clk.name.as_str())), ideal_clock, rf)
}

/// [`clock_slew_limit`] over the named clock domains.
fn clock_slew_limit_over<'c>(limits: &Limits, clocks: impl Iterator<Item = &'c str>, ideal_clock: bool, rf: usize) -> f32 {
    let clk_data = if ideal_clock { CLK_PATH } else { DATA_PATH };
    let mut limit = INF;
    for name in clocks {
        if let Some(l) = limits.clock_slew_limits.get(name).and_then(|l| l[clk_data][rf]) {
            limit = limit.min(l);
        }
    }
    limit
}

/// `Search::clockDomains` of every pin, by name, as ONE search found them. `repairDesign` finds
/// all arrivals once at its start (`checkSlewsPreamble`, `findAllArrivals`) and only finds delays
/// after: a pin keeps the domains it had then, and a pin made since (a repeater's) has none —
/// which is why the reference takes a repeater's limit from its net's driver (`net_clk_slew_limit_`).
#[derive(Debug, Default, Clone)]
pub struct PinClockDomains {
    by_pin: std::collections::HashMap<String, Vec<String>>,
}

impl PinClockDomains {
    /// Every vertex of `g` with a domain in `s` (a search of `g`).
    pub fn from_search(g: &Graph<'_>, s: &vyges_sta::search::Search<'_, '_>) -> PinClockDomains {
        let mut by_pin = std::collections::HashMap::new();
        for v in 0..g.vertices.len() {
            let names: Vec<String> = clock_domains(s, v).into_iter().filter_map(|c| s.sdc.clocks.get(c).map(|clk| clk.name.clone())).collect();
            if !names.is_empty() {
                by_pin.entry(g.vname(v)).or_insert_with(Vec::new).extend(names);
            }
        }
        for names in by_pin.values_mut() {
            names.sort();
            names.dedup();
        }
        PinClockDomains { by_pin }
    }

    /// `Resizer::clockSlewLimit(pin, scene, rf)` of `pin` from the snapshot.
    pub fn clock_slew_limit(&self, limits: &Limits, pin: &str, ideal_clock: bool, rf: usize) -> f32 {
        if limits.clock_slew_limits.is_empty() {
            return INF;
        }
        clock_slew_limit_over(limits, self.by_pin.get(pin).into_iter().flatten().map(String::as_str), ideal_clock, rf)
    }

    /// `Resizer::clockSlewLimit(pin, scene)`: the smaller over both edges.
    pub fn clock_slew_limit_both(&self, limits: &Limits, pin: &str, ideal_clock: bool) -> f32 {
        self.clock_slew_limit(limits, pin, ideal_clock, RISE).min(self.clock_slew_limit(limits, pin, ideal_clock, FALL))
    }

    /// The data-path limit of scene `k`'s vertex `vk` (`Sta::checkSlew` with clocks: an ideal clock
    /// pin is not checked) as a [`check_slew_with`] callback.
    pub fn check_clks<'s>(&'s self, limits: &'s Limits, sc: &'s Scenes<'_, '_>) -> Box<dyn Fn(usize, usize, usize) -> f32 + 's> {
        Box::new(move |k, vk, rf| self.clock_slew_limit(limits, &sc.graphs[k].vname(vk), false, rf))
    }
}

/// `Resizer::clockSlewLimit(pin, scene)`: [`clock_slew_limit`], the smaller over both edges.
pub fn clock_slew_limit_both(limits: &Limits, s: &vyges_sta::search::Search<'_, '_>, v: usize, ideal_clock: bool) -> f32 {
    clock_slew_limit(limits, s, v, ideal_clock, RISE).min(clock_slew_limit(limits, s, v, ideal_clock, FALL))
}

/// `set_max_transition V` in the reference: Tcl `time_ui_sta` is `Unit::userToSta(double)` —
/// the value times the time unit's FLOAT scale, in double — and the limit setter takes a float,
/// so it is narrowed once, at the end.
pub fn user_time_to_sta(value: f64, time_scale: f32) -> f32 {
    (value * f64::from(time_scale)) as f32
}

/// `set_max_capacitance V`: Tcl `capacitance_ui_sta` is the capacitance unit's `userToSta`, in
/// double, and the limit setter takes a float — the same rounding as [`user_time_to_sta`].
pub fn user_cap_to_sta(value: f64, cap_scale: f32) -> f32 {
    (value * f64::from(cap_scale)) as f32
}

/// Two max limits, the tighter kept: `if (exists1 && (!exists || min_max->compare(limit,
/// limit1)))` takes `limit1` — for max, when `limit > limit1`.
pub(crate) fn tighter_max(limit: Option<f32>, limit1: Option<f32>) -> Option<f32> {
    match (limit, limit1) {
        (Some(l), Some(l1)) if l > l1 => Some(l1),
        (Some(l), _) => Some(l),
        (None, l1) => l1,
    }
}

/// `CheckCapacitances::findLimit(pin, scene, max)`: "default to top (design) limit", then the
/// tighter of that and — on a top-level port — the port's own SDC limit, then its driving cell's
/// `-pin` port's; or — on an instance pin — its scene port's `max_capacitance`. An SDC limit on a
/// pin is not read here (only `Sdc::isConstrained` sees it); one on a cell is refused at read; the
/// library default is never set in the reference.
fn find_cap_limit(g: &Graph<'_>, v: usize, limits: &Limits) -> Option<f32> {
    let mut limit = limits.design_max_capacitance;
    if matches!(g.vertices[v].conn, Conn::Port(_)) {
        limit = tighter_max(limit, limits.port_max_capacitance.get(&g.vname(v)).copied());
    }
    tighter_max(limit, limit_port_of(g, v).and_then(|(_, p)| p.max_capacitance))
}

/// `Resizer::outputMaxCap(cell)` (`maxLoad` before OpenROAD #12001): over the output ports in
/// order, the tighter of the design limit and the port's own (`outputMaxCap(port)`, 0 without
/// either); the first POSITIVE one returns it, else 0 — a zero limit passes to the next output.
pub fn max_load(cell: &vyges_sta::liberty::Cell, limits: &Limits) -> f32 {
    cell.ports
        .iter()
        .filter(|p| p.direction == vyges_sta::liberty::Direction::Output)
        .map(|p| tighter_max(limits.design_max_capacitance, p.max_capacitance).unwrap_or(0.0))
        .find(|&l| l > 0.0)
        .unwrap_or(0.0)
}

/// A netlist the timer here cannot level the way the reference does, named — or `None`.
///
/// - an instance on a net whose master has no liberty cell: the reference's graph still has
///   its pins (a driver among them is in the driver order); ours has none;
/// - a cell with an arc set the timer here does not build an edge for (`Other`), which the
///   reference's levelization searches through;
/// - a tristate driver ON A NET: its enable/disable arcs carry no delays here, and its slew is read
///   (one with no net — an unconnected pad pin — is levelled through and never timed).
pub fn unlevelable(libs: &[Library], netlist: &vyges_sta::netlist::Netlist) -> Option<String> {
    let cell_of = |name: &str| libs.iter().find_map(|l| l.cells.get(name));
    for net in &netlist.nets {
        for c in &net.pins {
            if let Conn::Inst(i, pin) = c {
                let (inst, master) = &*netlist.insts[*i];
                match cell_of(master) {
                    None => return Some(format!("{inst}/{pin} on net {}: master {master} has no liberty cell", net.name)),
                    Some(cell) => {
                        if let Some(set) = cell.arc_sets.iter().find(|s| s.role == vyges_sta::liberty::Role::Other && !is_check_timing_type(&s.timing_type)) {
                            return Some(format!("{inst} ({master}): a `{}` arc set is not timed here, and the reference levels through it", set.timing_type));
                        }
                        use vyges_sta::liberty::Role;
                        let on_net = |p: &str| netlist.nets.iter().any(|n| n.pins.iter().any(|c| matches!(c, Conn::Inst(j, q) if *j == *i && q == p)));
                        if let Some(set) = cell.arc_sets.iter().find(|s| matches!(s.role, Role::TristateEnable | Role::TristateDisable) && on_net(&s.to)) {
                            return Some(format!("{inst}/{} ({master}): a tristate driver on a net — its `{}` delays are not modelled", set.to, set.timing_type));
                        }
                    }
                }
            }
        }
    }
    None
}

/// Liberty `timing_type`s that are timing CHECKS (`TimingRole::isTimingCheck`) — no edge in the
/// reference's levelization either.
fn is_check_timing_type(t: &str) -> bool {
    t.starts_with("setup") || t.starts_with("hold") || t.starts_with("recovery") || t.starts_with("removal")
        || t.starts_with("skew") || t.starts_with("non_seq") || t.starts_with("nochange")
        || matches!(t, "min_pulse_width" | "minimum_period")
    // Not here: `min/max_clock_tree_path`. The reference lists them APART from isTimingCheck
    // (findTargetLoad excludes both), so they are not checks; a cell carrying one is refused.
}

/// `CheckSlews::findLimit(port, scene, max)`: the design's limit, then the port's own
/// `max_transition` — or, for an OUTPUT port without one, its library's `default_max_transition`
/// — when it is tighter. `(limit, exists)`.
pub fn find_slew_limit(lib: &Library, direction: Direction, port_max_transition: Option<f32>, limits: &Limits) -> (f32, bool) {
    let (mut limit, mut exists) = (INF, false);
    if let Some(l) = limits.design_max_transition {
        (limit, exists) = (l, true);
    }
    let port_limit = port_max_transition.or(if direction.drives() { lib.default_max_transition } else { None });
    if let Some(l1) = port_limit {
        if !exists || limit > l1 {
            (limit, exists) = (l1, true);
        }
    }
    (limit, exists)
}

/// `Resizer::maxInputSlew`: [`find_slew_limit`]; with none, or a limit of 0, the port's library
/// `default_max_transition` (applied to an input too); with none of that, [`INF`].
pub fn max_input_slew(lib: &Library, direction: Direction, port_max_transition: Option<f32>, limits: &Limits) -> f32 {
    max_input_slew_at(lib, lib, direction, port_max_transition, limits)
}

/// `Resizer::maxInputSlew(port, scene)`: the limit is the SCENE port's ([`find_slew_limit`] on
/// `scene_lib` and the scene port's direction and `max_transition`); the fallback default is the
/// LINK port's library's (`input->libertyLibrary()`), whatever the scene.
pub fn max_input_slew_at(link_lib: &Library, scene_lib: &Library, direction: Direction, port_max_transition: Option<f32>, limits: &Limits) -> f32 {
    let (limit, exists) = find_slew_limit(scene_lib, direction, port_max_transition, limits);
    if !exists || limit == 0.0 {
        return link_lib.default_max_transition.unwrap_or(INF);
    }
    limit
}

/// The timer over every scene: one graph per scene (its libraries' cells), over one netlist.
/// Vertices are named alike in every graph; [`Scenes::at`] maps scene 0's vertex to scene `k`'s
/// (port order may differ between a scene's libraries). Scene 0 is the LINK view.
pub struct Scenes<'s, 'a> {
    pub graphs: &'s [Graph<'a>],
    /// Per scene, its vertices by (name, is driver) — built only for a scene whose vertex order
    /// differs from scene 0's at a vertex asked for.
    index: Vec<std::cell::OnceCell<std::collections::HashMap<(&'s vyges_sta::netlist::Conn, bool), usize>>>,
}

impl<'s, 'a> Scenes<'s, 'a> {
    pub fn new(graphs: &'s [Graph<'a>]) -> Scenes<'s, 'a> {
        Scenes { graphs, index: graphs.iter().map(|_| std::cell::OnceCell::new()).collect() }
    }
    /// Scene `k`'s vertex for scene 0's `v`: the vertex of the same name and direction — the same
    /// index when the scene lists it there, as it does unless its libraries order ports otherwise.
    pub fn at(&self, k: usize, v: usize) -> usize {
        let (g0, g) = (&self.graphs[0], &self.graphs[k]);
        let want = &g0.vertices[v];
        if g.vertices.get(v).is_some_and(|x| x.is_driver == want.is_driver && x.conn == want.conn) {
            return v;
        }
        let index = self.index[k].get_or_init(|| g.vertices.iter().enumerate().map(|(i, x)| ((&x.conn, x.is_driver), i)).collect());
        index[&(&want.conn, want.is_driver)]
    }
    pub fn link(&self) -> &Graph<'a> {
        &self.graphs[0]
    }
}

/// A vertex's instance name, or `None` for a top-level port.
fn instance_of<'a>(g: &'a Graph<'_>, v: usize) -> Option<&'a str> {
    match &g.vertices[v].conn {
        Conn::Inst(i, _) => Some(g.netlist.insts[*i].0.as_str()),
        Conn::Port(_) => None,
    }
}

/// `Network::pathNameCmp(pin, pin)` on a flat netlist: the instances' paths first — the top
/// instance's (a port's) is empty and sorts first, leaf instances by name — then the port names.
fn path_name_cmp(g: &Graph<'_>, a: usize, b: usize) -> Ordering {
    let port = |v: usize| -> &str {
        match &g.vertices[v].conn {
            Conn::Inst(_, p) => p.as_str(),
            Conn::Port(i) => g.netlist.ports[*i].0.as_str(),
        }
    };
    let inst = match (instance_of(g, a), instance_of(g, b)) {
        (None, None) => Ordering::Equal,
        (None, Some(_)) => Ordering::Less,
        (Some(_), None) => Ordering::Greater,
        (Some(x), Some(y)) => x.as_bytes().cmp(y.as_bytes()),
    };
    inst.then_with(|| port(a).as_bytes().cmp(port(b).as_bytes()))
}

/// `Resizer::orderedLoadPinVertices`: every vertex of an instance INPUT pin (`isAnyInput`, not
/// a top-level port), by level, ties by the full path name as a string (`VertexLevelLess`).
pub fn ordered_load_pin_vertices(g: &Graph<'_>, level: &[i32]) -> Vec<usize> {
    let mut loads: Vec<usize> = (0..g.vertices.len()).filter(|&v| instance_of(g, v).is_some() && !g.vertices[v].is_driver).collect();
    loads.sort_by(|&a, &b| level[a].cmp(&level[b]).then_with(|| g.vname(a).as_bytes().cmp(g.vname(b).as_bytes())));
    loads
}

/// `dbSta::levelizedDrvrVertices`: every driver vertex (instance outputs and top-level inputs),
/// by level, ties by [`path_name_cmp`].
pub fn levelized_drvr_vertices(g: &Graph<'_>, level: &[i32]) -> Vec<usize> {
    let mut drvrs: Vec<usize> = (0..g.vertices.len()).filter(|&v| g.vertices[v].is_driver).collect();
    drvrs.sort_by(|&a, &b| level[a].cmp(&level[b]).then_with(|| path_name_cmp(g, a, b)));
    drvrs
}

/// One forward-pass annotation in one scene: the load, the limit its slew is held at, and whether
/// the load's slew broke THIS scene's own limit (its drivers remember the scene).
#[derive(Debug, Clone, PartialEq)]
pub struct Annotation {
    pub load: usize,
    pub limit: f32,
    pub violated: bool,
}

/// The forward pass's limit for scene 0's load `v` in scene `k`, as `Resizer::maxInputSlew(port,
/// corner)` gives it: the LINK port must exist; the limit is the scene port's, the fallback default
/// the link library's ([`max_input_slew_at`]). `(scene k's vertex, limit)`.
///
/// `Resizer::maxInputSlew(pin, scene)` also takes the pin's clock-scoped limit when tighter
/// (`clockSlewLimit`, from `pin_clocks`; the clock-path limit on an ideal clock pin).
pub fn load_limit(sc: &Scenes<'_, '_>, k: usize, v: usize, limits: &Limits, pin_clocks: Option<&PinClockDomains>) -> Option<(usize, f32)> {
    let (link_lib, _) = port_of(sc.link(), v)?;
    let vk = sc.at(k, v);
    let g = &sc.graphs[k];
    let (scene_lib, p) = port_of(g, vk)?;
    let limit = max_input_slew_at(link_lib, scene_lib, p.direction, p.max_transition, limits);
    let clk = pin_clocks.map_or(INF, |pc| pc.clock_slew_limit_both(limits, &g.vname(vk), g.ideal_clock.contains(&vk)));
    Some((vk, limit.min(clk)))
}

/// `RepairDesign::repairDesign`'s forward pass for one load at the b6cfa691 pin (OpenROAD #12535,
/// #12543): the annotation is the MODE's, so one value holds the pin in every scene of the mode,
/// violating or not. Given each scene's `(limit, violated)` (all scenes of one mode, in order),
/// the value is the SMALLEST limit over every scene of the mode — so no scene reads a slew above
/// its own limit — and the mode is annotated only when one of its scenes violates.
pub fn mode_annotation(scenes: &[(f32, bool)]) -> Option<f32> {
    if !scenes.iter().any(|&(_, violated)| violated) {
        return None;
    }
    Some(scenes.iter().map(|&(limit, _)| limit).fold(f32::INFINITY, f32::min))
}

/// One load (scene 0's vertex) with its (scene, scene vertex, limit) in scene order.
type LoadScenes = (usize, Vec<(usize, usize, f32)>);

/// The forward pass of `RepairDesign::repairDesign`: each load (`items[k]`: scene `k`'s vertex,
/// scene 0's, its limit, in the reference's order) whose max slew exceeds its limit on either
/// transition in ANY scene is annotated, max rise and fall, in EVERY scene — the scenes are one
/// mode (`define_scene -mode` and `set_mode` are refused) — at the smallest limit over them
/// ([`mode_annotation`]), so the excess does not propagate.
///
/// 🔑 The design is already timed WITHOUT the annotations, and each one re-times only what it moves
/// beyond fuzzy equality ([`vyges_sta::incr::annotate_by_level`]): past there the slews stay as they
/// were, in the last digits not those of a whole timing with the annotations in place. Returns
/// each scene's annotated loads (scene 0's vertices), in order.
pub fn annotate_load_slews(graphs: &mut [Graph<'_>], incs: &mut [vyges_sta::incr::IncTimer], items: &[Vec<(usize, usize, f32)>], parasitics: &[&std::collections::HashMap<String, vyges_sta::graph::NetParasitics>]) -> Result<Vec<Vec<Annotation>>, String> {
    // by level, each load (scene 0's vertex) once, with its (scene, scene vertex, limit) in scene order
    let mut by_level: std::collections::BTreeMap<i32, Vec<LoadScenes>> = Default::default();
    let mut at_load: std::collections::HashMap<usize, (i32, usize)> = Default::default();
    for (k, loads) in items.iter().enumerate() {
        for &(vk, v, limit) in loads {
            // a load no arc or wire drives has no slew to hold
            if graphs[k].in_edges[vk].iter().all(|&e| graphs[k].is_check(e)) {
                continue;
            }
            let (level, i) = *at_load.entry(v).or_insert_with(|| {
                let level = graphs[0].with_vname(v, |n| incs[0].levels.get(n).copied()).unwrap_or(0);
                let list = by_level.entry(level).or_default();
                list.push((v, Vec::new()));
                (level, list.len() - 1)
            });
            by_level.get_mut(&level).expect("the load's level")[i].1.push((k, vk, limit));
        }
    }
    let levels: Vec<i32> = by_level.keys().copied().collect();
    let mut out: Vec<Vec<Annotation>> = vec![Vec::new(); graphs.len()];
    vyges_sta::incr::annotate_by_level(incs, graphs, parasitics, &levels, |level, gs| {
        let mut moved = Vec::new();
        for (v, scenes) in &by_level[&level] {
            let checked: Vec<(f32, bool)> = scenes.iter().map(|&(k, vk, limit)| (limit, gs[k].slew[vk][RISE][MAX] > limit || gs[k].slew[vk][FALL][MAX] > limit)).collect();
            let Some(value) = mode_annotation(&checked) else { continue };
            // `Sta::setAnnotatedSlew(pin, mode, max, rise and fall, value)`: every scene of the mode
            let at: Vec<(usize, usize)> = scenes.iter().map(|&(k, vk, _)| (k, vk)).collect();
            vyges_sta::scenes::set_annotated_slew(gs, &at, &[RISE, FALL], &[MAX], value);
            for (&(k, _, _), &(_, violated)) in scenes.iter().zip(&checked) {
                out[k].push(Annotation { load: *v, limit: value, violated });
            }
            moved.push(gs[0].vname(*v));
        }
        moved
    })?;
    Ok(out)
}

/// A set of vertices a check asks about (the clock pins): the graph's kept `HashSet`, or an
/// ordered set a caller walked.
pub trait PinSet {
    fn has(&self, v: usize) -> bool;
}

impl PinSet for std::collections::BTreeSet<usize> {
    fn has(&self, v: usize) -> bool {
        self.contains(&v)
    }
}

impl PinSet for std::collections::HashSet<usize> {
    fn has(&self, v: usize) -> bool {
        self.contains(&v)
    }
}

/// The pin's driver (`driver`) or load vertex (`Graph::pinDrvrVertex` / `pinLoadVertex`): by the
/// graph's name index, not a pass over every vertex (that was O(design) per lookup, several per
/// repeater). A name has one vertex, or two for a bidirect pin (a driver and a load): the indexed
/// one on the wrong side sends the lookup to the pass.
///
/// 🔑 A pin that is not bidirect has ONE vertex, so the indexed one on the wrong side means none
/// (an arc from an output pin asked for as a load): that answer from the pass was O(design) per
/// call. A bidirect pin's two are made one after the other (`makePinVertices`); the pass is kept
/// for one whose two are not adjacent.
pub fn vertex_named(g: &Graph<'_>, name: &str, driver: bool) -> Option<usize> {
    let &v = g.index().get(name)?;
    if g.vertices[v].is_driver == driver {
        return Some(v);
    }
    let side = |w: usize| g.vertices.get(w).is_some_and(|x| x.is_driver == driver) && g.vname(w) == name;
    if let Some(w) = [v.wrapping_sub(1), v + 1].into_iter().find(|&w| side(w)) {
        return Some(w);
    }
    if !is_bidirect(g, v) {
        return None;
    }
    (0..g.vertices.len()).position(|x| g.vertices[x].is_driver == driver && g.vname(x) == name)
}

/// Whether vertex `v`'s pin is bidirect (two vertices): a liberty `inout` port or a top `inout`
/// port. A pin of a cell no library holds is taken as one (the pass decides).
fn is_bidirect(g: &Graph<'_>, v: usize) -> bool {
    let x = &g.vertices[v];
    match &x.conn {
        vyges_sta::netlist::Conn::Port(i) => g.netlist.ports.get(*i).is_none_or(|p| p.1 == vyges_sta::netlist::PortDir::Inout),
        vyges_sta::netlist::Conn::Inst(..) => match (x.lib, x.cell.as_deref(), x.port()) {
            (Some(lib), Some(cell), Some(port)) => g.libs.get(lib).and_then(|l| l.cells.get(cell)).and_then(|c| c.port(port)).is_none_or(|p| p.direction == vyges_sta::liberty::Direction::Bidirect),
            _ => true,
        },
    }
}

/// The pin's first vertex (the lower id of a bidirect pin's two), by the name index.
pub fn first_vertex_named(g: &Graph<'_>, name: &str) -> Option<usize> {
    let v = *g.index().get(name)?;
    let other = vertex_named(g, name, !g.vertices[v].is_driver);
    Some(other.map_or(v, |w| w.min(v)))
}

/// The drivers of a load's net (`network_->drivers(pin)`), scene 0's vertices.
pub fn net_drivers(g: &Graph<'_>, load: usize) -> Vec<usize> {
    let Some(n) = g.vertex_net[load] else { return Vec::new() };
    g.netlist.nets[n].pins.iter().filter_map(|c| {
        let name = g.netlist.pin_name(c);
        vertex_named(g, &name, true)
    }).collect()
}

/// Each driver vertex by its pin name — the first, as [`net_drivers`]' search finds it.
pub fn driver_index(g: &Graph<'_>) -> std::collections::HashMap<String, usize> {
    let mut index = std::collections::HashMap::new();
    for (i, _) in g.vertices.iter().enumerate().filter(|(_, v)| v.is_driver) {
        index.entry(g.vname(i)).or_insert(i);
    }
    index
}

/// [`net_drivers`] through a [`driver_index`]: the same drivers in the same order, without a
/// search of every vertex for each pin of the net.
pub fn net_drivers_in(g: &Graph<'_>, load: usize, drivers: &std::collections::HashMap<String, usize>) -> Vec<usize> {
    let Some(n) = g.vertex_net[load] else { return Vec::new() };
    g.netlist.nets[n].pins.iter().filter_map(|c| drivers.get(g.netlist.pin_name(c).as_str()).copied()).collect()
}

// ---- repairNet's checks ----------------------------------------------------------------------

/// What the checks read about the netlist besides the graph: each pin's id order and the nets
/// `repairDriver` passes over.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct NetInfo {
    /// `dbNetwork::id(pin)` on a flat netlist: an instance pin's ITerm id × 2, a port's BTerm
    /// id × 2 + 1. A `PinSet` iterates in this order.
    pub pin_id: std::collections::HashMap<String, u64>,
    pub dont_touch: std::collections::BTreeSet<String>,
    /// Instances marked dont_touch (`Resizer::dontTouch(inst)`).
    pub dont_touch_insts: std::collections::BTreeSet<String>,
    /// Instances placed FIRM, LOCKED or COVER (`Resizer::isFixed(inst)` → `dbInst::isFixed`): they
    /// keep their footprint — no size move resizes them; a VT swap (same footprint) still may.
    pub fixed_insts: std::collections::BTreeSet<String>,
    pub abutment: std::collections::BTreeSet<String>,
    /// Nets whose signal type is neither SIGNAL nor CLOCK (SCAN, RESET, TIEOFF, ANALOG …): the
    /// ones global placement does not place, so `Resizer::isPlacedNet` turns them away while the
    /// placer's predicate is installed (see [`is_placed_net`]).
    pub unplaced_sig_type: std::collections::BTreeSet<String>,
}

/// The placer's net predicate `findResizeSlacks` installs as `placed_net_` for the reweight
/// (timingBase.cpp: `isValidSigType(net->getSigType())`, i.e. SIGNAL or CLOCK) and
/// `Resizer::isPlacedNet` reads (`!placed_net_ || placed_net_(net)`): under the placer
/// (`installed`) a net of another signal type is not repaired; with no predicate every net is.
/// At 4155ac3 it is read by `repairDriver`, `okToBufferNet` and `fullyRebuffer`.
pub fn is_placed_net(info: &NetInfo, net: &str, installed: bool) -> bool {
    !installed || !info.unplaced_sig_type.contains(net)
}

/// `gpl::isValidSigType`: SIGNAL or CLOCK.
pub fn is_valid_sig_type(sig_type: &str) -> bool {
    matches!(sig_type, "SIGNAL" | "CLOCK")
}

/// `ClkNetwork::findClkPins` (no propagated clocks, so ideal = all): breadth first from each
/// clock's source pins over wire edges and COMBINATIONAL arcs only (`ClkTreeSearchPred`), never
/// into another clock's source pin (`ClkSearchPred::searchTo`). Membership only.
pub fn clock_pins(g: &Graph<'_>, sources: &[String]) -> std::collections::BTreeSet<usize> {
    clock_pins_from(g, sources, sources)
}

/// [`clock_pins`] of the clock whose source pins are `start`, never entering a pin of `stop` (every
/// clock's sources, `isLeafPinClock`) other than its own.
fn clock_pins_from(g: &Graph<'_>, start: &[String], stop: &[String]) -> std::collections::BTreeSet<usize> {
    use vyges_sta::graph::EdgeKind;
    let source_v: Vec<usize> = start.iter().chain(stop).filter_map(|s| first_vertex_named(g, s)).collect();
    let mut seen: std::collections::BTreeSet<usize> = std::collections::BTreeSet::new();
    let mut queue: std::collections::VecDeque<usize> = std::collections::VecDeque::new();
    for v in start.iter().filter_map(|s| first_vertex_named(g, s)) {
        if seen.insert(v) {
            queue.push_back(v);
        }
    }
    while let Some(v) = queue.pop_front() {
        for &e in &g.out_edges[v] {
            let thru = match g.edges[e].kind {
                EdgeKind::Gate { set } => {
                    let vx = &g.vertices[g.edges[e].to];
                    let (lib, name) = (vx.lib.expect("an instance pin"), vx.cell.as_deref().expect("its cell"));
                    // the scene's set of the edge's key (a scene view's edges carry the link cell's)
                    g.libs[lib].cells[name].arc_sets[g.scene_set(lib, name, set)].role == vyges_sta::liberty::Role::Combinational
                }
                _ => true,
            };
            let to = g.edges[e].to;
            if thru && !source_v.contains(&to) && seen.insert(to) {
                queue.push_back(to);
            }
        }
    }
    seen
}

/// The timer's ideal clocks: the network of the clocks whose sources are `sources`
/// ([`clock_pins`], `ClkNetwork::isIdealClock`) and, at each of its pins, the ideal clock slew
/// ([`ideal_clock_slews`]) a register's clock-to-output arc and a timing check read there.
pub fn set_ideal_clock(g: &mut Graph<'_>, sources: &[String]) {
    g.ideal_clock = clock_pins(g, sources).into_iter().collect();
    g.ideal_clock_slew = ideal_clock_slews(g, sources);
}

/// `ClkNetwork::idealClkSlew(pin, rf, min_max)` at one pin of the ideal clock network, as
/// [`ideal_clock_slews`] left it on the graph (0 where none is held).
pub fn ideal_clk_slew(g: &Graph<'_>, v: usize, rf: usize, mm: usize) -> f32 {
    g.ideal_clock_slew.get(&v).map_or(0.0, |s| s[rf][mm])
}

/// `ClkNetwork::idealClkSlew(pin, rf, min_max)` at every pin of the ideal clock network: over the
/// ideal clocks whose own network (`findClkPins(ideal_only)`, one walk per clock from its sources)
/// reaches the pin, the largest slew for max and the smallest for min (`MinMax::compare` from
/// `initValue`), a slew no `set_clock_transition` set counting 0 (`Clock::slew`). Empty when no
/// clock has a transition: every pin reads 0 (`idealClkSlew` with no clock, or all at 0).
pub fn ideal_clock_slews(g: &Graph<'_>, sources: &[String]) -> std::collections::HashMap<usize, [[f32; 2]; 2]> {
    use vyges_sta::liberty::{MAX, MIN};
    let mut out: std::collections::HashMap<usize, [[f32; 2]; 2]> = std::collections::HashMap::new();
    let clocks: Vec<&vyges_sta::graph::ClockSlew> = g.sdc.clock_slews.iter().filter(|c| !c.sources.is_empty() && c.sources.iter().all(|s| sources.contains(s))).collect();
    if clocks.is_empty() {
        return out;
    }
    // A clock without a transition still takes part in the fold, at 0, where it reaches a pin.
    // (sources, slew per rise/fall and min/max).
    type Slews = [[Option<f32>; 2]; 2];
    let mut with_zero: Vec<(Vec<String>, Slews)> = clocks.iter().map(|c| (c.sources.clone(), c.slew)).collect();
    let mut rest: Vec<&String> = sources.iter().filter(|s| !clocks.iter().any(|c| c.sources.contains(s))).collect();
    rest.dedup();
    with_zero.extend(rest.into_iter().map(|s| (vec![s.clone()], [[None; 2]; 2])));
    let init = [[f32::INFINITY, -f32::INFINITY]; 2];
    for (start, slew) in &with_zero {
        for v in clock_pins_from(g, start, sources) {
            if !g.ideal_clock.contains(&v) {
                continue;
            }
            let s = out.entry(v).or_insert(init);
            for rf in 0..2 {
                let (lo, hi) = (slew[rf][MIN].unwrap_or(0.0), slew[rf][MAX].unwrap_or(0.0));
                if lo < s[rf][MIN] {
                    s[rf][MIN] = lo;
                }
                if hi > s[rf][MAX] {
                    s[rf][MAX] = hi;
                }
            }
        }
    }
    out
}

/// `Network::connectedPinIterator(pin)` on a flat netlist: the pins of the pin's net, as a
/// `PinSet` — in [`NetInfo::pin_id`] order.
pub fn connected_pins(g: &Graph<'_>, info: &NetInfo, v: usize) -> Vec<usize> {
    let Some(n) = g.vertex_net[v] else { return vec![v] };
    let mut pins: Vec<usize> = g.netlist.nets[n]
        .pins
        .iter()
        .filter_map(|c| g.index().get(g.netlist.pin_name(c).as_str()).copied())
        .collect();
    if !pins.contains(&v) {
        pins.push(v);
    }
    pins.sort_by_key(|&p| info.pin_id.get(&g.vname(p)).copied().unwrap_or(u64::MAX));
    pins.dedup();
    pins
}

/// The liberty port of an instance pin.
fn port_of<'g>(g: &'g Graph<'_>, v: usize) -> Option<(&'g Library, &'g vyges_sta::liberty::Port)> {
    let vx = &g.vertices[v];
    let lib = &g.libs[vx.lib?];
    let port = lib.cells.get(vx.cell.as_deref()?)?.port(vx.port()?)?;
    Some((lib, port))
}

/// The liberty port whose limits a pin's checks read (`CheckSlews` / `CheckCapacitances` /
/// `CheckFanouts::findLimit`): an instance pin's own; for a top-level port with a driving cell,
/// that cell's `-pin` port (in this scene's library).
fn limit_port_of<'g>(g: &'g Graph<'_>, v: usize) -> Option<(&'g Library, &'g vyges_sta::liberty::Port)> {
    port_of(g, v).or_else(|| drive_port(g, v))
}

/// A top-level port's driving cell output port (`InputDrive::driveCell`'s `to_port`).
pub fn drive_port<'g>(g: &'g Graph<'_>, v: usize) -> Option<(&'g Library, &'g vyges_sta::liberty::Port)> {
    if !matches!(g.vertices[v].conn, Conn::Port(_)) {
        return None;
    }
    let d = g.sdc.input_drive.get(&g.vname(v))?;
    let lib = g.libs.iter().find(|l| l.cells.contains_key(&d.cell))?;
    Some((lib, lib.cells[&d.cell].port(&d.to_port)?))
}

/// `CheckSlews::findLimit(pin, …)` with no clock domains: an instance pin's is its port's
/// ([`find_slew_limit`]); a top-level port's is the design's alone (port limits and input
/// drives are refused upstream).
fn pin_slew_limit(g: &Graph<'_>, v: usize, limits: &Limits) -> (f32, bool) {
    match limit_port_of(g, v) {
        Some((lib, port)) => find_slew_limit(lib, port.direction, port.max_transition, limits),
        None => match limits.design_max_transition {
            Some(l) => (l, true),
            None => (INF, false),
        },
    }
}

/// One `CheckSlews::check` result.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SlewCheck {
    pub slew: f32,
    pub limit: f32,
    pub slack: f32,
    pub rf: usize,
    pub scene: usize,
}

/// `Sta::checkSlew(pin, scenes, max, check_clks = false)`: skipped on an ideal clock pin;
/// otherwise over the scenes in order, then rise then fall with a limit (the scene port's),
/// `slack = limit − slew` (max slew); a smaller slack wins, a fuzzy tie with a LOWER transition
/// index wins too (so a later scene's rise can replace an earlier scene's fall). `None`: no limit
/// (no scene).
pub fn check_slew(sc: &Scenes<'_, '_>, v: usize, limits: &Limits, clocks: &impl PinSet) -> Option<SlewCheck> {
    check_slew_clks(sc, v, limits, clocks, None)
}

/// `Sta::checkSlew(pin, scenes, max, check_clks)`: [`check_slew`], and with `check_clks` (each
/// scene's search given, and a clock-scoped limit set) `CheckSlews::findLimit` also takes, per
/// edge, the data-path limit of each of the pin's clock domains in that scene when tighter (an
/// ideal clock pin is not checked, so its clock-path limit never applies here).
pub fn check_slew_clks(sc: &Scenes<'_, '_>, v: usize, limits: &Limits, clocks: &impl PinSet, check_clks: Option<&[vyges_sta::search::Search<'_, '_>]>) -> Option<SlewCheck> {
    let clk_limit = check_clks.map(|ss| move |k: usize, vk: usize, rf: usize| clock_slew_limit(limits, &ss[k], vk, false, rf));
    check_slew_with(sc, v, limits, clocks, clk_limit.as_ref().map(|f| f as &dyn Fn(usize, usize, usize) -> f32))
}

/// [`check_slew_clks`] with the pins' clock limit given as `clk_limit(scene, scene vertex, rf)`
/// (the data-path limit of the pin's domains in that scene).
pub fn check_slew_with(sc: &Scenes<'_, '_>, v: usize, limits: &Limits, clocks: &impl PinSet, check_clks: Option<&dyn Fn(usize, usize, usize) -> f32>) -> Option<SlewCheck> {
    if clocks.has(v) {
        return None;
    }
    let check_clks = check_clks.filter(|_| !limits.clock_slew_limits.is_empty());
    let mut best: Option<SlewCheck> = None;
    for (k, g) in sc.graphs.iter().enumerate() {
        let vk = sc.at(k, v);
        for rf in [RISE, FALL] {
            let (mut limit, mut exists) = pin_slew_limit(g, vk, limits);
            if let Some(clk_limit) = check_clks {
                let limit1 = clk_limit(k, vk, rf);
                if limit1 < INF && (!exists || limit > limit1) {
                    (limit, exists) = (limit1, true);
                }
            }
            if !exists {
                continue;
            }
            let slew = g.slew[vk][rf][MAX];
            let slack = limit - slew;
            let take = match &best {
                None => true,
                Some(b) => slack < b.slack || (vyges_sta::fuzzy::equal(slack, b.slack) && rf < b.rf),
            };
            if take {
                best = Some(SlewCheck { slew, limit, slack, rf, scene: k });
            }
        }
    }
    best
}

/// `limit · (1 − margin / 100)`: a float limit times a double factor, narrowed back.
fn margined(limit: f32, margin: f64) -> f32 {
    (f64::from(limit) * (1.0 - margin / 100.0)) as f32
}

/// `RepairDesign::checkSlew(drvr)`: the timer's check, its limit margined, `slack = limit −
/// slew`. With no limit: limit and slack INF and the slew NOT written — the caller's
/// uninitialized local, which this build reads as 0, so it is `None` here.
///
/// `check_clks` (`haveClkSlewLimits`): the pin's clock-scoped data-path limit, from `pin_clocks`,
/// when tighter (`Sta::checkSlew` with clocks).
pub fn repair_check_slew(sc: &Scenes<'_, '_>, v: usize, limits: &Limits, clocks: &impl PinSet, slew_margin: f64, pin_clocks: Option<&PinClockDomains>) -> (Option<f32>, f32, f32, Option<usize>) {
    let (mut slew, mut limit, mut slack, mut scene) = (None, INF, INF, None);
    let clk_limit = pin_clocks.map(|pc| pc.check_clks(limits, sc));
    if let Some(c) = check_slew_with(sc, v, limits, clocks, clk_limit.as_deref()) {
        let limit1 = margined(c.limit, slew_margin);
        let slack1 = limit1 - c.slew;
        if slack1 < slack {
            (slew, limit, slack, scene) = (Some(c.slew), limit1, slack1, Some(c.scene));
        }
    }
    (slew, limit, slack, scene)
}

/// The outputs of `Resizer::checkLoadSlews`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LoadSlews {
    /// Written only when a load sets the smallest slack; otherwise the CALLER'S value is kept
    /// (the reference passes in the variables of its driver check).
    pub slew: Option<f32>,
    pub limit: f32,
    pub slack: f32,
    /// The scene of the smallest slack, when a load set it.
    pub scene: Option<usize>,
}

/// `Resizer::checkLoadSlews(drvr, margin)`: every other connected pin, in pin-set order. With a
/// limit: margined, then the RUNNING minimum of the limits so far; `slack = that − slew`; the
/// smallest slack sets the slew. Without one (an ideal clock pin, or no limit): when the pin has
/// a liberty port whose library has a `default_max_transition`, that default becomes the
/// running limit — and nothing else (the reference computes a slew there and drops it).
pub fn check_load_slews(sc: &Scenes<'_, '_>, info: &NetInfo, drvr: usize, limits: &Limits, clocks: &impl PinSet, slew_margin: f64, check_clks: Option<&[vyges_sta::search::Search<'_, '_>]>) -> LoadSlews {
    let clk_limit = check_clks.map(|ss| move |k: usize, vk: usize, rf: usize| clock_slew_limit(limits, &ss[k], vk, false, rf));
    check_load_slews_with(sc, info, drvr, limits, clocks, slew_margin, clk_limit.as_ref().map(|f| f as &dyn Fn(usize, usize, usize) -> f32))
}

/// [`check_load_slews`] with the loads' clock limit given as `clk_limit(scene, scene vertex, rf)`.
pub fn check_load_slews_with(sc: &Scenes<'_, '_>, info: &NetInfo, drvr: usize, limits: &Limits, clocks: &impl PinSet, slew_margin: f64, check_clks: Option<&dyn Fn(usize, usize, usize) -> f32>) -> LoadSlews {
    let g = sc.link();
    let mut out = LoadSlews { slew: None, limit: INF, slack: INF, scene: None };
    for p in connected_pins(g, info, drvr) {
        if p == drvr {
            continue;
        }
        match check_slew_with(sc, p, limits, clocks, check_clks) {
            None => {
                if let Some((lib, _)) = port_of(g, p) {
                    if let Some(default) = lib.default_max_transition {
                        out.limit = default;
                    }
                }
            }
            Some(c) => {
                let limit1 = margined(c.limit, slew_margin).min(out.limit);
                out.limit = limit1;
                let slack1 = limit1 - c.slew;
                if slack1 < out.slack {
                    out.slew = Some(c.slew);
                    out.slack = slack1;
                    out.scene = Some(c.scene);
                }
            }
        }
    }
    out
}

/// `Resizer::kDefaultMaxFanout`: the load-pin backstop when nothing constrains fanout.
pub const DEFAULT_MAX_FANOUT: f32 = 50.0;

/// `Sta::checkFanout(drvr, mode, max)` (`CheckFanouts::check`): the fanout load of the connected
/// non-port loads (`fanout_load`, else the library default, else nothing; a pin with no liberty
/// port counts 1) against the port's `max_fanout` or, for an output, its library's
/// `default_max_fanout`, the design's limit when tighter. No limit (or an ideal clock pin):
/// fanout 0, limit and slack INF.
pub fn sta_check_fanout(g: &Graph<'_>, info: &NetInfo, drvr: usize, limits: &Limits, clocks: &impl PinSet) -> (f32, f32, f32) {
    let ideal_clock = clocks.has(drvr);
    let mut fanout = 0.0f32;
    for p in connected_pins(g, info, drvr) {
        let is_load = !g.vertices[p].is_driver;
        let top_port = matches!(g.vertices[p].conn, Conn::Port(_));
        if is_load && !top_port {
            match port_of(g, p) {
                Some((lib, port)) => {
                    if let Some(l) = port.fanout_load.or(lib.default_fanout_load) {
                        fanout += l;
                    }
                }
                None => fanout += 1.0,
            }
        }
    }
    let mut check = (0.0f32, INF, INF);
    if !ideal_clock {
        // `CheckFanouts::findLimit`: the design's limit, then the port's own (or, for an output,
        // its library's default) when tighter.
        let port_limit = match limit_port_of(g, drvr) {
            Some((lib, port)) => port.max_fanout.or(if port.direction.drives() { lib.default_max_fanout } else { None }),
            None => None,
        };
        let limit = match (limits.design_max_fanout, port_limit) {
            (Some(d), Some(p)) => Some(if d > p { p } else { d }),
            (d, p) => d.or(p),
        };
        if let Some(l) = limit {
            check = (fanout, l, l - fanout);
        }
    }
    check
}

/// `Resizer::checkFanout(drvr, max)`: the timer's check ([`sta_check_fanout`]); with no limit
/// the backstop applies: the number of load pins (`FindNetDrvrLoads`), against 50.
pub fn check_fanout(g: &Graph<'_>, info: &NetInfo, drvr: usize, limits: &Limits, clocks: &impl PinSet) -> (f32, f32, f32) {
    let check = sta_check_fanout(g, info, drvr, limits, clocks);
    if check.1 < INF || clocks.has(drvr) {
        return check;
    }
    let loads = connected_pins(g, info, drvr).into_iter().filter(|&p| !g.vertices[p].is_driver).count();
    if loads == 0 {
        return check;
    }
    let count = loads as f32;
    (count, DEFAULT_MAX_FANOUT, DEFAULT_MAX_FANOUT - count)
}

/// `Sta::checkCapacitance(drvr, scenes, max)`: on a driver that is not an ideal clock pin, with
/// a limit ([`find_cap_limit`]: the design's and the pin's port's, the tighter) —
/// `slack = limit − loadCap` (rise taken; fall is the same cap). No limit: cap 0, limit −INF,
/// slack INF, no scene.
/// Over the scenes in order (each its scene port's limit and its own load cap), rise then fall:
/// a FUZZILY smaller slack wins, a fuzzy tie with a lower transition index too. Returns the scene.
pub fn check_capacitance<P: std::borrow::Borrow<std::collections::HashMap<String, vyges_sta::graph::NetParasitics>>>(sc: &Scenes<'_, '_>, drvr: usize, parasitics: &[P], clocks: &impl PinSet, limits: &Limits) -> (f32, f32, f32, bool, Option<usize>) {
    let mut best: Option<(f32, f32, f32, usize, usize)> = None;
    if !clocks.has(drvr) {
        for (k, g) in sc.graphs.iter().enumerate() {
            let vk = sc.at(k, drvr);
            let Some(limit) = find_cap_limit(g, vk, limits) else { continue };
            for rf in [RISE, FALL] {
                let cap = g.load_cap(vk, std::borrow::Borrow::borrow(&parasitics[k]));
                let slack = limit - cap;
                let take = match &best {
                    None => true,
                    Some(b) => vyges_sta::fuzzy::less(slack, b.2) || (vyges_sta::fuzzy::equal(slack, b.2) && rf < b.3),
                };
                if take {
                    best = Some((cap, limit, slack, rf, k));
                }
            }
        }
    }
    match best {
        Some((cap, limit, slack, _, k)) => (cap, limit, slack, true, Some(k)),
        None => (0.0, -INF, INF, false, None),
    }
}

/// `PreChecks::checkCapLimit`'s threshold: the smallest input capacitance over every library's
/// buffers and inverters (liberty `dont_use` excluded, as `buffers()` / `inverters()` do).
pub fn min_cap_load(libs: &[Library]) -> f32 {
    let mut min = INF;
    for lib in libs {
        for cell in lib.cells.values().filter(|c| !c.dont_use && (c.is_buffer() || c.is_inverter())) {
            if let Some((input, _)) = cell.buffer_ports() {
                min = min.min(input.capacitance.iter().flatten().copied().fold(f32::MIN, f32::max));
            }
        }
    }
    min
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Rule (`RepairDesign::repairDesign` forward pass, OpenROAD #12543 at the b6cfa691 pin): the
    /// slew annotation is the mode's — when ANY scene of the mode violates, every scene of the
    /// mode is annotated at the smallest limit over ALL its scenes (a non-violating scene's
    /// tighter limit included); no violation, no annotation. (Before: each violating scene its own
    /// limit, then the smallest over the VIOLATING scenes.)
    #[test]
    fn a_mode_annotation_is_the_smallest_limit_over_every_scene_once_one_violates() {
        assert_eq!(mode_annotation(&[(0.3, true), (0.2, false)]), Some(0.2));
        assert_eq!(mode_annotation(&[(0.2, false), (0.3, true), (0.25, true)]), Some(0.2));
        assert_eq!(mode_annotation(&[(0.3, false), (0.2, false)]), None);
        assert_eq!(mode_annotation(&[]), None);
    }

    /// Upstream rule (4155ac3): `TimingBase::executeTimingDriven` passes `findResizeSlacks` the
    /// placer's predicate `isValidSigType(net->getSigType())` — SIGNAL or CLOCK — which
    /// `Resizer::isPlacedNet` applies only while installed (`!placed_net_ || placed_net_(net)`).
    /// So under the reweight a SCAN net keeps its loads unbuffered (simple01-td-scan-net: 63
    /// buffers in 27 nets, not 74 in 28), and a plain repair_design buffers it like any other.
    #[test]
    fn placed_net_predicate_is_the_placers_sig_types() {
        assert!(is_valid_sig_type("SIGNAL") && is_valid_sig_type("CLOCK"));
        for t in ["SCAN", "RESET", "TIEOFF", "ANALOG", "POWER", "GROUND"] {
            assert!(!is_valid_sig_type(t), "{t} is not a placed net type");
        }
        let mut info = NetInfo::default();
        info.unplaced_sig_type.insert("scan".into());
        assert!(!is_placed_net(&info, "scan", true), "under the placer a SCAN net is not placed");
        assert!(is_placed_net(&info, "scan", false), "no predicate: every net is placed");
        assert!(is_placed_net(&info, "data", true));
    }

    fn lib(default_max: Option<f32>) -> Library {
        Library { default_max_transition: default_max, ..Default::default() }
    }

    /// Two clocks through buffers to flops: `ca` -> b1 -> r1/CK and `cb` -> b2 -> r2/CK, and a
    /// mux-free merge: `ca` also reaches r2/CK through b3 (two clocks at one pin).
    fn two_clock_graph_libs() -> Vec<Library> {
        let text = "library (t) { time_unit : \"1ns\"; capacitive_load_unit (1, pf);\n\
            cell (BUF) { pin (A) { direction : input; capacitance : 0.001; }\n\
              pin (X) { direction : output; function : \"A\"; timing () { related_pin : \"A\"; timing_sense : positive_unate; cell_rise (scalar) { values (\"0.01\"); } cell_fall (scalar) { values (\"0.01\"); } rise_transition (scalar) { values (\"0.01\"); } fall_transition (scalar) { values (\"0.01\"); } } } }\n\
            cell (AND) { pin (A) { direction : input; capacitance : 0.001; } pin (B) { direction : input; capacitance : 0.001; }\n\
              pin (X) { direction : output; function : \"A&B\"; timing () { related_pin : \"A\"; timing_sense : positive_unate; cell_rise (scalar) { values (\"0.01\"); } cell_fall (scalar) { values (\"0.01\"); } rise_transition (scalar) { values (\"0.01\"); } fall_transition (scalar) { values (\"0.01\"); } } timing () { related_pin : \"B\"; timing_sense : positive_unate; cell_rise (scalar) { values (\"0.01\"); } cell_fall (scalar) { values (\"0.01\"); } rise_transition (scalar) { values (\"0.01\"); } fall_transition (scalar) { values (\"0.01\"); } } } }\n\
            cell (DFF) { ff (IQ, IQN) { next_state : \"D\"; clocked_on : \"CK\"; }\n\
              pin (D) { direction : input; capacitance : 0.001; timing () { related_pin : \"CK\"; timing_type : setup_rising; } }\n\
              pin (CK) { direction : input; clock : true; capacitance : 0.001; }\n\
              pin (Q) { direction : output; function : \"IQ\"; timing () { related_pin : \"CK\"; timing_type : rising_edge; } } }\n}\n";
        vec![Library::read(&vyges_sta::liberty_parse::parse(text).unwrap()).unwrap()]
    }

    fn two_clock_netlist() -> vyges_sta::netlist::Netlist {
        use vyges_sta::netlist::{inst, Conn, Net, PortDir};
        let net = |name: &str, pins: Vec<Conn>| std::sync::Arc::new(Net { name: name.into(), pins });
        let i = |k: usize, p: &str| Conn::Inst(k, p.into());
        vyges_sta::netlist::Netlist {
            insts: vec![inst("b1", "BUF"), inst("b2", "BUF"), inst("g", "AND"), inst("r1", "DFF"), inst("r2", "DFF")],
            ports: vec![("ca".into(), PortDir::Input), ("cb".into(), PortDir::Input)],
            nets: vec![
                net("ca", vec![i(0, "A"), i(2, "A"), Conn::Port(0)]),
                net("cb", vec![i(1, "A"), i(2, "B"), Conn::Port(1)]),
                net("n1", vec![i(0, "X"), i(3, "CK")]),
                net("n2", vec![i(1, "X")]),
                net("n3", vec![i(2, "X"), i(4, "CK")]),
            ],
        }
    }

    // Rule (`ClkNetwork::idealClkSlew`): at a pin of the ideal clock network, over the ideal clocks
    // whose own network (`findClkPins`, one walk per clock) reaches it, the LARGEST slew for max and
    // the SMALLEST for min (`MinMax::compare` from `initValue`), a clock with no
    // `set_clock_transition` counting 0 (`Clock::slew`); 0 with no transition anywhere. A clock's
    // walk never enters another clock's source (`ClkSearchPred::searchTo`).
    #[test]
    fn ideal_clock_slew_folds_the_clocks_reaching_each_pin() {
        use vyges_sta::graph::ClockSlew;
        use vyges_sta::liberty::MIN;
        let libs = two_clock_graph_libs();
        let nl = two_clock_netlist();
        let mut g = Graph::build(&libs, &nl).unwrap();
        let sources = vec!["ca".to_string(), "cb".to_string()];
        let v = |g: &Graph<'_>, n: &str| (0..g.vertices.len()).position(|x| g.vname(x) == n && !g.vertices[x].is_driver).unwrap();
        // no transition: every pin reads 0
        set_ideal_clock(&mut g, &sources);
        assert!(g.ideal_clock_slew.is_empty());
        assert_eq!(ideal_clk_slew(&g, v(&g, "r1/CK"), RISE, MAX), 0.0);
        // `ca` 0.3 (rise max 0.5), `cb` none: r1/CK (ca only) reads ca's; r2/CK (both) reads the
        // larger for max and cb's 0 for min
        g.sdc.clock_slews = vec![ClockSlew { name: "a".into(), sources: vec!["ca".into()], slew: [[Some(0.3), Some(0.5)], [Some(0.3), Some(0.3)]] }];
        set_ideal_clock(&mut g, &sources);
        let (r1, r2) = (v(&g, "r1/CK"), v(&g, "r2/CK"));
        assert_eq!((ideal_clk_slew(&g, r1, RISE, MAX), ideal_clk_slew(&g, r1, RISE, MIN), ideal_clk_slew(&g, r1, FALL, MAX)), (0.5, 0.3, 0.3));
        assert_eq!((ideal_clk_slew(&g, r2, RISE, MAX), ideal_clk_slew(&g, r2, RISE, MIN)), (0.5, 0.0));
        // both set: max the larger, min the smaller
        g.sdc.clock_slews.push(ClockSlew { name: "b".into(), sources: vec!["cb".into()], slew: [[Some(0.1), Some(0.7)], [None, None]] });
        set_ideal_clock(&mut g, &sources);
        assert_eq!((ideal_clk_slew(&g, r2, RISE, MAX), ideal_clk_slew(&g, r2, RISE, MIN), ideal_clk_slew(&g, r2, FALL, MAX)), (0.7, 0.1, 0.3));
        assert_eq!(ideal_clk_slew(&g, r1, RISE, MAX), 0.5, "cb's network does not reach r1");
        // a clock that is not ideal here (its source not among the ideal sources) takes no part
        set_ideal_clock(&mut g, &["ca".to_string()]);
        assert_eq!(ideal_clk_slew(&g, v(&g, "r2/CK"), RISE, MAX), 0.5);
    }

    fn port(name: &str, direction: Direction, max_cap: Option<f32>) -> vyges_sta::liberty::Port {
        vyges_sta::liberty::Port { name: name.into(), direction, max_capacitance: max_cap, ..Default::default() }
    }

    // A scene's graph lists an instance's pins in ITS library's port order, so scene k's vertex
    // for scene 0's is the one of the same name and direction — the same index when the orders
    // agree (the common case, answered without an index), found by name when they do not.
    #[test]
    fn scene_vertex_is_found_by_name_when_port_order_differs() {
        let cell = |ports: Vec<vyges_sta::liberty::Port>| vyges_sta::liberty::Cell { name: "c".into(), ports, ..Default::default() };
        let lib = |c: vyges_sta::liberty::Cell| Library { cells: [("c".to_string(), c)].into_iter().collect(), ..Default::default() };
        let ay = lib(cell(vec![port("A", Direction::Input, None), port("Y", Direction::Output, None)]));
        let ya = lib(cell(vec![port("Y", Direction::Output, None), port("A", Direction::Input, None)]));
        let nl = vyges_sta::netlist::Netlist { insts: vec![vyges_sta::netlist::inst("u1", "c")], ports: Vec::new(), nets: Vec::new() };
        let (l0, l1) = (vec![ay], vec![ya]);
        let same = [Graph::build(&l0, &nl).unwrap(), Graph::build(&l0, &nl).unwrap()];
        let sc = Scenes::new(&same);
        assert_eq!((sc.at(1, 0), sc.at(1, 1)), (0, 1));
        let swapped = [Graph::build(&l0, &nl).unwrap(), Graph::build(&l1, &nl).unwrap()];
        let sc = Scenes::new(&swapped);
        for v in 0..2 {
            let w = sc.at(1, v);
            assert_eq!((swapped[1].vname(w), swapped[1].vertices[w].is_driver), (swapped[0].vname(v), swapped[0].vertices[v].is_driver));
        }
        assert_ne!(sc.at(1, 0), 0);
    }

    // Rule (CheckCapacitances::findLimit, Resizer::maxLoad): "default to top (design) limit",
    // then `if (exists1 && (!exists || min_max->compare(limit, limit1)))` takes the other — for
    // max, the smaller; either alone stands.
    // Rule (OpenSTA `Graph::pinVertices`: a bidirect pin has a driver vertex and a load vertex,
    // any other pin one): a pin's vertex on either side, looked up by the name index, is the one
    // a pass over every vertex finds.
    #[test]
    fn a_vertex_by_name_is_the_one_the_pass_finds_on_either_side() {
        let cell = vyges_sta::liberty::Cell { name: "c".into(), ports: vec![port("A", Direction::Input, None), port("P", Direction::Bidirect, None), port("Y", Direction::Output, None)], ..Default::default() };
        let libs = vec![Library { cells: [("c".to_string(), cell)].into_iter().collect(), ..Default::default() }];
        let nl = vyges_sta::netlist::Netlist { insts: vec![vyges_sta::netlist::inst("u1", "c")], ports: Vec::new(), nets: Vec::new() };
        let g = Graph::build(&libs, &nl).unwrap();
        assert!((0..g.vertices.len()).filter(|&x| g.vname(x) == "u1/P").count() == 2, "the bidirect pin has two vertices");
        for name in ["u1/A", "u1/P", "u1/Y", "u1/Q"] {
            for driver in [false, true] {
                let pass = (0..g.vertices.len()).position(|x| g.vertices[x].is_driver == driver && g.vname(x) == name);
                assert_eq!(vertex_named(&g, name, driver), pass, "{name} driver={driver}");
            }
            assert_eq!(first_vertex_named(&g, name), (0..g.vertices.len()).position(|x| g.vname(x) == name), "{name} first");
        }
    }

    #[test]
    fn the_tighter_max_limit_wins_and_either_alone_stands() {
        assert_eq!(tighter_max(Some(5.0), Some(3.0)), Some(3.0));
        assert_eq!(tighter_max(Some(3.0), Some(5.0)), Some(3.0));
        assert_eq!(tighter_max(Some(3.0), None), Some(3.0));
        assert_eq!(tighter_max(None, Some(5.0)), Some(5.0));
        assert_eq!(tighter_max(None, None), None);
    }

    // Rule (Resizer::outputMaxCap, OpenROAD #12001): over the OUTPUT ports in order, the first
    // POSITIVE limit — the design's tightened by the port's — returns it, else 0. With a design
    // limit the first output port answers, even when a later one has a tighter limit of its own;
    // a zero limit (the old `exists` test returned it) now falls through to the next output.
    #[test]
    fn max_load_takes_the_first_output_port_with_any_limit() {
        let cell = vyges_sta::liberty::Cell { name: "c".into(), ports: vec![port("A", Direction::Input, Some(1.0)), port("Y", Direction::Output, None), port("Z", Direction::Output, Some(4.0))], ..Default::default() };
        let none = Limits::default();
        let design = |c: f32| Limits { design_max_capacitance: Some(c), ..Default::default() };
        assert_eq!(max_load(&cell, &none), 4.0);
        assert_eq!(max_load(&cell, &design(9.0)), 9.0);
        assert_eq!(max_load(&cell, &design(2.0)), 2.0);
        let bare = vyges_sta::liberty::Cell { name: "b".into(), ports: vec![port("Y", Direction::Output, None)], ..Default::default() };
        assert_eq!(max_load(&bare, &none), 0.0);
        let zero = vyges_sta::liberty::Cell { name: "z".into(), ports: vec![port("Y", Direction::Output, Some(0.0)), port("Z", Direction::Output, Some(4.0))], ..Default::default() };
        assert_eq!(max_load(&zero, &none), 4.0, "a zero limit passes to the next output");
    }

    // Rule (CheckCapacitances::findLimit): on a top-level port, the design limit tightened by the
    // PORT's own SDC limit (`capacitanceLimit(port)`); on an instance pin, by its liberty port's —
    // a port limit never reaches an instance pin, and a looser one leaves the design's.
    #[test]
    fn a_port_cap_limit_tightens_only_its_own_port() {
        const LIB: &str = r#"library (t) { time_unit : "1ns"; capacitive_load_unit (1, pf);
          cell (buf) { pin (A) { direction : input; capacitance : 0.001; }
            pin (X) { direction : output; function : "A"; max_capacitance : 0.5; } } }"#;
        let libs = vec![Library::read(&vyges_sta::liberty_parse::parse(LIB).unwrap()).unwrap()];
        let netlist = vyges_sta::netlist::Netlist {
            insts: vec![vyges_sta::netlist::inst("b", "buf")],
            ports: vec![("in".into(), vyges_sta::netlist::PortDir::Input), ("out".into(), vyges_sta::netlist::PortDir::Output)],
            nets: vec![
                vyges_sta::netlist::Net { name: "in".into(), pins: vec![Conn::Port(0), Conn::Inst(0, "A".into())] }.into(),
                vyges_sta::netlist::Net { name: "out".into(), pins: vec![Conn::Inst(0, "X".into()), Conn::Port(1)] }.into(),
            ],
        };
        let g = Graph::build(&libs, &netlist).unwrap();
        let v = |n: &str| (0..g.vertices.len()).position(|x| g.vname(x) == n).unwrap();
        let limits = |design: Option<f32>, port: &[(&str, f32)]| Limits { design_max_capacitance: design, port_max_capacitance: port.iter().map(|&(p, c)| (p.to_string(), c)).collect(), ..Default::default() };
        assert_eq!(find_cap_limit(&g, v("in"), &limits(None, &[])), None);
        assert_eq!(find_cap_limit(&g, v("in"), &limits(None, &[("in", 2e-12)])), Some(2e-12));
        assert_eq!(find_cap_limit(&g, v("in"), &limits(Some(1e-12), &[("in", 2e-12)])), Some(1e-12), "a looser port limit loses");
        assert_eq!(find_cap_limit(&g, v("in"), &limits(Some(3e-12), &[("in", 2e-12)])), Some(2e-12));
        assert_eq!(find_cap_limit(&g, v("b/X"), &limits(None, &[("in", 1e-15), ("b/X", 1e-15)])), Some(0.5e-12), "an instance pin reads its liberty port only");
    }

    // Rule (set_max_capacitance, Tcl `capacitance_ui_sta`): the user value times the cap unit's
    // float scale in double, narrowed once. 1.1 fF lands on bits 269e86d6; narrowing 1.1 to float
    // first would give 269e86d7, one ulp up.
    #[test]
    fn a_design_cap_limit_rounds_where_the_command_does() {
        assert_eq!(user_cap_to_sta(1.1, 1e-15).to_bits(), 0x269e_86d6);
        assert_ne!(user_cap_to_sta(1.1, 1e-15).to_bits(), (1.1f32 * 1e-15f32).to_bits());
    }

    // Rule (Resizer::maxInputSlew(port, corner)): the limit is the CORNER port's; the fallback
    // default is the LINK port's library's, whatever the corner's says.
    #[test]
    fn a_corner_limit_falls_back_to_the_link_librarys_default() {
        let none = Limits::default();
        assert_eq!(max_input_slew_at(&lib(Some(5.0)), &lib(Some(9.0)), Direction::Input, None, &none), 5.0);
        assert_eq!(max_input_slew_at(&lib(Some(5.0)), &lib(Some(9.0)), Direction::Input, Some(3.0), &none), 3.0, "the corner port's own limit");
        assert_eq!(max_input_slew_at(&lib(Some(5.0)), &lib(Some(9.0)), Direction::Output, None, &none), 9.0, "an output's limit is the corner library's default (findLimit)");
    }

    // Rules (CheckSlews::findLimit, Resizer::maxInputSlew): the design limit, tightened by the
    // port's own; the library default counts for an OUTPUT in findLimit, and for any port once
    // there is no limit or it is 0; else INF.
    #[test]
    fn the_slew_limit_layers_design_port_and_library_default() {
        let none = Limits::default();
        let design = Limits { design_max_transition: Some(2.0), ..Default::default() };
        assert_eq!(max_input_slew(&lib(None), Direction::Input, None, &none), INF);
        assert_eq!(max_input_slew(&lib(Some(5.0)), Direction::Input, None, &none), 5.0, "input: the default, as maxInputSlew's fallback");
        assert_eq!(max_input_slew(&lib(Some(5.0)), Direction::Input, None, &design), 2.0, "the design limit exists, so no fallback");
        assert_eq!(max_input_slew(&lib(None), Direction::Input, Some(1.0), &design), 1.0, "the port's tighter limit");
        assert_eq!(max_input_slew(&lib(None), Direction::Input, Some(3.0), &design), 2.0, "a looser port limit loses");
        assert_eq!(find_slew_limit(&lib(Some(4.0)), Direction::Output, None, &design), (2.0, true), "an output's default, looser, loses");
        assert_eq!(find_slew_limit(&lib(Some(1.5)), Direction::Output, None, &design), (1.5, true));
        assert_eq!(max_input_slew(&lib(Some(7.0)), Direction::Input, Some(0.0), &none), 7.0, "a 0 limit falls back");
    }

    /// Rules (`Resizer::clockSlewLimit(pin, scene, rf)` over `Search::clockDomains(pin, mode)`,
    /// OpenROAD #12554): with no clock-scoped `set_max_transition` a pin's clock limit is INF.
    /// With one, a pin takes the smallest limit of that edge over the clocks of the paths at it —
    /// the data-path limit on a data pin, the clock-path limit on an ideal clock pin; a clock
    /// that does not reach the pin, or sets only the other kind or edge, adds nothing.
    #[test]
    fn a_clock_slew_limit_is_the_tightest_over_the_pins_clocks() {
        use crate::timed_fixture as fx;
        let libs = vec![fx::library()];
        let (netlist, sdc) = (fx::netlist(), fx::sdc());
        let g = fx::graph(&libs, &netlist, &sdc);
        let s = fx::search(&g, &sdc);
        let (q1, d1, ck1, cb) = (fx::vertex(&g, "f1/Q", true), fx::vertex(&g, "f1/D", false), fx::vertex(&g, "f1/CLK", false), fx::vertex(&g, "b1/X", true));
        let lim = |limits: &Limits, v: usize, rf: usize| clock_slew_limit(limits, &s, v, g.ideal_clock.contains(&v), rf);
        let mut limits = Limits::default();
        assert_eq!(lim(&limits, q1, RISE), INF);
        // c: clock path 0.4 ns both edges, data path 0.2 ns rise only.
        limits.clock_slew_limits.insert("c".into(), [[Some(0.4e-9), Some(0.4e-9)], [Some(0.2e-9), None]]);
        assert_eq!(clock_domains(&s, q1), vec![0]);
        assert_eq!((lim(&limits, q1, RISE), lim(&limits, q1, FALL)), (0.2e-9, INF));
        assert!(g.ideal_clock.contains(&ck1) && g.ideal_clock.contains(&cb));
        assert_eq!(lim(&limits, ck1, FALL), 0.4e-9, "an ideal clock pin takes the clock-path limit");
        assert_eq!(lim(&limits, cb, RISE), 0.4e-9);
        // c2 (data path 0.15 ns) reaches f1/D through the input delay on it, not f1/Q.
        limits.clock_slew_limits.insert("c2".into(), [[None, None], [Some(0.15e-9), Some(0.15e-9)]]);
        assert_eq!(clock_domains(&s, d1), vec![0, 1]);
        assert_eq!((lim(&limits, d1, RISE), lim(&limits, d1, FALL)), (0.15e-9, 0.15e-9));
        assert_eq!(lim(&limits, q1, FALL), INF);
        assert_eq!(clock_slew_limit_both(&limits, &s, q1, false), 0.2e-9);
    }

    /// Rule (`Sta::checkSlew(pin, scenes, max, check_clks)`, `CheckSlews::findLimit`; asked with
    /// `check_clks` by `Resizer::checkLoadSlews` when a clock limit exists): with the pin's clocks,
    /// a data-path limit tighter than the port's (here the design's) is the limit checked; without
    /// them only the port's is; an ideal clock pin is not checked at all.
    #[test]
    fn the_slew_check_with_clocks_takes_a_tighter_clock_limit() {
        use crate::timed_fixture as fx;
        let libs = vec![fx::library()];
        let (netlist, sdc) = (fx::netlist(), fx::sdc());
        let gs = [fx::graph(&libs, &netlist, &sdc)];
        let ss = [fx::search(&gs[0], &sdc)];
        let g = &gs[0];
        let sc = Scenes::new(&gs);
        let mut limits = Limits { design_max_transition: Some(1e-9), ..Default::default() };
        limits.clock_slew_limits.insert("c".into(), [[Some(0.01e-9), Some(0.01e-9)], [Some(0.2e-9), Some(0.2e-9)]]);
        let d2 = fx::vertex(g, "f2/D", false);
        let with = check_slew_clks(&sc, d2, &limits, &g.ideal_clock, Some(&ss)).unwrap();
        assert_eq!(with.limit, 0.2e-9);
        assert_eq!(with.slack, 0.2e-9 - g.slew[d2][with.rf][MAX]);
        assert_eq!(check_slew_clks(&sc, d2, &limits, &g.ideal_clock, None).unwrap().limit, 1e-9);
        assert_eq!(check_slew(&sc, d2, &limits, &g.ideal_clock).unwrap().limit, 1e-9);
        let ck2 = fx::vertex(g, "f2/CLK", false);
        assert!(check_slew_clks(&sc, ck2, &limits, &g.ideal_clock, Some(&ss)).is_none(), "an ideal clock pin is not checked");
    }

    /// Rules (`RepairDesign::repairDesign`: `checkSlewsPreamble` and `findAllArrivals` once at its
    /// start, then delays only; `Resizer::clockSlewLimit` reads `Search::clockDomains`): the
    /// snapshot answers each pin as the live search does — the clock-path limit on an ideal
    /// clock pin, the data-path limit elsewhere — and a pin made after the search (a repeater's)
    /// has no domain, hence no clock limit. `checkSlew` with clocks (`repair_check_slew`) and
    /// `maxInputSlew(pin)` (the forward pass's `load_limit`) take it when tighter.
    #[test]
    fn repair_design_reads_the_clock_domains_its_start_found() {
        use crate::timed_fixture as fx;
        let libs = vec![fx::library()];
        let (netlist, sdc) = (fx::netlist(), fx::sdc());
        let gs = [fx::graph(&libs, &netlist, &sdc)];
        let s = fx::search(&gs[0], &sdc);
        let g = &gs[0];
        let mut limits = Limits { design_max_transition: Some(1e-9), ..Default::default() };
        limits.clock_slew_limits.insert("c".into(), [[Some(0.01e-9), Some(0.01e-9)], [Some(0.2e-9), Some(0.2e-9)]]);
        let pc = PinClockDomains::from_search(g, &s);
        for v in 0..g.vertices.len() {
            let ideal = g.ideal_clock.contains(&v);
            assert_eq!(pc.clock_slew_limit_both(&limits, &g.vname(v), ideal), clock_slew_limit_both(&limits, &s, v, ideal), "{}", g.vname(v));
        }
        let ck2 = fx::vertex(g, "f2/CLK", false);
        assert_eq!(pc.clock_slew_limit_both(&limits, "f2/CLK", g.ideal_clock.contains(&ck2)), 0.01e-9);
        assert_eq!(pc.clock_slew_limit_both(&limits, "rebuffer9/A", false), INF);
        let sc = Scenes::new(&gs);
        let d2 = fx::vertex(g, "f2/D", false);
        let (_, limit, _, _) = repair_check_slew(&sc, d2, &limits, &g.ideal_clock, 0.0, Some(&pc));
        assert_eq!(limit, 0.2e-9);
        let (_, limit, _, _) = repair_check_slew(&sc, d2, &limits, &g.ideal_clock, 0.0, None);
        assert_eq!(limit, 1e-9);
        let without = load_limit(&sc, 0, d2, &limits, None).expect("a liberty load").1;
        let with = load_limit(&sc, 0, d2, &limits, Some(&pc)).expect("a liberty load").1;
        assert_eq!(with, without.min(0.2e-9));
        assert!(with < without, "the fixture's port limit is looser than the clock's");
    }
}
