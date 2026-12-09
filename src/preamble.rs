// SPDX-License-Identifier: Apache-2.0
//! The resizer's preamble, in the reference's order (`Resizer::resizePreamble`): what the repair
//! reads about the LIBRARY before it looks at any net.
//!
//! Implemented here: `findBuffers` (the pruned buffer list and the weakest buffer),
//! `findTargetLoads` (the target slews and every cell's target load) and `computeSlewShapeFactor`.
//! One corner, and no liberty `k_` scale factors (the caller refuses both), so a model's value is
//! its table's. Each function below is one statement of the preamble and carries its
//! rules at the site.

use std::collections::BTreeMap;

use vyges_sta::liberty::{Cell, Library, Model, FALL, MAX, RISE};
use vyges_sta::table::GateModel;

use crate::order::std_sort_by;
use crate::Stop;

/// The libraries in the order they were read. The first is the default library; a cell's LINK
/// cell is the first library's cell of that name.
#[derive(Debug, Default)]
pub struct Libs {
    pub libs: Vec<Library>,
    /// The corners (`define_corners`), in order; none defined is one scene, `default`.
    pub scenes: Vec<String>,
    /// With corners: each scene's libraries (a `read_liberty -corner`'s, in read order) — the
    /// libraries its `sceneCell` / `scenePort` come from. Empty with one scene: it is `libs`.
    pub scene_libs: Vec<Vec<Library>>,
    /// With corners: the corner of the first library read (`read_liberty -corner`), the LINK
    /// library's — not always the first corner (`define_corners fast slow` read slow first).
    pub link_scene: Option<usize>,
    /// Each library's filename as `read_liberty` was given it (parallel to `libs`):
    /// `define_scene -liberty` names a library by its name or by this filename.
    pub lib_files: Vec<String>,
    /// `cmdScene()`: the scene a command with no scene argument works in. `define_scene` makes the
    /// new scene the command scene; `set_scene` picks one.
    pub cmd_scene: usize,
    /// Whether the scenes came from `define_scene` (after the reads) rather than `define_corners`.
    pub scenes_defined: bool,
}

impl Libs {
    /// The number of scenes (at least one).
    pub fn scene_count(&self) -> usize {
        self.scene_libs.len().max(1)
    }

    /// A scene's name as the reference prints it.
    pub fn scene_name(&self, k: usize) -> &str {
        self.scenes.get(k).map_or("default", |s| s.as_str())
    }

    /// The libraries a scene's timer reads (its cells are the scene cells).
    pub fn scene_slice(&self, k: usize) -> &[Library] {
        if self.scene_libs.is_empty() {
            &self.libs
        } else {
            &self.scene_libs[k]
        }
    }

    /// `LibertyCell::sceneCell(scene)`: the scene's cell of that name, else the link cell.
    pub fn scene_cell(&self, k: usize, name: &str) -> Option<&Cell> {
        self.scene_slice(k).iter().find_map(|l| l.cells.get(name)).or_else(|| self.link_cell(name))
    }

    /// The scene's library holding a cell, else the link cell's library.
    pub fn scene_library(&self, k: usize, name: &str) -> Option<&Library> {
        self.scene_slice(k).iter().find(|l| l.cells.contains_key(name)).or_else(|| self.link_library(name))
    }

    /// The library of a link cell.
    pub fn link_library(&self, name: &str) -> Option<&Library> {
        self.libs.iter().find(|l| l.cells.contains_key(name))
    }

    /// `network_->defaultLibertyLibrary()`: the first library read.
    pub fn default_library(&self) -> Option<&Library> {
        self.libs.first()
    }

    /// `network_->findLibertyCell(name)`: the first library that has the name.
    pub fn link_cell(&self, name: &str) -> Option<&Cell> {
        self.libs.iter().find_map(|l| l.cells.get(name))
    }

    /// `isLinkCell(cell)`: the cell of library `lib` named `name` is the link cell.
    pub fn is_link_cell(&self, lib: usize, name: &str) -> bool {
        self.libs.iter().position(|l| l.cells.contains_key(name)) == Some(lib)
    }

    /// `define_scene name -liberty files` (OpenSTA at the f11b4276 pin, `Sta::makeScene` and
    /// `Sta::updateSceneLiberty`). The first defined scene replaces the single `default` scene
    /// (`scenes_.size() == 1 && findScene("default")` deletes it); each later one is appended. Each
    /// entry of `files` binds the library of that NAME (`findLiberty`), else the one read under
    /// that FILENAME (`findLibertyFilename`), else warns STA-1555 and binds nothing. The new scene
    /// becomes the command scene. Returns the warnings, in order.
    ///
    /// Refused, not modelled: a scene name defined twice, a library name two libraries share (the
    /// name map's winner), and the link (first-read) library bound to no scene.
    pub fn define_scene(&mut self, name: &str, files: &[String]) -> Result<Vec<String>, String> {
        if self.scenes.iter().any(|s| s == name) {
            return Err(format!("define_scene {name}: a scene defined twice is not modelled"));
        }
        let mut warnings = Vec::new();
        let mut bound = Vec::new();
        for f in files {
            let by_name: Vec<usize> = (0..self.libs.len()).filter(|&i| self.libs[i].name == *f).collect();
            if by_name.len() > 1 {
                return Err(format!("define_scene {name}: library name {f} is shared by {} libraries (not modelled)", by_name.len()));
            }
            let at = by_name.first().copied().or_else(|| self.lib_files.iter().position(|x| x == f));
            match at {
                Some(i) => bound.push(i),
                None => warnings.push(format!("STA-1555 liberty name/filename {f} not found.")),
            }
        }
        if !self.scenes_defined {
            self.scenes.clear();
            self.scene_libs.clear();
            self.scenes_defined = true;
        }
        self.scenes.push(name.to_string());
        self.scene_libs.push(bound.iter().map(|&i| self.libs[i].clone()).collect());
        self.cmd_scene = self.scenes.len() - 1;
        if !bound.is_empty() && bound.contains(&0) && self.link_scene.is_none() {
            self.link_scene = Some(self.scenes.len() - 1);
        }
        Ok(warnings)
    }

    /// The scenes are complete (the first command that times): with `define_scene` scenes, the
    /// link library must be in one of them — its scene is the link scene.
    pub fn check_defined_scenes(&self) -> Result<(), String> {
        if self.scenes_defined && self.link_scene.is_none() {
            return Err("the first liberty library read is bound to no scene: not modelled".into());
        }
        Ok(())
    }

    /// `set_scene name` (`set_cmd_scene`); an unknown name is STA-0578.
    pub fn set_scene(&mut self, name: &str) -> Result<(), String> {
        let k = if self.scenes.is_empty() && name == "default" { Some(0) } else { self.scenes.iter().position(|s| s == name) };
        self.cmd_scene = k.ok_or_else(|| format!("STA-0578 {name} is not the name of a scene."))?;
        Ok(())
    }

    /// Each scene's libraries put in the order of the link scene's libraries they correspond to,
    /// ONLY when they are a permutation of whole library files: every one corresponds to exactly
    /// one link library (the same cells, each with the same pins), and no cell name is in two of
    /// the scene's libraries. Otherwise the scene is left as read (its graph is then built on its
    /// own) and the reason is returned.
    ///
    /// Rule (`LibertyLibrary::makeSceneMap`): a scene finds its cell for a link cell by NAME among
    /// its libraries, so with unique names the order its libraries were read in is not observable.
    /// With a name in two libraries it IS (one definition wins by read order), so that is refused.
    /// Our scene graphs share the link graph's vertices, which name a cell's library by its
    /// POSITION ([`vyges_sta::scenes::scene_views`]). Witness: CoralNPU's ASAP7 `bc` corner reads
    /// SIMPLE before SEQ, `wc` (the link) and `tc` SEQ first.
    pub fn align_scene_order(&mut self) -> Vec<String> {
        let mut why = Vec::new();
        let Some(link) = self.link_scene.filter(|&k| k < self.scene_libs.len()) else { return why };
        let same = |a: &Library, b: &Library| {
            a.cells.len() == b.cells.len()
                && a.cells.iter().all(|(n, c)| b.cells.get(n).is_some_and(|d| c.ports.len() == d.ports.len() && c.ports.iter().all(|p| d.port(&p.name).is_some())))
        };
        let n = self.scene_libs[link].len();
        for k in 0..self.scene_libs.len() {
            if k == link {
                continue;
            }
            if self.scene_libs[k].len() != n {
                why.push(format!("scene {k}: {} libraries, the link {n}", self.scene_libs[k].len()));
                continue;
            }
            let at: Option<Vec<usize>> = self.scene_libs[k].iter().map(|l| self.scene_libs[link].iter().position(|x| same(l, x))).collect();
            let Some(at) = at else {
                why.push(format!("scene {k}: a library matching no link library (by its cells and their pins)"));
                continue;
            };
            let mut sorted = at.clone();
            sorted.sort_unstable();
            if sorted.iter().enumerate().any(|(i, &p)| i != p) {
                why.push(format!("scene {k}: its libraries are not a permutation of the link's"));
                continue;
            }
            if at.iter().enumerate().all(|(i, &p)| i == p) {
                continue;
            }
            let mut names = std::collections::HashSet::new();
            if let Some(d) = self.scene_libs[k].iter().flat_map(|l| l.cells.keys()).find(|c| !names.insert(c.as_str())) {
                why.push(format!("scene {k}: {d} is in two of its libraries (read order observable)"));
                continue;
            }
            let mut libs: Vec<(usize, Library)> = at.into_iter().zip(std::mem::take(&mut self.scene_libs[k])).collect();
            libs.sort_by_key(|(p, _)| *p);
            self.scene_libs[k] = libs.into_iter().map(|(_, l)| l).collect();
        }
        why
    }
}

/// What the preamble reads about a cell's LEF master.
#[derive(Debug, Clone, PartialEq)]
pub struct Master {
    pub site: String,
    /// `dbMaster::getArea()` (width × height, DBU²) and `isCore()`.
    pub area: i64,
    /// `dbMaster::getWidth()` / `getHeight()` (DBU): `RecoverPower::meetsSizeCriteria`.
    pub width: u32,
    pub height: u32,
    pub is_core: bool,
    /// `isLogicStdCell`'s test: the master's type is CORE exactly (not a CORE subtype).
    pub logic_std: bool,
    /// Names of the IMPLANT layers among the master's obstructions (`cellVTType`'s input).
    pub implant_obs: Vec<String>,
}

/// The output of `findBuffers`.
#[derive(Debug, Clone, PartialEq)]
pub struct Buffers {
    /// `buffer_cells_`, in the reference's order.
    pub cells: Vec<String>,
    /// `buffer_lowest_drive_`: the LAST of `cells`.
    pub lowest: String,
    /// `port_buffer_` (upstream bb952a4dfb3): what `selectBufferCell` gives buffer_ports with no
    /// `-buffer_cell` — of the weakest drive-strength bucket of the footprint/VT-filtered list,
    /// the buffer with the least output intrinsic delay.
    pub port_buffer: String,
    /// `lib_data_->sorted_vt_categories.size()`: the VT categories the buffer list holds, which
    /// `getVTEquivCells` reads (fewer than two: no VT equivalents).
    pub vt_category_count: usize,
}

/// `bufferDriveResistance`: the buffer output port's drive resistance.
pub fn buffer_drive_resistance(cell: &Cell) -> f32 {
    cell.buffer_ports().map_or(0.0, |(_, out)| cell.drive_resistance(&out.name))
}

/// `LibertyPort::capacitance()`: the largest of the port's rise/fall min/max capacitances.
fn port_capacitance_max(c: &[[f32; 2]; 2]) -> f32 {
    c.iter().flatten().copied().fold(-1e30, crate::rebuffer::std_max)
}

/// The resizer's clock-buffer pattern — `setClockBufferString` / `setClockBufferFootprint`
/// (`set_cts_config -clock_buffer_string / -clock_buffer_footprint`); setting one clears the other.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub enum ClockPattern {
    /// Neither set (or set to ""): the name test for `CLKBUF`.
    #[default]
    Default,
    String(String),
    Footprint(String),
}

impl ClockPattern {
    /// The pattern a session holds from its string / footprint settings (an empty one is unset).
    pub fn from_settings(string: Option<&str>, footprint: Option<&str>) -> ClockPattern {
        match (string, footprint) {
            (Some(s), _) if !s.is_empty() => ClockPattern::String(s.to_string()),
            (_, Some(f)) if !f.is_empty() => ClockPattern::Footprint(f.to_string()),
            _ => ClockPattern::Default,
        }
    }
}

/// `containsIgnoreCase`: `std::tolower` per byte (ASCII), and an empty pattern matches nothing.
fn contains_ignore_case(s: &str, sub: &str) -> bool {
    !sub.is_empty() && s.to_ascii_lowercase().contains(&sub.to_ascii_lowercase())
}

/// `Resizer::getBufferUse` == CLOCK: a cell with `is_clock_cell`; otherwise, by the pattern in
/// force — the clock-buffer string in the cell NAME, else the footprint in the cell FOOTPRINT,
/// else `CLKBUF` in the name — each case-insensitive.
pub fn is_clock_buffer_with(cell: &Cell, pattern: &ClockPattern) -> bool {
    if cell.is_clock_cell {
        return true;
    }
    match pattern {
        ClockPattern::String(s) => contains_ignore_case(&cell.name, s),
        ClockPattern::Footprint(f) => contains_ignore_case(&cell.footprint, f),
        ClockPattern::Default => contains_ignore_case(&cell.name, "CLKBUF"),
    }
}

/// `Resizer::getBufferList` then `Resizer::findBuffers` (buffer pruning on, clock buffers
/// excluded — the defaults).
///
/// Rules, in order:
/// - libraries in read order; each library's `buffers()` — its cells in NAME order that are not
///   liberty `dont_use` and are buffers;
/// - kept: not a clock buffer, not in `dont_use`, not always-on / isolation / level shifter, the
///   link cell, and a LEF master exists;
/// - sorted by VT category, then by output drive resistance (`std::sort`);
/// - the footprint: when more than one appears, the first in name order whose share of the list
///   is above one half; only buffers with it are kept (all, when none is picked);
/// - five buckets of consecutive buffers (the first `n mod 5` one larger); each sorted by drive
///   resistance × input capacitance, and with one dominant site its first two taken;
/// - the weakest buffer is the last one taken;
/// - the port buffer (upstream bb952a4dfb3): the last `max(1, n / 5)` buffers of the filtered list
///   (the weakest drives — it is in ascending drive resistance), the first with the strictly least
///   `LibertyPort::intrinsicDelay` of its output.
///
/// - with buffers on more than one site: the two sites with the largest shares, and from each
///   bucket the first buffer (by R·Cin) on each of them, in site order — one per site, not two.
///
/// Refused rather than modelled (no corpus witness): a buffer master with IMPLANT obstructions
/// (the VT categories are numbered in the order masters are first asked about), and two sites
/// with equal shares (ordered by the reference's site pointers).
/// `VTCategory`: the index of the master's set of IMPLANT obstruction layers (0 with none) and its
/// composite name. Ordered by index, then name (`operator<`).
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord)]
pub struct VtCategory {
    pub index: u32,
    pub name: String,
}

/// `mergeVTLayerNames`: position by position, a character both names share, or the one only the
/// longer has; differing characters drop out. No overlap at all: the two concatenated.
fn merge_vt_layer_names(new_name: &str, curr_name: &str) -> String {
    let (a, b) = (new_name.as_bytes(), curr_name.as_bytes());
    let mut merged = Vec::new();
    for i in 0..a.len().max(b.len()) {
        match (a.get(i), b.get(i)) {
            (Some(c1), Some(c2)) if c1 == c2 => merged.push(*c1),
            (None, Some(c2)) => merged.push(*c2),
            (Some(c1), None) => merged.push(*c1),
            _ => {}
        }
    }
    if merged.is_empty() {
        return format!("{new_name}{curr_name}");
    }
    String::from_utf8_lossy(&merged).into_owned()
}

/// `compressVTLayerName`: every "VT" removed, then one trailing underscore.
fn compress_vt_layer_name(name: &mut String) {
    while let Some(pos) = name.find("VT") {
        name.replace_range(pos..pos + 2, "");
    }
    if name.ends_with('_') {
        name.pop();
    }
}

/// `Resizer::cellVTType`: the master's IMPLANT obstruction layers, each once, sorted; none → 0
/// "-". Each distinct set is numbered in the order it is FIRST asked about (`vt_hash_map_.size()
/// + 1`) — `seen` holds the sets in that order, so the caller's call order is the numbering. The
/// name folds the sorted layer names with [`merge_vt_layer_names`], then compresses it.
/// `VTCategory::kUnclassifiedVtIndex`: a master without IMPLANT obstructions has no identified VT.
pub const UNCLASSIFIED_VT_INDEX: u32 = 0;

/// `findBuffers`' VT filter (OpenROAD #12236 at the b6cfa691 pin): with several identified VTs the
/// second most leaky; with one there is nothing to choose and no filter (it would drop the buffers
/// without an implant layer in a mixed library). Before: the only one.
pub fn best_buffer_vt(sorted_vt: &[VtCategory]) -> Option<u32> {
    match sorted_vt.len() {
        0 | 1 => None,
        n => Some(sorted_vt[n - 2].index),
    }
}

/// `RepairHold::filterHoldBuffers`' VT (OpenROAD #12236): the least leaky, only with several
/// identified VTs.
pub fn best_hold_vt(sorted_vt: &[VtCategory]) -> Option<u32> {
    (sorted_vt.len() > 1).then(|| sorted_vt[0].index)
}

pub fn vt_category(implant_obs: &[String], seen: &mut Vec<Vec<String>>) -> VtCategory {
    let mut layers: Vec<String> = Vec::new();
    for l in implant_obs {
        if !layers.contains(l) {
            layers.push(l.clone());
        }
    }
    layers.sort();
    if layers.is_empty() {
        return VtCategory { index: 0, name: "-".into() };
    }
    let index = match seen.iter().position(|s| *s == layers) {
        Some(k) => k + 1,
        None => {
            seen.push(layers.clone());
            seen.len()
        }
    };
    let mut name = String::new();
    for l in &layers {
        name = merge_vt_layer_names(&name, l);
    }
    compress_vt_layer_name(&mut name);
    VtCategory { index: index as u32, name }
}

/// `Resizer::getBufferList`: the buffer list and what it tallies (`lib_data_`).
pub struct BufferList<'l> {
    /// Sorted by VT category, then output drive resistance (libc++ `std::sort`).
    pub cells: Vec<&'l Cell>,
    /// Each listed cell's VT category, by name.
    pub vt: BTreeMap<String, VtCategory>,
    /// `sorted_vt_categories`: the categories the list holds (`vt_leakage_by_category`, a map in
    /// category order), sorted by average leakage, least leaky first (libc++ `std::sort`).
    pub sorted_vt: Vec<VtCategory>,
    /// `vt_category_count_with_dont_use` (OpenROAD #12236): the identified VT categories among
    /// all the buffers, dont_use ones included.
    pub vt_count_with_dont_use: usize,
    /// `cells_by_site` / `cells_by_footprint`, by name.
    pub by_site: BTreeMap<String, usize>,
    pub by_footprint: BTreeMap<String, usize>,
}

/// `Resizer::getBufferList`: libraries in read order; each library's `buffers()` — its cells in
/// NAME order that are not liberty `dont_use` and are buffers; a clock buffer skipped when
/// `exclude_clock_buffers` (setup) and kept otherwise (`repairHold`); kept: not in `dont_use`,
/// not always-on / isolation / level shifter, the link cell, with a LEF master. Sorted by VT
/// category ([`vt_category`], numbered in this loop's order — the first to ask, as in the
/// reference's `repair_timing`) then drive resistance, in libc++'s order for ties.
pub fn get_buffer_list<'l>(libs: &'l Libs, masters: &BTreeMap<String, Master>, dont_use: &std::collections::BTreeSet<String>, exclude_clock_buffers: bool) -> Result<BufferList<'l>, Stop> {
    get_buffer_list_with(libs, masters, dont_use, exclude_clock_buffers, &ClockPattern::Default)
}

/// [`get_buffer_list`] with the session's clock-buffer pattern (which buffers count as clock buffers).
pub fn get_buffer_list_with<'l>(libs: &'l Libs, masters: &BTreeMap<String, Master>, dont_use: &std::collections::BTreeSet<String>, exclude_clock_buffers: bool, pattern: &ClockPattern) -> Result<BufferList<'l>, Stop> {
    let mut list: Vec<&Cell> = Vec::new();
    let mut by_site: BTreeMap<String, usize> = BTreeMap::new();
    let mut by_footprint: BTreeMap<String, usize> = BTreeMap::new();
    let mut vt: BTreeMap<String, VtCategory> = BTreeMap::new();
    let mut seen: Vec<Vec<String>> = Vec::new();
    // `VTLeakageStats`: the cell count, and the leakage summed in `float` (a cell with none counts).
    let mut leakage: BTreeMap<VtCategory, (u32, f32)> = BTreeMap::new();
    let mut with_dont_use: std::collections::BTreeSet<VtCategory> = Default::default();
    for (li, lib) in libs.libs.iter().enumerate() {
        for cell in lib.cells.values().filter(|c| c.is_buffer()) {
            if exclude_clock_buffers && is_clock_buffer_with(cell, pattern) {
                continue;
            }
            if cell.always_on || cell.is_isolation_cell || cell.is_level_shifter || !libs.is_link_cell(li, &cell.name) {
                continue;
            }
            let Some(master) = masters.get(&cell.name) else { continue };
            // OpenROAD #12236: the VT category is read before the dont_use test (so a dont_use
            // buffer numbers its implant set too); an identified one counts with the dont_use VTs.
            let category = vt_category(&master.implant_obs, &mut seen);
            if category.index != UNCLASSIFIED_VT_INDEX {
                with_dont_use.insert(category.clone());
            }
            if cell.dont_use || dont_use.contains(&cell.name) {
                continue;
            }
            *by_site.entry(master.site.clone()).or_default() += 1;
            if !cell.footprint.is_empty() {
                *by_footprint.entry(cell.footprint.clone()).or_default() += 1;
            }
            // a buffer without an identified VT forms no VT category
            if category.index != UNCLASSIFIED_VT_INDEX {
                let stats = leakage.entry(category.clone()).or_default();
                stats.0 += 1;
                if let Some(l) = crate::sizing::cell_leakage(cell) {
                    stats.1 += l;
                }
            }
            vt.insert(cell.name.clone(), category);
            list.push(cell);
        }
    }
    crate::order::libcxx_sort_by(&mut list, |a, b| {
        let (va, vb) = (&vt[&a.name], &vt[&b.name]);
        if va != vb {
            return va < vb;
        }
        buffer_drive_resistance(a) < buffer_drive_resistance(b)
    });
    let average = |c: &VtCategory| {
        let (count, total) = leakage[c];
        if count > 0 {
            total / count as f32
        } else {
            0.0
        }
    };
    let mut sorted_vt: Vec<VtCategory> = leakage.keys().cloned().collect();
    crate::order::libcxx_sort_by(&mut sorted_vt, |a, b| average(a) < average(b));
    Ok(BufferList { cells: list, vt, sorted_vt, vt_count_with_dont_use: with_dont_use.len(), by_site, by_footprint })
}

pub fn find_buffers(libs: &Libs, masters: &BTreeMap<String, Master>, dont_use: &std::collections::BTreeSet<String>, exclude_clock_buffers: bool) -> Result<Buffers, Stop> {
    find_buffers_with(libs, masters, dont_use, exclude_clock_buffers, &ClockPattern::Default)
}

/// [`find_buffers`] with the session's clock-buffer pattern.
pub fn find_buffers_with(libs: &Libs, masters: &BTreeMap<String, Master>, dont_use: &std::collections::BTreeSet<String>, exclude_clock_buffers: bool, pattern: &ClockPattern) -> Result<Buffers, Stop> {
    let BufferList { cells: list, by_site, by_footprint, sorted_vt, vt, .. } = get_buffer_list_with(libs, masters, dont_use, exclude_clock_buffers, pattern)?;
    let vt_category_count = sorted_vt.len();
    // "Pick the second most leaky VT for multiple VTs"; the only one with one.
    let best_vt = best_buffer_vt(&sorted_vt);

    // findBuffers: the footprint.
    let mut best_footprint: Option<&str> = None;
    if by_footprint.len() > 1 {
        for (fp, &count) in by_footprint.iter().map(|(f, c)| (f.as_str(), c)) {
            let ratio = count as f32 / list.len() as f32;
            if f64::from(ratio) > 0.5 {
                best_footprint = Some(fp);
                break;
            }
        }
    }
    // The two dominant sites: by their share of the buffer list, largest first. The counts are
    // kept in a map keyed by the site's pointer, so a tie would be ordered by pointer: refused.
    let mut sites: Vec<(&str, usize)> = by_site.iter().map(|(s, c)| (s.as_str(), *c)).collect();
    sites.sort_by_key(|s| std::cmp::Reverse(s.1));
    if sites.len() > 1 && sites.windows(2).take(2).any(|w| w[0].1 == w[1].1) {
        return Err(Stop::refused("RSZ-SITES", format!("buffer sites with equal shares ({}): their order is the reference's pointer order, not modelled", sites.iter().map(|(s, c)| format!("{s}:{c}")).collect::<Vec<_>>().join(" "))));
    }
    let best_sites: Vec<&str> = sites.iter().take(2).map(|(s, _)| *s).collect();
    let kept: Vec<&Cell> = list.into_iter().filter(|c| best_footprint.is_none_or(|fp| c.footprint == fp) && best_vt.is_none_or(|i| vt[&c.name].index == i)).collect();

    // Five buckets, two buffers each by R·Cin.
    const BUCKETS: usize = 5;
    let (n, size) = (kept.len(), kept.len() / BUCKETS);
    let remainder = n % BUCKETS;
    let mut cells = Vec::new();
    for bucket in 0..BUCKETS {
        let start = bucket * size + bucket.min(remainder);
        let end = start + size + usize::from(bucket < remainder);
        let mut members: Vec<(&Cell, f32)> = (start..end.min(n))
            .map(|i| {
                let c = kept[i];
                let cin = c.buffer_ports().map_or(0.0, |(input, _)| port_capacitance_max(&input.capacitance));
                (c, buffer_drive_resistance(c) * cin)
            })
            .collect();
        std_sort_by(&mut members, |a, b| a.1.partial_cmp(&b.1).expect("R·C is a number"))
            .map_err(|t| Stop::refused("RSZ-ORDER", format!("a bucket of {} buffers with equal R·C", t.len)))?;
        if best_sites.len() == 1 {
            cells.extend(members.iter().take(2).map(|(c, _)| c.name.clone()));
        } else {
            // One per dominant site, in site order: the bucket's first buffer on that site.
            for site in &best_sites {
                if let Some((c, _)) = members.iter().find(|(c, _)| masters.get(&c.name).is_some_and(|m| m.site == *site)) {
                    cells.push(c.name.clone());
                }
            }
        }
    }
    let lowest = cells.last().cloned().ok_or_else(|| Stop::error("RSZ-0022", "no buffers found.".into()))?;
    let port_buffer = port_buffer(&kept, size);
    Ok(Buffers { cells, lowest, port_buffer, vt_category_count })
}

/// `findBuffers`' `port_buffer_`: over the weakest bucket (the last `max(1, bucket_size)` of the
/// filtered list), the first buffer whose output's intrinsic delay is strictly the least.
fn port_buffer(kept: &[&Cell], bucket_size: usize) -> String {
    let start = kept.len() - bucket_size.max(1);
    let delay = |c: &Cell| c.buffer_ports().map_or(0.0, |(_, out)| crate::rebuffer::intrinsic_delay(c, &out.name));
    let mut best = kept[start];
    let mut lowest = delay(best);
    for &c in &kept[start + 1..] {
        let d = delay(c);
        if d < lowest {
            best = c;
            lowest = d;
        }
    }
    best.name.clone()
}

/// `tgt_slew_load_cap_factor`: the target slew is a buffer's at ten times its input cap.
pub const TGT_SLEW_LOAD_CAP_FACTOR: f32 = 10.0;

/// `Resizer::findBufferTargetSlews` for one corner: `tgt_slews_[rise, fall]`.
///
/// Rules: every buffer's arcs from its input to its output, in arc-set then arc order; each gate
/// arc's slew at a load of `input cap (from transition, max) × 10`, the input slew 0 for a first
/// look-up and that look-up's slew for the second; summed per OUTPUT transition, averaged by a
/// float division by the count — per scene, over its scene buffers; the target slews and the
/// target-slew corner are the scene with the LARGEST rise slew (strictly: a later equal one does not
/// replace it). Returns the slews and that scene.
pub fn find_buffer_target_slews(libs: &Libs, buffers: &[String]) -> ([f32; 2], usize) {
    let mut tgt = [0.0f32; 2];
    let mut tgt_scene = 0;
    for k in 0..libs.scene_count() {
        let (slews, counts) = buffer_target_slew_sums(libs, buffers, k);
        let rise = slews[RISE] / counts[RISE] as f32;
        let fall = slews[FALL] / counts[FALL] as f32;
        if rise > tgt[RISE] {
            tgt = [rise, fall];
            tgt_scene = k;
        }
    }
    (tgt, tgt_scene)
}

/// `findBufferTargetSlews(buffer, pvt, slews, counts)` over `buffers` at one scene (each its
/// scene cell): the per-output-transition sums and counts, not yet divided.
pub fn buffer_target_slew_sums(libs: &Libs, buffers: &[String], k: usize) -> ([f32; 2], [i32; 2]) {
    let mut slews = [0.0f32; 2];
    let mut counts = [0i32; 2];
    for name in buffers {
        let Some(cell) = libs.scene_cell(k, name) else { continue };
        let Some((input, output)) = cell.buffer_ports() else { continue };
        for set in cell.arc_sets.iter().filter(|s| s.from == input.name && s.to == output.name) {
            for arc in &set.arcs {
                if let Model::Gate(model) = &arc.model {
                    let load_cap = input.capacitance(arc.from_rf, MAX) * TGT_SLEW_LOAD_CAP_FACTOR;
                    let (_, slew) = model.gate_delay(0.0, load_cap);
                    let (_, slew) = model.gate_delay(slew, load_cap);
                    slews[arc.to_rf] += slew;
                    counts[arc.to_rf] += 1;
                }
            }
        }
    }
    (slews, counts)
}

/// `Resizer::findTargetLoad(cell, arc, in_slew, out_slew)`: the load at which the arc's output
/// slew reaches `out_slew`, by bisection.
///
/// Rules: bounds 0 and 1 pF in double; the slew difference is a FLOAT (`gateSlewDiff` takes the
/// load as float and returns a slew); 0 when the slew at no load is already above the target;
/// the upper bound doubles while still below it; stop when the bounds are within 1 % of the
/// larger; the LOWER bound is the answer, narrowed to float.
pub fn find_target_load_arc(model: &GateModel, in_slew: f32, out_slew: f32) -> f32 {
    let diff = |load_cap: f64| -> f64 {
        let (_, slew) = model.gate_delay(in_slew, load_cap as f32);
        f64::from(slew - out_slew)
    };
    let (mut cap1, mut cap2) = (0.0f64, 1.0e-12f64);
    let tol = 0.01f64;
    if diff(cap1) > 0.0 {
        return 0.0;
    }
    let mut diff2 = diff(cap2);
    while (cap1 - cap2).abs() > cap1.max(cap2) * tol {
        if diff2 < 0.0 {
            cap1 = cap2;
            cap2 *= 2.0;
            diff2 = diff(cap2);
        } else {
            let cap3 = (cap1 + cap2) / 2.0;
            let diff3 = diff(cap3);
            if diff3 < 0.0 {
                cap1 = cap3;
            } else {
                cap2 = cap3;
                diff2 = diff3;
            }
        }
    }
    cap1 as f32
}

/// `Resizer::findTargetLoad(cell)`: the mean, over every arc of every non-check arc set (tristate
/// and clock-tree-path sets carry no arcs here), of that arc's target load for the target slew of
/// its input and of its output transition — summed in float, divided by the count. A non-gate arc
/// adds 0 and still counts.
pub fn find_target_load(cell: &Cell, tgt_slews: [f32; 2]) -> f32 {
    let mut sum = 0.0f32;
    let mut count = 0i32;
    for set in cell.arc_sets.iter().filter(|s| !s.role.is_timing_check()) {
        for arc in &set.arcs {
            sum += match &arc.model {
                Model::Gate(m) => find_target_load_arc(m, tgt_slews[arc.from_rf], tgt_slews[arc.to_rf]),
                Model::Check(_) => 0.0,
            };
            count += 1;
        }
    }
    if count > 0 {
        sum / count as f32
    } else {
        0.0
    }
}

/// `Resizer::findTargetLoads`: the target slews and corner, then every LINK cell that is not
/// `dont_use`, in library then name order, the target load of its cell AT the target-slew corner
/// (`sceneCell`), mapped to the link cell.
pub fn find_target_loads(libs: &Libs, buffers: &[String], dont_use: &std::collections::BTreeSet<String>) -> ([f32; 2], usize, BTreeMap<String, f32>) {
    let (tgt, tgt_scene) = find_buffer_target_slews(libs, buffers);
    let mut loads = BTreeMap::new();
    for (li, lib) in libs.libs.iter().enumerate() {
        for cell in lib.cells.values() {
            if libs.is_link_cell(li, &cell.name) && !dont_use.contains(&cell.name) {
                let corner_cell = libs.scene_cell(tgt_scene, &cell.name).unwrap_or(cell);
                loads.insert(cell.name.clone(), find_target_load(corner_cell, tgt));
            }
        }
    }
    (tgt, tgt_scene, loads)
}

/// `Resizer::computeSlewShapeFactor` over the default library: each transition cast as a falling
/// one (a rise's thresholds flipped, `1 − upper`, `1 − lower`), the RC crossing times
/// `−ln(threshold)` (taken in double and narrowed), their difference over the library's slew
/// derate; the largest over rise and fall, then 10 % pessimism. A factor outside [0.1, 10] is
/// RSZ-0101.
pub fn compute_slew_shape_factor(lib: &Library) -> Result<f32, Stop> {
    let mut factor = 0.0f32;
    for rf in [RISE, FALL] {
        let (th_low, th_high) = if rf == RISE {
            (1.0f32 - lib.slew_upper_threshold[rf], 1.0f32 - lib.slew_lower_threshold[rf])
        } else {
            (lib.slew_lower_threshold[rf], lib.slew_upper_threshold[rf])
        };
        let t_high = -(f64::from(th_high).ln()) as f32;
        let t_low = -(f64::from(th_low).ln()) as f32;
        let rf_factor = (t_low - t_high) / lib.slew_derate;
        if !(0.1..=10.0).contains(&rf_factor) {
            let name = if rf == RISE { "rise" } else { "fall" };
            return Err(Stop::error("RSZ-0101", format!("Elmore slew modeling shape factor is out of range: {rf_factor:.3e} for {name}")));
        }
        factor = factor.max(rf_factor);
    }
    const PESSIMISM: f32 = 0.10;
    Ok(factor * (1.0 + PESSIMISM))
}

#[cfg(test)]
mod tests {
    use super::*;
    use vyges_sta::liberty_parse::parse;

    /// Rule (`findBuffers` / `filterHoldBuffers`, OpenROAD #12236): one identified VT filters
    /// nothing; with several, the buffers take the second most leaky, hold buffers the least.
    #[test]
    fn one_identified_vt_filters_nothing() {
        let c = |i: u32| VtCategory { index: i, name: format!("v{i}") };
        assert_eq!(best_buffer_vt(&[c(1)]), None);
        assert_eq!(best_hold_vt(&[c(1)]), None);
        assert_eq!(best_buffer_vt(&[c(1), c(2), c(3)]), Some(2));
        assert_eq!(best_hold_vt(&[c(1), c(2), c(3)]), Some(1));
        assert_eq!(best_buffer_vt(&[]), None);
    }

    fn lib(text: &str) -> Libs {
        Libs { libs: vec![Library::read(&parse(text).unwrap()).unwrap()], ..Default::default() }
    }

    // A buffer whose fall slew at its largest load is `r` ns over 1 pF, input cap `cin` pF.
    fn buf(name: &str, r: f32, cin: f32, extra: &str) -> String {
        format!(
            r#"cell ({name}) {{ {extra} pin (A) {{ direction : input ; capacitance : {cin} ; }}
              pin (Z) {{ direction : output ; function : "A" ;
                timing () {{ related_pin : "A" ; timing_sense : positive_unate ;
                  fall_transition (t) {{ values ("0, {r}", "0, {r}") ; }} }} }} }}"#
        )
    }

    /// `Resizer::getBufferUse`: `is_clock_cell` first; then the clock-buffer STRING in the cell
    /// name, else the FOOTPRINT in the cell footprint, else `CLKBUF` in the name — each
    /// case-insensitive (`containsIgnoreCase`). Witness: cts `clock_buffer_footprint`
    /// (`-clock_buffer_footprint DLY` makes the delay cells clock buffers).
    #[test]
    fn get_buffer_use_follows_the_session_pattern() {
        let l = library(&[
            buf("CLKBUF_X1", 1.0, 0.001, ""),
            buf("dlygate_1", 1.0, 0.001, "cell_footprint : \"DLY\" ;"),
            buf("BUF_X1", 1.0, 0.001, "cell_footprint : \"buf\" ;"),
            buf("CK_X1", 1.0, 0.001, "is_clock_cell : true ;"),
        ]);
        let c = |n: &str| l.libs[0].cells.get(n).unwrap();
        let d = ClockPattern::Default;
        assert!(is_clock_buffer_with(c("CLKBUF_X1"), &d) && !is_clock_buffer_with(c("dlygate_1"), &d));
        let f = ClockPattern::from_settings(None, Some("dly"));
        assert!(is_clock_buffer_with(c("dlygate_1"), &f), "footprint, case-insensitive");
        assert!(!is_clock_buffer_with(c("CLKBUF_X1"), &f), "a pattern replaces the CLKBUF default");
        let st = ClockPattern::from_settings(Some("buf_x"), None);
        assert!(is_clock_buffer_with(c("BUF_X1"), &st) && !is_clock_buffer_with(c("dlygate_1"), &st));
        assert_eq!(ClockPattern::from_settings(Some(""), None), ClockPattern::Default, "an empty string is unset");
        for p in [&d, &f, &st] {
            assert!(is_clock_buffer_with(c("CK_X1"), p), "is_clock_cell wins whatever the pattern");
        }
    }

    fn library(cells: &[String]) -> Libs {
        lib(&format!(
            r#"library (l) {{ time_unit : "1ns" ; capacitive_load_unit (1, pf) ;
              lu_table_template (t) {{ variable_1 : input_net_transition ; variable_2 : total_output_net_capacitance ;
                index_1 ("0, 1") ; index_2 ("0, 1") ; }}
              {} }}"#,
            cells.join("\n")
        ))
    }

    /// One library of buffer B whose slews (both transitions) are `r` ns per pF.
    fn corner_lib(r: f32) -> Library {
        let text = format!(
            r#"library (l) {{ time_unit : "1ns" ; capacitive_load_unit (1, pf) ;
              lu_table_template (t) {{ variable_1 : input_net_transition ; variable_2 : total_output_net_capacitance ; index_1 ("0, 1") ; index_2 ("0, 1") ; }}
              cell (B) {{ pin (A) {{ direction : input ; capacitance : 0.01 ; }} pin (Z) {{ direction : output ; function : "A" ;
                timing () {{ related_pin : "A" ; timing_sense : positive_unate ;
                  rise_transition (t) {{ values ("0, {r}", "0, {r}") ; }} fall_transition (t) {{ values ("0, {r}", "0, {r}") ; }} }} }} }} }}"#
        );
        Library::read(&parse(&text).unwrap()).unwrap()
    }

    // Rule (Resizer::findBufferTargetSlews): per scene, the scene buffers' mean slews; the target
    // slews and corner are the scene with the LARGEST rise slew — strictly, so a later scene with
    // an equal one does not take it.
    #[test]
    fn the_target_slew_corner_is_the_slowest_scene() {
        let scenes = |a: f32, b: f32| Libs { libs: vec![corner_lib(a), corner_lib(b)], scenes: vec!["c0".into(), "c1".into()], scene_libs: vec![vec![corner_lib(a)], vec![corner_lib(b)]], link_scene: Some(0), ..Default::default() };
        let bufs = ["B".to_string()];
        let (slow_second, k) = find_buffer_target_slews(&scenes(1.0, 2.0), &bufs);
        assert_eq!(k, 1);
        let (fast_second, k0) = find_buffer_target_slews(&scenes(2.0, 1.0), &bufs);
        assert_eq!((k0, slow_second), (0, fast_second));
        assert_eq!(find_buffer_target_slews(&scenes(1.0, 1.0), &bufs).1, 0, "an equal later scene does not replace");
    }

    /// A library holding cells `names`, each a buffer B-like cell of that name.
    fn named_lib(names: &[&str]) -> Library {
        let cells: Vec<String> = names.iter().map(|n| buf(n, 1.0, 0.01, "")).collect();
        library(&cells).libs.remove(0)
    }

    /// Upstream rule (OpenSTA at the f11b4276 pin, `Sta::makeScene` / `updateSceneLiberty` /
    /// `set_scene`): the first `define_scene` replaces the `default` scene; `-liberty` binds a
    /// library by NAME, else by the FILENAME it was read under, else warns STA-1555; the new scene
    /// is the command scene until `set_scene`; an unknown scene is STA-0578. The link scene is the
    /// first scene holding the first library read (the upstream tests read slow first, then
    /// define fast, slow: link scene 1).
    #[test]
    fn define_scene_binds_read_libraries_by_name_then_filename() {
        let lib = |name: &str, r: f32| {
            let mut l = corner_lib(r);
            l.name = name.into();
            l
        };
        let mut libs = Libs { libs: vec![lib("slow_lib", 2.0), lib("fast_lib", 1.0)], lib_files: vec!["N/slow.lib".into(), "N/fast.lib".into()], ..Default::default() };
        assert_eq!(libs.scene_name(0), "default");
        assert_eq!(libs.define_scene("fast", &["N/fast.lib".into()]).unwrap(), Vec::<String>::new(), "by filename");
        assert_eq!((libs.scenes.clone(), libs.cmd_scene), (vec!["fast".to_string()], 0), "the default scene is gone");
        let w = libs.define_scene("slow", &["slow_lib".into(), "N/typ.lib".into()]).unwrap();
        assert_eq!(w, ["STA-1555 liberty name/filename N/typ.lib not found."], "by name; a miss warns");
        assert_eq!(libs.cmd_scene, 1, "the last defined is the command scene");
        assert_eq!(libs.link_scene, Some(1), "the first library read is slow's");
        assert_eq!(libs.scene_slice(0)[0].name, "fast_lib");
        assert_eq!(libs.scene_slice(1).len(), 1);
        libs.set_scene("fast").unwrap();
        assert_eq!(libs.cmd_scene, 0);
        assert_eq!(libs.set_scene("typ").unwrap_err(), "STA-0578 typ is not the name of a scene.");
        assert!(libs.define_scene("fast", &[]).is_err(), "defined twice");
        let mut none = Libs { libs: vec![lib("slow_lib", 2.0), lib("fast_lib", 1.0)], lib_files: vec!["s".into(), "f".into()], ..Default::default() };
        none.define_scene("fast", &["f".into()]).unwrap();
        assert!(none.check_defined_scenes().is_err(), "the link library in no scene");
    }

    // Rule (`makeSceneMap`: a scene cell found by name): a scene's libraries are put in the link
    // scene's order when each matches one link library and names are unique (ASAP7: the FF corner
    // reads SIMPLE before SEQ); a scene that matches no permutation is left as read.
    #[test]
    fn a_scene_read_in_another_order_is_put_in_the_link_order() {
        let (a, b, c) = (|| named_lib(&["A1", "A2"]), || named_lib(&["S1"]), || named_lib(&["F1"]));
        let mut libs = Libs {
            libs: Vec::new(),
            scenes: vec!["wc".into(), "bc".into(), "odd".into()],
            scene_libs: vec![vec![a(), b(), c()], vec![b(), a(), c()], vec![c(), named_lib(&["X"]), a()]],
            link_scene: Some(0),
            ..Default::default()
        };
        assert_eq!(libs.align_scene_order().len(), 1, "scene 2 refused, scene 1 aligned");
        let order = |k: usize| libs.scene_libs[k].iter().map(|l| l.cells.keys().min().unwrap().clone()).collect::<Vec<_>>();
        assert_eq!(order(1), order(0), "bc in the link order");
        assert_eq!(order(2), ["F1", "X", "A1"], "no permutation of the link: as read");
        // a name in two of the scene's libraries: the order is observable, so left as read
        let mut dup = Libs { scene_libs: vec![vec![a(), named_lib(&["A1"])], vec![named_lib(&["A1"]), a()]], link_scene: Some(0), ..Default::default() };
        let why = dup.align_scene_order();
        assert_eq!(dup.scene_libs[1][0].cells.len(), 1, "a duplicate name: as read");
        assert!(why.iter().any(|w| w.contains("A1 is in two")), "{why:?}");
        // a partial set and a library whose cells differ by pins: as read, with a reason
        let mut part = Libs { scene_libs: vec![vec![a(), b()], vec![b()]], link_scene: Some(0), ..Default::default() };
        assert!(part.align_scene_order().iter().any(|w| w.contains("1 libraries, the link 2")));
        let mut pins = named_lib(&["S1"]);
        pins.cells.get_mut("S1").unwrap().ports.pop();
        let mut odd = Libs { scene_libs: vec![vec![a(), b()], vec![pins, a()]], link_scene: Some(0), ..Default::default() };
        assert!(odd.align_scene_order().iter().any(|w| w.contains("matching no link library")));
        assert_eq!(odd.scene_libs[1][1].cells.len(), 2, "as read");
    }

    fn masters(names: &[&str]) -> BTreeMap<String, Master> {
        names.iter().map(|n| (n.to_string(), Master { site: "core".into(), area: 1, width: 1, height: 1, is_core: true, logic_std: true, implant_obs: vec![] })).collect()
    }

    // Rule (findBuffers' port_buffer_, upstream bb952a4dfb3): buffer_ports' default cell is, of the
    // weakest bucket — the last max(1, n / 5) of the filtered list, which is in ascending drive
    // resistance — the first with the strictly least output intrinsic delay (the delay at input
    // slew 0 and load 0); a faster buffer outside that bucket is not a candidate.
    #[test]
    fn the_port_buffer_is_the_fastest_of_the_weakest_bucket() {
        let bufd = |name: &str, r: f32, d: f32| {
            format!(
                r#"cell ({name}) {{ pin (A) {{ direction : input ; capacitance : 1 ; }}
                  pin (Z) {{ direction : output ; function : "A" ;
                    timing () {{ related_pin : "A" ; timing_sense : positive_unate ;
                      cell_fall (t) {{ values ("{d}, {e}", "{d}, {e}") ; }}
                      fall_transition (t) {{ values ("0, {r}", "0, {r}") ; }} }} }} }}"#,
                e = d + r
            )
        };
        let names: Vec<String> = (1..=10).map(|i| format!("B{i:02}")).collect();
        let delays = [0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.01, 0.2, 0.1];
        let cells: Vec<String> = names.iter().zip(delays).enumerate().map(|(i, (n, d))| bufd(n, (i + 1) as f32, d)).collect();
        let m = masters(&names.iter().map(String::as_str).collect::<Vec<_>>());
        let b = find_buffers(&library(&cells), &m, &Default::default(), true).unwrap();
        assert_eq!(b.port_buffer, "B10", "B08 is faster but not in the weakest bucket (B09, B10)");
        let mut tied = delays;
        tied[9] = 0.2;
        let cells: Vec<String> = names.iter().zip(tied).enumerate().map(|(i, (n, d))| bufd(n, (i + 1) as f32, d)).collect();
        let b = find_buffers(&library(&cells), &m, &Default::default(), true).unwrap();
        assert_eq!(b.port_buffer, "B09", "an equal delay later in the bucket does not replace");
        let one = find_buffers(&library(&cells[..3]), &masters(&["B01", "B02", "B03"]), &Default::default(), true).unwrap();
        assert_eq!(one.port_buffer, "B03", "under five buffers the bucket is the last one alone");
    }

    // Rules (getBufferList, findBuffers): clock buffers, dont_use and master-less cells are out;
    // the rest by drive resistance; with five buffers each bucket holds one; the weakest — the
    // LAST taken — is the highest drive resistance.
    #[test]
    fn buffers_are_sorted_by_drive_and_the_last_is_the_weakest() {
        let libs = library(&[
            buf("B4", 4.0, 1.0, ""),
            buf("B1", 1.0, 1.0, ""),
            buf("B8", 8.0, 1.0, ""),
            buf("B2", 2.0, 1.0, ""),
            buf("B16", 16.0, 1.0, ""),
            buf("CLKBUF_X1", 0.5, 1.0, ""),
            buf("BX", 0.25, 1.0, "dont_use : true ;"),
            buf("NOMASTER", 3.0, 1.0, ""),
        ]);
        let m = masters(&["B1", "B2", "B4", "B8", "B16", "CLKBUF_X1", "BX"]);
        let b = find_buffers(&libs, &m, &Default::default(), true).unwrap();
        assert_eq!(b.cells, ["B1", "B2", "B4", "B8", "B16"]);
        assert_eq!(b.lowest, "B16");
    }

    // Rule (findBuffers buckets): n = 7 ⇒ sizes 2,2,1,1,1; a bucket keeps its two lowest R·Cin,
    // in that order.
    #[test]
    fn a_bucket_is_ordered_by_drive_times_input_cap() {
        let libs = library(&[
            buf("A1", 1.0, 3.0, ""),
            buf("A2", 2.0, 1.0, ""),
            buf("A3", 3.0, 1.0, ""),
            buf("A4", 4.0, 1.0, ""),
            buf("A5", 5.0, 1.0, ""),
            buf("A6", 6.0, 1.0, ""),
            buf("A7", 7.0, 1.0, ""),
        ]);
        let m = masters(&["A1", "A2", "A3", "A4", "A5", "A6", "A7"]);
        let b = find_buffers(&libs, &m, &Default::default(), true).unwrap();
        // bucket 0 = {A1 (R·C 3), A2 (2)} → A2, A1.
        assert_eq!(b.cells, ["A2", "A1", "A3", "A4", "A5", "A6", "A7"]);
    }

    // Rule (findBuffers footprint): with two footprints, the first in name order holding more
    // than half the list wins and the others are dropped.
    #[test]
    fn a_dominant_footprint_filters_the_list() {
        let libs = library(&[
            buf("F1", 1.0, 1.0, r#"cell_footprint : "buf" ;"#),
            buf("F2", 2.0, 1.0, r#"cell_footprint : "buf" ;"#),
            buf("D1", 3.0, 1.0, r#"cell_footprint : "dly" ;"#),
        ]);
        let m = masters(&["F1", "F2", "D1"]);
        assert_eq!(find_buffers(&libs, &m, &Default::default(), true).unwrap().cells, ["F1", "F2"]);
    }

    // Rule (findBuffers sites): two sites, the larger share first; each bucket gives, per site in
    // that order, its first buffer (by R·Cin) on the site — one per site, not its best two.
    // Sorted by R: A1 A2 | T1 A3 | A4 | T2 | A5 (sizes 2,2,1,1,1).
    #[test]
    fn two_sites_take_one_buffer_per_site_from_each_bucket() {
        let libs = library(&[
            buf("A1", 1.0, 1.0, ""),
            buf("A2", 2.0, 1.0, ""),
            buf("T1", 2.5, 1.0, ""),
            buf("A3", 3.0, 1.0, ""),
            buf("A4", 4.0, 1.0, ""),
            buf("T2", 4.5, 1.0, ""),
            buf("A5", 5.0, 1.0, ""),
        ]);
        let mut m = masters(&["A1", "A2", "T1", "A3", "A4", "T2", "A5"]);
        for t in ["T1", "T2"] {
            m.get_mut(t).unwrap().site = "tall".into();
        }
        let b = find_buffers(&libs, &m, &Default::default(), true).unwrap();
        assert_eq!(b.cells, ["A1", "A3", "T1", "A4", "T2", "A5"]);
        assert_eq!(b.lowest, "A5");
    }

    // Rule: two sites with EQUAL shares (their order is the reference's site pointers) are
    // refused, never guessed.
    #[test]
    fn tied_sites_are_refused() {
        let libs = library(&[buf("B1", 1.0, 1.0, ""), buf("B2", 2.0, 1.0, "")]);
        let mut m = masters(&["B1", "B2"]);
        m.get_mut("B2").unwrap().site = "tall".into();
        assert!(matches!(find_buffers(&libs, &m, &Default::default(), true), Err(Stop::Refused { code: "RSZ-SITES", .. })));
    }

    /// Rules (`cellVTType`, `mergeVTLayerNames`, `compressVTLayerName`): a master's IMPLANT layer
    /// SET is numbered in the order first asked (none: 0 "-"); the name merges the sorted layer
    /// names character by character and drops "VT" — asap7's {RVTN, RVTP} is "R".
    #[test]
    fn vt_categories_number_in_first_ask_order() {
        let mut seen = Vec::new();
        let s = |v: &[&str]| v.iter().map(|x| x.to_string()).collect::<Vec<_>>();
        assert_eq!(vt_category(&s(&["RVTP", "RVTN", "RVTN"]), &mut seen), VtCategory { index: 1, name: "R".into() });
        assert_eq!(vt_category(&s(&["SLVTN", "SLVTP"]), &mut seen), VtCategory { index: 2, name: "SL".into() });
        assert_eq!(vt_category(&s(&["RVTN", "RVTP"]), &mut seen).index, 1);
        assert_eq!(vt_category(&[], &mut seen), VtCategory { index: 0, name: "-".into() });
        assert_eq!(merge_vt_layer_names("", "LVT_N"), "LVT_N");
        assert_eq!(merge_vt_layer_names("abc", "xyz"), "abcxyz");
    }

    // Rule (findTargetLoad): for a slew linear in the load, the lower bisection bound within 1 %
    // of the exact crossing; above-target at no load gives 0.
    #[test]
    fn target_load_is_the_lower_bisection_bound() {
        use vyges_sta::table::{Axis, AxisVar, Table};
        // slew = 1 ns + load · (1 ns / 1 pF)
        let t = Table { axes: vec![Axis { var: AxisVar::TotalOutputNetCapacitance, values: vec![0.0, 1e-12] }], values: vec![1e-9, 2e-9] };
        let m = GateModel { delay: None, slew: Some(t) };
        let l = find_target_load_arc(&m, 0.0, 3e-9);
        assert!(l <= 2e-12 && l > 2e-12 * 0.99, "{l}");
        assert_eq!(find_target_load_arc(&m, 0.0, 0.5e-9), 0.0);
    }

    // Rule (computeSlewShapeFactor): the values the reference computes — 30/70 thresholds
    // 0.932027698, 20/80 thresholds 1.5249238 (`pre|shape=`).
    #[test]
    fn slew_shape_factor_matches_the_reference_for_both_threshold_sets() {
        for (lo, up, want) in [(30, 70, 0.932_027_7_f32), (20, 80, 1.524_923_8_f32)] {
            let l = lib(&format!(
                "library (l) {{ slew_lower_threshold_pct_rise : {lo} ; slew_lower_threshold_pct_fall : {lo} ;
                  slew_upper_threshold_pct_rise : {up} ; slew_upper_threshold_pct_fall : {up} ; }}"
            ));
            assert_eq!(compute_slew_shape_factor(l.default_library().unwrap()).unwrap(), want);
        }
    }
}
