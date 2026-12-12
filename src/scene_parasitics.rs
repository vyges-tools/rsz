// SPDX-License-Identifier: Apache-2.0
//! The estimator's parasitics per scene, each distinct map held once.
//!
//! The reference keeps one set of parasitics per scene ("make separate parasitics for each
//! corner"), each estimated from that scene's wire RC. When two scenes' estimates are equal (the
//! same RC: a design with no per-corner `set_layer_rc`), every read of one is a read of the
//! other, so they are held as one map. A later estimate that gives two such scenes different
//! values splits them first. What a scene reads is always what its own map would hold.

use std::collections::HashMap;

use vyges_sta::graph::NetParasitics;

/// One net's parasitics by net name.
pub type NetMap = HashMap<String, NetParasitics>;

/// Per scene, its parasitics; equal scenes share one map.
#[derive(Debug, Clone, Default)]
pub struct SceneParasitics {
    maps: Vec<NetMap>,
    /// Each scene's map in `maps`.
    slot: Vec<usize>,
    /// The open journal levels, outermost first ([`SceneParasitics::begin`]).
    undo: Vec<Level>,
}

/// What a journal level's undo puts back. A trial move rewrites a few nets, so the level holds
/// those; a copy of every net's parasitics per move was most of a repair's time on a large design.
#[derive(Debug, Clone, Default)]
struct Level {
    /// The slots at the level's start, and how many maps there were (a split adds maps after them).
    slot: Vec<usize>,
    maps: usize,
    /// Per net written since, its value in each map before the first write.
    old: HashMap<String, Vec<Option<NetParasitics>>>,
}

impl SceneParasitics {
    /// `per_scene` with every map equal to an earlier scene's held once.
    pub fn new(per_scene: Vec<NetMap>) -> SceneParasitics {
        let mut s = SceneParasitics::default();
        for m in per_scene {
            match s.maps.iter().position(|u| *u == m) {
                Some(at) => s.slot.push(at),
                None => {
                    s.slot.push(s.maps.len());
                    s.maps.push(m);
                }
            }
        }
        s
    }

    /// Scene `k` reads `maps[slot[k]]` (scenes given one map read alike by construction).
    pub fn from_slots(maps: Vec<NetMap>, slot: Vec<usize>) -> SceneParasitics {
        assert!(slot.iter().all(|&s| s < maps.len()), "every scene's map is one of the maps");
        SceneParasitics { maps, slot, undo: Vec::new() }
    }

    /// The number of scenes.
    pub fn len(&self) -> usize {
        self.slot.len()
    }

    pub fn is_empty(&self) -> bool {
        self.slot.is_empty()
    }

    /// How many distinct maps are held (a diagnostic).
    pub fn distinct(&self) -> usize {
        self.maps.len()
    }

    /// Scene `k`'s parasitics.
    pub fn scene(&self, k: usize) -> &NetMap {
        &self.maps[self.slot[k]]
    }

    /// A journal level starts: [`SceneParasitics::restore`] comes back to here.
    pub fn begin(&mut self) {
        self.undo.push(Level { slot: self.slot.clone(), maps: self.maps.len(), old: HashMap::new() });
    }

    /// The innermost level's writes stand; the level around it can still undo them.
    pub fn commit(&mut self) {
        let Some(inner) = self.undo.pop() else { return };
        if let Some(outer) = self.undo.last_mut() {
            for (net, old) in inner.old {
                outer.old.entry(net).or_insert(old);
            }
        }
    }

    /// The innermost level's writes undone: every scene reads what it read at its start.
    pub fn restore(&mut self) {
        let Some(level) = self.undo.pop() else { return };
        self.maps.truncate(level.maps);
        self.slot = level.slot;
        for (net, old) in level.old {
            // a value past `maps` is of a map split off since
            for (m, was) in self.maps.iter_mut().zip(old) {
                match was {
                    Some(p) => m.insert(net.clone(), p),
                    None => m.remove(&net),
                };
            }
        }
    }

    /// `net` is about to be written: its values kept for the innermost level's undo.
    fn keep(&mut self, net: &str) {
        if let Some(level) = self.undo.last_mut() {
            if !level.old.contains_key(net) {
                level.old.insert(net.to_string(), self.maps.iter().map(|m| m.get(net).cloned()).collect());
            }
        }
    }

    /// `net`'s parasitics gone from every scene.
    pub fn remove(&mut self, net: &str) {
        self.keep(net);
        for m in &mut self.maps {
            m.remove(net);
        }
    }

    /// `p` as `net`'s parasitics in every scene.
    pub fn insert_all(&mut self, net: &str, p: &NetParasitics) {
        self.keep(net);
        for m in &mut self.maps {
            m.insert(net.to_string(), p.clone());
        }
    }

    /// Per scene, `net`'s parasitics (`None`: none). Two scenes sharing a map given different
    /// values are split first, so each reads its own.
    pub fn set(&mut self, net: &str, per_scene: Vec<Option<NetParasitics>>) {
        assert_eq!(per_scene.len(), self.slot.len(), "one value per scene");
        self.keep(net);
        for k in 1..self.slot.len() {
            let s = self.slot[k];
            if let Some(j) = (0..k).find(|&j| self.slot[j] == s) {
                if per_scene[j] != per_scene[k] {
                    let copy = self.maps[s].clone();
                    self.slot[k] = self.maps.len();
                    self.maps.push(copy);
                }
            }
        }
        let mut written = vec![false; self.maps.len()];
        for (k, p) in per_scene.into_iter().enumerate() {
            let s = self.slot[k];
            if std::mem::replace(&mut written[s], true) {
                continue;
            }
            match p {
                Some(p) => self.maps[s].insert(net.to_string(), p),
                None => self.maps[s].remove(net),
            };
        }
    }

    /// A diagnostic: how many nets read otherwise here than in `fresh`, scene by scene, and the first
    /// of them (`VYGCARRIED|scene|nets|only here|only fresh|different|names`).
    pub fn report_against(&self, fresh: &SceneParasitics) {
        for k in 0..self.len().min(fresh.len()) {
            let (a, b) = (self.scene(k), fresh.scene(k));
            let mut here: Vec<&String> = a.keys().filter(|n| !b.contains_key(*n)).collect();
            let mut there: Vec<&String> = b.keys().filter(|n| !a.contains_key(*n)).collect();
            let mut other: Vec<&String> = a.iter().filter(|(n, p)| b.get(*n).is_some_and(|q| q != *p)).map(|(n, _)| n).collect();
            for v in [&mut here, &mut there, &mut other] {
                v.sort();
            }
            let first: Vec<String> = [&here, &there, &other].iter().map(|v| v.iter().take(5).map(|n| n.as_str()).collect::<Vec<_>>().join(",")).collect();
            eprintln!("VYGCARRIED|{k}|{}|{}|{}|{}|{}", a.len(), here.len(), there.len(), other.len(), first.join(";"));
        }
    }

    /// Scene `k`'s map, taken (copied when another scene shares it, so that one keeps it).
    pub fn take_scene(&mut self, k: usize) -> NetMap {
        let s = self.slot[k];
        if self.slot.iter().filter(|&&x| x == s).count() > 1 {
            self.maps[s].clone()
        } else {
            std::mem::take(&mut self.maps[s])
        }
    }

    /// Scene `k`'s map, the rest let go.
    pub fn into_scene(mut self, k: usize) -> NetMap {
        std::mem::take(&mut self.maps[self.slot[k]])
    }

    /// One map per scene (a shared map copied for each scene after the first).
    pub fn into_scenes(mut self) -> Vec<NetMap> {
        let n = self.slot.len();
        let mut last = vec![usize::MAX; self.maps.len()];
        for k in 0..n {
            last[self.slot[k]] = k;
        }
        (0..n).map(|k| if last[self.slot[k]] == k { std::mem::take(&mut self.maps[self.slot[k]]) } else { self.maps[self.slot[k]].clone() }).collect()
    }
}

impl From<Vec<NetMap>> for SceneParasitics {
    fn from(per_scene: Vec<NetMap>) -> SceneParasitics {
        SceneParasitics::new(per_scene)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use vyges_sta::parasitics::Network;

    fn p(cap: f32) -> NetParasitics {
        NetParasitics { node_names: vec!["u1/Y".into(), "u2/A".into()], network: Network { node_caps: vec![cap, cap], resistors: vec![(0, 1, 10.0)] }, ..Default::default() }
    }

    fn map(cap: f32) -> NetMap {
        [("n1".to_string(), p(cap)), ("n2".to_string(), p(cap * 2.0))].into()
    }

    /// Rule (OpenROAD `EstimateParasitics`: one set of parasitics per scene, each from its own wire
    /// RC): every scene reads what its own map would hold — equal scenes held once, a later
    /// estimate that differs between them splitting them, never one scene's value read by another.
    #[test]
    fn each_scene_reads_its_own_parasitics_whether_shared_or_not() {
        let mut s = SceneParasitics::new(vec![map(1.0), map(1.0), map(3.0)]);
        assert_eq!((s.len(), s.distinct()), (3, 2), "scenes 0 and 1 share one map");
        assert_eq!(s.scene(1), &map(1.0));
        assert_eq!(s.scene(2), &map(3.0));
        // the same value for the shared scenes: still shared
        s.set("n1", vec![Some(p(5.0)), Some(p(5.0)), Some(p(6.0))]);
        assert_eq!(s.distinct(), 2);
        assert_eq!((s.scene(0)["n1"].network.node_caps[0], s.scene(1)["n1"].network.node_caps[0], s.scene(2)["n1"].network.node_caps[0]), (5.0, 5.0, 6.0));
        // different values for the shared scenes: split, each its own
        s.set("n2", vec![Some(p(7.0)), None, Some(p(8.0))]);
        assert_eq!(s.distinct(), 3);
        assert_eq!(s.scene(0)["n2"].network.node_caps[0], 7.0);
        assert!(!s.scene(1).contains_key("n2"), "scene 1 has none");
        assert_eq!(s.scene(1)["n1"].network.node_caps[0], 5.0, "the split kept what scene 1 held");
        s.remove("n1");
        assert!((0..3).all(|k| !s.scene(k).contains_key("n1")));
        s.insert_all("n3", &p(9.0));
        assert!((0..3).all(|k| s.scene(k)["n3"] == p(9.0)));
        let shared = SceneParasitics::new(vec![map(1.0), map(1.0)]);
        let mut t = shared.clone();
        assert_eq!(t.take_scene(0), map(1.0));
        assert_eq!(t.scene(1), &map(1.0), "a shared map taken by one scene stays the other's");
        assert_eq!(shared.clone().into_scene(1), map(1.0));
        assert_eq!(shared.into_scenes(), vec![map(1.0), map(1.0)]);
    }

    /// Rule (`journalBegin` / `journalEnd` / `journalRestore`, nested): an undo puts back exactly
    /// what stood at its level's start. The log is held to what a whole copy would give back, over
    /// every kind of write, a split of two scenes' map included.
    #[test]
    fn an_undo_gives_back_what_a_copy_would() {
        let nets = ["a", "b", "c", "d", "e"];
        let read = |s: &SceneParasitics| -> Vec<NetMap> { (0..s.len()).map(|k| s.scene(k).clone()).collect() };
        let mut seed = 7u64;
        let mut next = |n: u64| {
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            (seed >> 33) % n
        };
        for _ in 0..300 {
            let mut s = SceneParasitics::new(vec![map(1.0), map(1.0), map(3.0)]);
            let mut copies: Vec<Vec<NetMap>> = Vec::new();
            for _ in 0..40 {
                let net = nets[next(5) as usize];
                match next(7) {
                    0 => {
                        s.begin();
                        copies.push(read(&s));
                    }
                    1 => {
                        s.commit();
                        copies.pop();
                    }
                    2 => {
                        s.restore();
                        if let Some(was) = copies.pop() {
                            assert_eq!(read(&s), was);
                        }
                    }
                    3 => s.remove(net),
                    4 => s.insert_all(net, &p(next(9) as f32)),
                    _ => {
                        let v = (0..3).map(|_| (next(4) > 0).then(|| p(next(3) as f32))).collect();
                        s.set(net, v);
                    }
                }
            }
            while let Some(was) = copies.pop() {
                s.restore();
                assert_eq!(read(&s), was);
            }
        }
    }
}
