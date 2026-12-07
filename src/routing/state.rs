//! Internal search data structures and state management for A* routing.
//!
//! Includes compact open-set node representation, min-heap priority items,
//! slot-recycled node pools, and edge candidate dominance tracking.

use std::collections::hash_map::Entry;

use super::path::PathState;
use crate::types::{Cost, ElevationQuarterMeters, MicroDegrees, NodeId, Point3D};

/// Candidate path reaching an edge, used for Pareto dominance pruning and multi-candidate expansion.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct CandidateState {
    pub cost: Cost,
    pub ehbd: i32,
    pub ehbu: i32,
    pub history_idx: u32,
    pub path_selev: ElevationQuarterMeters,
    pub in_destination: bool,
    pub can_leave_destination: bool,
}

impl CandidateState {
    #[inline(always)]
    pub fn new(cost: Cost, ehbd: i32, ehbu: i32) -> Self {
        Self {
            cost,
            ehbd,
            ehbu,
            history_idx: u32::MAX,
            path_selev: i16::MIN,
            in_destination: false,
            can_leave_destination: false,
        }
    }

    #[inline(always)]
    pub fn with_context(
        cost: Cost,
        ehbd: i32,
        ehbu: i32,
        history_idx: u32,
        path_selev: ElevationQuarterMeters,
        in_destination: bool,
        can_leave_destination: bool,
    ) -> Self {
        Self {
            cost,
            ehbd,
            ehbu,
            history_idx,
            path_selev,
            in_destination,
            can_leave_destination,
        }
    }

    /// Evaluates if `self` is definitely worse than `existing` under Pareto dominance
    /// across cumulative cost and elevation hysteresis buffers.
    ///
    /// Matches `StdPath.definitlyWorseThan` (and `KinematicPath.definitlyWorseThan` when `downhillcostdiv < 0`)
    /// in Java BRouter.
    #[inline(always)]
    pub fn is_definitely_worse_than(
        &self,
        existing: &Self,
        downhillcostdiv: i32,
        uphillcostdiv: i32,
    ) -> bool {
        if downhillcostdiv < 0 {
            return self.cost > existing.cost.saturating_add(100);
        }
        if self.cost <= existing.cost {
            return false;
        }
        let mut c = existing.cost;
        if downhillcostdiv > 0 && existing.ehbd > self.ehbd {
            let delta = existing.ehbd / downhillcostdiv - self.ehbd / downhillcostdiv;
            if delta > 0 {
                c = c.saturating_add(delta as u32);
                if self.cost <= c {
                    return false;
                }
            }
        }
        if uphillcostdiv > 0 && existing.ehbu > self.ehbu {
            let delta = existing.ehbu / uphillcostdiv - self.ehbu / uphillcostdiv;
            if delta > 0 {
                c = c.saturating_add(delta as u32);
            }
        }
        self.cost > c
    }
}

pub const INLINE_CANDS: usize = 6;

pub use crate::graph::fast_map::{FastBuildHasher, FastHashMap, FastHashSet, FastHasher};

const SPILL_CANDS: usize = INLINE_CANDS - 1;

/// Single-candidate inline edge state (24 bytes) with lazy spill slot for rare multi-candidate edges.
#[derive(Clone, Copy, Default)]
struct EdgeEntry {
    first: CandidateState,
    spill_idx: u32,
}

#[derive(Clone, Copy, Default)]
struct EdgeSpill {
    cands: [CandidateState; SPILL_CANDS],
    len: u8,
}

const FLAG_UNTOUCHED: u64 = 0;
const FLAG_OPEN: u64 = 1;
const FLAG_CLOSED: u64 = 2;

/// L2-resident 2-bit-per-edge state flags paired with an open-frontier `FastHashMap`
/// and 24-byte single-candidate `EdgeEntry` pool (with lazy spill for rare multi-candidate edges).
///
/// Using a 2-bit bitset (~1.8 MB for 7.3M edges, ~3.2 MB for 12.9M edges) in front of the
/// frontier map avoids a dense `Vec<u32>` indexed by `edge_idx` (29 to 52 MB), which spills L2
/// cache on every probe.
///
/// 2-bit encoding in `edge_flags` (32 edges per `u64`):
/// - `0`: untouched (open, no candidate yet; skips `open_map`)
/// - `1`: open (has an active `EdgeEntry` in `open_map`)
/// - `2`: closed (skips `open_map`)
pub(crate) struct EdgeTable {
    edge_flags: Vec<u64>,
    open_map: FastHashMap<u32, u32>,
    entries: Vec<EdgeEntry>,
    entries_free: Vec<u32>,
    spills: Vec<EdgeSpill>,
    spills_free: Vec<u32>,
}

impl EdgeTable {
    pub(crate) fn new(total_edges: usize, heap_cap: usize) -> Self {
        let num_words = total_edges.div_ceil(32);
        let entry_cap = heap_cap.min(65_536);
        Self {
            edge_flags: vec![0u64; num_words],
            open_map: FastHashMap::with_capacity_and_hasher(
                heap_cap.min(32_768),
                Default::default(),
            ),
            entries: Vec::with_capacity(entry_cap),
            entries_free: Vec::with_capacity(heap_cap.min(16_384)),
            spills: Vec::with_capacity(256),
            spills_free: Vec::with_capacity(64),
        }
    }

    #[inline(always)]
    pub(crate) fn ensure_len(&mut self, min_len: usize) {
        let num_words = min_len.div_ceil(32);
        if self.edge_flags.len() < num_words {
            self.edge_flags.resize(num_words, 0);
        }
    }

    #[inline(always)]
    fn get_flag(&self, edge_idx: u32) -> u64 {
        let idx = edge_idx as usize;
        let word = idx >> 5;
        if word >= self.edge_flags.len() {
            return FLAG_UNTOUCHED;
        }
        (self.edge_flags[word] >> ((idx & 31) << 1)) & 3
    }

    #[inline(always)]
    fn set_flag(&mut self, edge_idx: u32, flag: u64) {
        let idx = edge_idx as usize;
        let word = idx >> 5;
        if word >= self.edge_flags.len() {
            self.edge_flags.resize(word + 1, 0);
        }
        let shift = (idx & 31) << 1;
        self.edge_flags[word] = (self.edge_flags[word] & !(3u64 << shift)) | (flag << shift);
    }

    #[inline(always)]
    pub(crate) fn is_closed(&self, edge_idx: u32) -> bool {
        self.get_flag(edge_idx) == FLAG_CLOSED
    }

    /// Returns `0` if `edge_idx` has no open candidate (via L2-resident 2-bit flag without touching
    /// `open_map`), or `entry_idx + 1` if it currently has an active open `EdgeEntry`.
    #[inline(always)]
    pub(crate) fn open_slot(&self, edge_idx: u32) -> u32 {
        if self.get_flag(edge_idx) != FLAG_OPEN {
            return 0;
        }
        self.open_map.get(&edge_idx).map(|&e| e + 1).unwrap_or(0)
    }

    #[cfg(test)]
    #[inline(always)]
    pub(crate) fn has_open_state(&self, edge_idx: u32) -> bool {
        self.get_flag(edge_idx) == FLAG_OPEN
    }

    #[inline(always)]
    fn free_entry(&mut self, entry_idx: u32) {
        let spill_idx = self.entries[entry_idx as usize].spill_idx;
        if spill_idx != u32::MAX {
            self.spills_free.push(spill_idx);
        }
        self.entries_free.push(entry_idx);
    }

    #[inline(always)]
    pub(crate) fn mark_closed(&mut self, edge_idx: u32) {
        let prev = self.get_flag(edge_idx);
        if prev == FLAG_CLOSED {
            return;
        }
        if prev == FLAG_OPEN {
            if let Some(entry_idx) = self.open_map.remove(&edge_idx) {
                self.free_entry(entry_idx);
            }
        }
        self.set_flag(edge_idx, FLAG_CLOSED);
    }

    /// Marks `edge_idx` closed only if it is untouched (1 L2 flag load, never touches `open_map`).
    #[inline(always)]
    pub(crate) fn close_if_untouched(&mut self, edge_idx: u32) {
        if self.get_flag(edge_idx) == FLAG_UNTOUCHED {
            self.set_flag(edge_idx, FLAG_CLOSED);
        }
    }

    /// Checks whether a popped node on `edge_idx` is still open and undominated; if so,
    /// collects any extra candidates (when `collect_extra` is true and >1 candidate exists),
    /// frees the edge entry, closes `edge_idx`, and returns `true`.
    #[inline(always)]
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn pop_check_and_close(
        &mut self,
        edge_idx: u32,
        curr_cost: Cost,
        curr_ehbd: i32,
        curr_ehbu: i32,
        down_div: i32,
        up_div: i32,
        collect_extra: bool,
        out_cands: &mut Vec<CandidateState>,
    ) -> bool {
        let flag = self.get_flag(edge_idx);
        if flag == FLAG_CLOSED {
            return false;
        }
        if flag == FLAG_OPEN {
            if let Entry::Occupied(occ) = self.open_map.entry(edge_idx) {
                let entry_idx = *occ.get();
                let entry = self.entries[entry_idx as usize];
                let curr_cand = CandidateState::new(curr_cost, curr_ehbd, curr_ehbu);
                if entry.first.cost < curr_cost
                    && curr_cand.is_definitely_worse_than(&entry.first, down_div, up_div)
                {
                    return false;
                }
                if entry.spill_idx != u32::MAX {
                    let spill = &self.spills[entry.spill_idx as usize];
                    let spill_slice = &spill.cands[..spill.len as usize];
                    for cand in spill_slice {
                        if cand.cost < curr_cost
                            && curr_cand.is_definitely_worse_than(cand, down_div, up_div)
                        {
                            return false;
                        }
                    }
                    if collect_extra {
                        out_cands.push(entry.first);
                        out_cands.extend_from_slice(spill_slice);
                    }
                }
                occ.remove();
                self.free_entry(entry_idx);
            }
        }
        self.set_flag(edge_idx, FLAG_CLOSED);
        true
    }

    /// Returns `true` if `new_cand` is dominated by any existing candidate at open `slot` (`slot != 0`).
    #[inline(always)]
    pub(crate) fn is_dominated_at_slot(
        &self,
        slot: u32,
        new_cand: &CandidateState,
        down_div: i32,
        up_div: i32,
    ) -> bool {
        let entry = &self.entries[(slot - 1) as usize];
        let check = |cand: &CandidateState| -> bool {
            new_cand.is_definitely_worse_than(cand, down_div, up_div)
                || (down_div >= 0
                    && new_cand.cost >= cand.cost
                    && (down_div == 0 || new_cand.ehbd >= cand.ehbd)
                    && (up_div == 0 || new_cand.ehbu >= cand.ehbu)
                    && new_cand.in_destination == cand.in_destination
                    && new_cand.can_leave_destination == cand.can_leave_destination
                    && new_cand.path_selev == cand.path_selev)
        };
        if check(&entry.first) {
            return true;
        }
        if entry.spill_idx != u32::MAX {
            let spill = &self.spills[entry.spill_idx as usize];
            for cand in &spill.cands[..spill.len as usize] {
                if check(cand) {
                    return true;
                }
            }
        }
        false
    }

    /// Inserts `new_cand` into `edge_idx` given its previously read open/empty `slot`,
    /// pruning any existing candidates dominated by `new_cand`.
    #[inline(always)]
    pub(crate) fn insert_at_slot(
        &mut self,
        edge_idx: u32,
        slot: u32,
        new_cand: CandidateState,
        down_div: i32,
        up_div: i32,
    ) {
        if slot == 0 {
            let entry = EdgeEntry {
                first: new_cand,
                spill_idx: u32::MAX,
            };
            let entry_idx = if let Some(reused) = self.entries_free.pop() {
                self.entries[reused as usize] = entry;
                reused
            } else {
                let idx = self.entries.len() as u32;
                self.entries.push(entry);
                idx
            };
            self.set_flag(edge_idx, FLAG_OPEN);
            self.open_map.insert(edge_idx, entry_idx);
            return;
        }

        let entry_idx = (slot - 1) as usize;
        let spill_idx = self.entries[entry_idx].spill_idx;
        if spill_idx == u32::MAX {
            if self.entries[entry_idx]
                .first
                .is_definitely_worse_than(&new_cand, down_div, up_div)
            {
                self.entries[entry_idx].first = new_cand;
            } else {
                let mut spill = EdgeSpill::default();
                spill.cands[0] = new_cand;
                spill.len = 1;
                let s_idx = if let Some(reused) = self.spills_free.pop() {
                    self.spills[reused as usize] = spill;
                    reused
                } else {
                    let idx = self.spills.len() as u32;
                    self.spills.push(spill);
                    idx
                };
                self.entries[entry_idx].spill_idx = s_idx;
            }
            return;
        }

        self.insert_spilled(entry_idx, spill_idx, new_cand, down_div, up_div);
    }

    #[cold]
    fn insert_spilled(
        &mut self,
        entry_idx: usize,
        spill_idx: u32,
        new_cand: CandidateState,
        down_div: i32,
        up_div: i32,
    ) {
        let first = self.entries[entry_idx].first;
        let spill = self.spills[spill_idx as usize];
        let mut tmp = [CandidateState::default(); INLINE_CANDS];
        let mut len = 0usize;
        if !first.is_definitely_worse_than(&new_cand, down_div, up_div) {
            tmp[len] = first;
            len += 1;
        }
        for cand in &spill.cands[..spill.len as usize] {
            if !cand.is_definitely_worse_than(&new_cand, down_div, up_div) {
                tmp[len] = *cand;
                len += 1;
            }
        }
        if len < INLINE_CANDS {
            tmp[len] = new_cand;
            len += 1;
        } else {
            let mut max_idx = 0;
            for i in 1..len {
                if tmp[i].cost > tmp[max_idx].cost {
                    max_idx = i;
                }
            }
            if new_cand.cost < tmp[max_idx].cost {
                tmp[max_idx] = new_cand;
            }
        }

        self.entries[entry_idx].first = tmp[0];
        if len == 1 {
            self.entries[entry_idx].spill_idx = u32::MAX;
            self.spills_free.push(spill_idx);
        } else {
            let s = &mut self.spills[spill_idx as usize];
            s.len = (len - 1) as u8;
            s.cands[..len - 1].copy_from_slice(&tmp[1..len]);
        }
    }

    /// Visits every candidate currently stored on an open `edge_idx`.
    #[inline(always)]
    pub(crate) fn for_each_candidate(&self, edge_idx: u32, mut f: impl FnMut(&CandidateState)) {
        let slot = self.open_slot(edge_idx);
        if slot == 0 {
            return;
        }
        let entry = &self.entries[(slot - 1) as usize];
        f(&entry.first);
        if entry.spill_idx != u32::MAX {
            let spill = &self.spills[entry.spill_idx as usize];
            for cand in &spill.cands[..spill.len as usize] {
                f(cand);
            }
        }
    }

    /// Pushes a candidate unconditionally onto `edge_idx` (used by unit tests).
    #[cfg(test)]
    pub(crate) fn push_raw(&mut self, edge_idx: u32, cand: CandidateState) {
        let slot = self.open_slot(edge_idx);
        self.insert_at_slot(edge_idx, slot, cand, 0, 0);
    }

    /// Releases open edge entries not in `live_edge_idxs` while preserving closed flags.
    pub(crate) fn retain_open_edges(&mut self, live_edge_idxs: &FastHashSet<u32>) {
        let mut to_clear: Vec<(u32, u32)> = Vec::new();
        self.open_map.retain(|&edge_idx, &mut entry_idx| {
            if live_edge_idxs.contains(&edge_idx) {
                true
            } else {
                to_clear.push((edge_idx, entry_idx));
                false
            }
        });
        for (edge_idx, entry_idx) in to_clear {
            self.free_entry(entry_idx);
            if self.get_flag(edge_idx) == FLAG_OPEN {
                self.set_flag(edge_idx, FLAG_UNTOUCHED);
            }
        }
    }
}

/// Search node stored in the preallocated node pool.
/// Hot A* search fields are grouped ahead of `path_state` so cold car/detail fields sit at the tail.
#[derive(Clone, Copy, Default)]
pub struct SearchNode {
    pub node_id: NodeId,
    pub from_node_id: NodeId,
    pub cost: Cost,
    pub air_dist: Cost,
    pub priority: Cost,
    pub edge_idx: u32,
    pub rev_edge_idx: u32,
    pub out_edges_start: u32,
    pub history_idx: u32,
    pub node_desc_id: u32,
    pub ilon: MicroDegrees,
    pub ilat: MicroDegrees,
    pub prev_lon: MicroDegrees,
    pub prev_lat: MicroDegrees,
    pub down_div: i32,
    pub up_div: i32,
    pub priority_classifier: i32,
    pub out_edges_count: u16,
    pub selev: ElevationQuarterMeters,
    pub path_selev: ElevationQuarterMeters,
    pub last_classifier: u8,
    pub in_destination: bool,
    pub can_leave_destination: bool,
    pub has_tr: bool,
    pub path_state: PathState,
}

/// Compact 8-byte item stored in the [`QuadHeap`] priority queue.
#[derive(Copy, Clone, Eq, PartialEq)]
pub struct HeapItem {
    pub priority: Cost,
    pub node_idx: u32,
}

/// Cache-efficient 4-ary min-heap for search items.
///
/// Compared to standard binary heaps:
/// 1. Halves heap depth: log4(N) vs log2(N), halving cache misses on tree traversal.
/// 2. Four 8-byte children fit in 32 bytes (half a cache line), making child selection in sift-down cache-local.
/// 3. Sift-up does half the comparisons using bit-shift parent calculation ((hole - 1) >> 2).
pub struct QuadHeap {
    data: Vec<HeapItem>,
}

impl QuadHeap {
    pub fn with_capacity(capacity: usize) -> Self {
        Self {
            data: Vec::with_capacity(capacity),
        }
    }

    #[inline(always)]
    pub fn is_empty(&self) -> bool {
        self.data.is_empty()
    }

    #[inline(always)]
    pub fn len(&self) -> usize {
        self.data.len()
    }

    #[inline(always)]
    pub fn as_slice(&self) -> &[HeapItem] {
        &self.data
    }

    #[inline]
    pub fn drain_all(&mut self, out: &mut Vec<HeapItem>) {
        out.clear();
        out.append(&mut self.data);
    }

    #[inline(always)]
    pub fn push(&mut self, item: HeapItem) {
        let mut hole = self.data.len();
        self.data.push(item);
        while hole > 0 {
            let parent = (hole - 1) >> 2;
            if item.priority < self.data[parent].priority {
                self.data[hole] = self.data[parent];
                hole = parent;
            } else {
                break;
            }
        }
        self.data[hole] = item;
    }

    #[inline(always)]
    pub fn pop(&mut self) -> Option<HeapItem> {
        let last = self.data.pop()?;
        if self.data.is_empty() {
            return Some(last);
        }
        let root = self.data[0];
        let len = self.data.len();
        let data = self.data.as_mut_slice();
        let mut hole = 0usize;
        loop {
            let child_base = (hole << 2) + 1;
            if child_base + 3 < len {
                let s = &data[child_base..child_base + 4];
                let p0 = s[0].priority;
                let p1 = s[1].priority;
                let p2 = s[2].priority;
                let p3 = s[3].priority;
                let (m01_p, m01_i) = if p1 < p0 { (p1, 1usize) } else { (p0, 0usize) };
                let (m23_p, m23_i) = if p3 < p2 { (p3, 3usize) } else { (p2, 2usize) };
                let (min_prio, off) = if m23_p < m01_p {
                    (m23_p, m23_i)
                } else {
                    (m01_p, m01_i)
                };
                if last.priority <= min_prio {
                    break;
                }
                let min_child = child_base + off;
                data[hole] = data[min_child];
                hole = min_child;
            } else {
                if child_base >= len {
                    break;
                }
                let mut min_child = child_base;
                let mut min_prio = data[child_base].priority;
                for (offset, item) in data[child_base + 1..len].iter().enumerate() {
                    if item.priority < min_prio {
                        min_prio = item.priority;
                        min_child = child_base + 1 + offset;
                    }
                }
                if last.priority <= min_prio {
                    break;
                }
                data[hole] = data[min_child];
                hole = min_child;
                break;
            }
        }
        data[hole] = last;
        Some(root)
    }
}

/// Preallocated memory pool with slot recycling for search nodes.
pub struct NodePool {
    nodes: Vec<SearchNode>,
    free_list: Vec<u32>,
}

impl NodePool {
    pub fn with_capacity(capacity: usize) -> Self {
        Self {
            nodes: Vec::with_capacity(capacity),
            free_list: Vec::with_capacity(capacity / 4),
        }
    }

    #[inline(always)]
    pub fn alloc(&mut self, node: SearchNode) -> u32 {
        if let Some(idx) = self.free_list.pop() {
            self.nodes[idx as usize] = node;
            idx
        } else {
            let idx = self.nodes.len() as u32;
            self.nodes.push(node);
            idx
        }
    }

    #[inline(always)]
    pub fn get(&self, idx: u32) -> &SearchNode {
        &self.nodes[idx as usize]
    }

    #[inline(always)]
    pub fn get_mut(&mut self, idx: u32) -> &mut SearchNode {
        &mut self.nodes[idx as usize]
    }

    #[inline(always)]
    pub fn free(&mut self, idx: u32) -> SearchNode {
        let node = self.nodes[idx as usize];
        self.free_list.push(idx);
        node
    }
}

/// Step recorded in the search history DAG for path backtracking.
#[derive(Clone, Copy)]
pub struct HistoryStep {
    pub node_id: NodeId,
    pub from_node_id: NodeId,
    pub cost: Cost,
    pub global_edge_idx: u32,
    pub edge_idx: u16,
    pub maxspeed: f32,
    /// Predecessor index in history array (u32::MAX represents None/root).
    pub prev_idx: u32,
}

/// Reconstructed track step with optional sliced polyline points.
#[derive(Clone)]
pub struct TrackStep {
    pub node_id: NodeId,
    pub from_node_id: NodeId,
    pub cost: Cost,
    pub global_edge_idx: u32,
    pub edge_idx: u16,
    pub maxspeed: f32,
    pub sliced_points: Option<Vec<Point3D>>,
}

/// Full sequence of steps produced by an A* search pass.
#[derive(Clone)]
pub struct SearchTrack {
    pub steps: Vec<TrackStep>,
    pub total_cost: Cost,
}

const COST_GUIDE_BLOOM_WORDS: usize = 512; // 4 KiB L1-resident single-word blocked Bloom filter
const COST_GUIDE_BLOOM_WORD_MASK: usize = COST_GUIDE_BLOOM_WORDS - 1;

/// Cache-resident cost cutting guide built from Pass 0 search results.
///
/// Maps directed `(from_node_id, to_node_id)` pairs along the winning Pass 0 route to their
/// cumulative cost. Uses an L1-resident 4 KiB single-word blocked Bloom filter in front of
/// a compact power-of-two open-addressing table so negative lookups in Pass 1 exit in one load.
#[derive(Debug, Clone)]
pub struct Pass0CostGuide {
    bloom: [u64; COST_GUIDE_BLOOM_WORDS],
    table: Vec<(u64, u64, Cost)>,
    mask: usize,
    pub pass0_total_cost: Cost,
}

impl Pass0CostGuide {
    /// Creates a new guide with capacity proportional to the number of steps in the Pass 0 route.
    pub fn new(step_count: usize, pass0_total_cost: Cost) -> Self {
        let cap = (step_count * 3).next_power_of_two().max(512);
        Self {
            bloom: [0u64; COST_GUIDE_BLOOM_WORDS],
            table: vec![(0, 0, 0); cap],
            mask: cap - 1,
            pass0_total_cost,
        }
    }

    #[inline(always)]
    fn hash_pair(from_id: u64, to_id: u64) -> u64 {
        let h =
            from_id.wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ to_id.wrapping_mul(0xBF58_476D_1CE4_E5B9);
        h ^ (h >> 32)
    }

    #[inline(always)]
    fn bloom_slot(h: u64) -> (usize, u64) {
        let word = (h as usize) & COST_GUIDE_BLOOM_WORD_MASK;
        let bit1 = ((h >> 9) as u32) & 63;
        let bit2 = ((h >> 15) as u32) & 63;
        (word, (1u64 << bit1) | (1u64 << bit2))
    }

    /// Records a directed link `(from_id, to_id)` on the winning Pass 0 path with its cumulative cost.
    #[inline(always)]
    pub fn record_edge(&mut self, from_id: u64, to_id: u64, cost: Cost) {
        if from_id == 0 || to_id == 0 {
            return;
        }
        let h = Self::hash_pair(from_id, to_id);
        let (word, bits) = Self::bloom_slot(h);
        self.bloom[word] |= bits;
        let mut idx = (h as usize) & self.mask;
        loop {
            let entry = &mut self.table[idx];
            if entry.0 == 0 || (entry.0 == from_id && entry.1 == to_id) {
                *entry = (from_id, to_id, cost);
                return;
            }
            idx = (idx + 1) & self.mask;
        }
    }

    /// Retrieves cumulative cost if this directed link `(from_id, to_id)` was part of the Pass 0 route.
    #[inline(always)]
    pub fn get_cost(&self, from_id: u64, to_id: u64) -> Option<Cost> {
        if from_id == 0 || to_id == 0 {
            return None;
        }
        let h = Self::hash_pair(from_id, to_id);
        let (word, bits) = Self::bloom_slot(h);
        if (self.bloom[word] & bits) != bits {
            return None;
        }
        let mut idx = (h as usize) & self.mask;
        loop {
            let entry = self.table[idx];
            if entry.0 == from_id && entry.1 == to_id {
                return Some(entry.2);
            }
            if entry.0 == 0 {
                return None;
            }
            idx = (idx + 1) & self.mask;
        }
    }
}
