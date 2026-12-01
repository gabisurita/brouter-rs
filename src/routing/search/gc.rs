//! Graph garbage collection and frontier pruning during lazy on-demand search.

use super::get_way_cost;
use super::pass::{SearchPassContext, SearchPassState};
use crate::graph::fast_map::{FastHashMap, FastHashSet};
use crate::graph::routing_graph::NO_DESC;
use crate::graph::spatial;
use crate::types::Point2D;

impl<'a> SearchPassState<'a> {
    /// Prunes settled interior nodes and edges that can no longer participate in a valid path to the target.
    ///
    /// Matches Java BRouter's `OsmNodesMap.collectOutreachers` + `canEscape`:
    /// 1. Forward BFS from open-set nodes and unloaded cell-border stubs along unclosed passable in-bound edges.
    /// 2. Backward BFS from unfinalized frontier nodes and target endpoints through finalized predecessors.
    /// 3. Retains only `fwd_visited ∩ bwd_visited`, unfinalized frontier nodes, and active `HistoryStep` chains.
    pub(super) fn gc_graph(&mut self, ctx: &mut SearchPassContext<'a, '_, '_>) {
        if !ctx.graph.has_cell_provider() {
            return;
        }
        let marked_history = self.gc_history();

        let pass1_bound = if ctx.air_distance_factor == 0.0 {
            self.max_cost_limit.and_then(|max_cost| {
                self.open_set
                    .as_slice()
                    .iter()
                    .map(|item| self.node_pool.get(item.node_idx))
                    .filter(|sn| sn.edge_idx == u32::MAX || !self.is_edge_closed(sn.edge_idx))
                    .map(|sn| sn.cost)
                    .min()
                    .map(|min_c| (min_c, max_cost))
            })
        } else {
            None
        };

        let target_cp = ctx.target_mwp.crosspoint;
        let in_cost_bound = |ilon: i32, ilat: i32| -> bool {
            if let Some((min_cost, max_cost)) = pass1_bound {
                let d = spatial::distance(Point2D::new(ilon, ilat), target_cp) as u32;
                min_cost.saturating_add(d) <= max_cost
            } else {
                true
            }
        };

        let mut fwd_finalized_idx: FastHashMap<u64, u32> = FastHashMap::default();
        let mut fwd_finalized_nodes: Vec<u64> = Vec::new();
        let mut rev_head: Vec<u32> = Vec::new();
        let mut rev_edges: Vec<(u32, u32)> = Vec::new();
        let mut exit_seeds: Vec<u32> = Vec::new();
        let mut fwd_unfinalized: FastHashSet<u64> = FastHashSet::default();
        let mut fwd_queue: Vec<u64> = Vec::new();

        let enqueue_finalized = |u_id: u64,
                                 fwd_finalized_idx: &mut FastHashMap<u64, u32>,
                                 fwd_finalized_nodes: &mut Vec<u64>,
                                 rev_head: &mut Vec<u32>,
                                 fwd_queue: &mut Vec<u64>|
         -> u32 {
            if let Some(&idx) = fwd_finalized_idx.get(&u_id) {
                idx
            } else {
                let idx = fwd_finalized_nodes.len() as u32;
                fwd_finalized_idx.insert(u_id, idx);
                fwd_finalized_nodes.push(u_id);
                rev_head.push(u32::MAX);
                fwd_queue.push(u_id);
                idx
            }
        };

        for item in self.open_set.as_slice() {
            let sn = self.node_pool.get(item.node_idx);
            if sn.node_id == 0 || (sn.edge_idx != u32::MAX && self.is_edge_closed(sn.edge_idx)) {
                continue;
            }
            if pass1_bound
                .is_some_and(|(_, max_cost)| sn.cost.saturating_add(sn.air_dist) > max_cost)
            {
                continue;
            }
            let u_id = sn.node_id;
            if ctx.graph.node_edge_offsets.contains_key(&u_id) {
                enqueue_finalized(
                    u_id,
                    &mut fwd_finalized_idx,
                    &mut fwd_finalized_nodes,
                    &mut rev_head,
                    &mut fwd_queue,
                );
            } else if fwd_unfinalized.insert(u_id) {
                fwd_queue.push(u_id);
            }
        }

        for &u_id in ctx.graph.edges.keys() {
            let pos = crate::graph::node::unpack_node_id(u_id);
            if !ctx.graph.is_cell_checked_at_microdeg(pos.lon, pos.lat)
                && in_cost_bound(pos.lon, pos.lat)
                && fwd_unfinalized.insert(u_id)
            {
                fwd_queue.push(u_id);
            }
        }

        while let Some(u_id) = fwd_queue.pop() {
            if let Some(&(start, count)) = ctx.graph.node_edge_offsets.get(&u_id) {
                let u_idx = fwd_finalized_idx[&u_id];
                if u_id == ctx.target_id1 || u_id == ctx.target_id2 {
                    exit_seeds.push(u_idx);
                }
                let edges = &ctx.graph.flat_edges[start as usize..start as usize + count as usize];
                for e in edges {
                    if self.is_edge_closed(e.edge_idx) {
                        continue;
                    }
                    if e.is_target_dead_end
                        && e.target_id != ctx.target_id1
                        && e.target_id != ctx.target_id2
                        && !ctx.protected_nodes.contains(&e.target_id)
                    {
                        continue;
                    }
                    if e.desc_id != NO_DESC
                        && get_way_cost(&ctx.costs.way_costs, e.desc_id, e.is_reverse)
                            .is_none_or(|wc| wc.costfactor > 9998.0)
                    {
                        continue;
                    }
                    if !in_cost_bound(e.target_lon, e.target_lat) {
                        continue;
                    }
                    let t_id = e.target_id;
                    if t_id == ctx.target_id1 || t_id == ctx.target_id2 {
                        exit_seeds.push(u_idx);
                    }
                    if !ctx.graph.node_edge_offsets.contains_key(&t_id) {
                        exit_seeds.push(u_idx);
                        if fwd_unfinalized.insert(t_id) {
                            fwd_queue.push(t_id);
                        }
                    } else {
                        let t_idx = enqueue_finalized(
                            t_id,
                            &mut fwd_finalized_idx,
                            &mut fwd_finalized_nodes,
                            &mut rev_head,
                            &mut fwd_queue,
                        );
                        let rev_e_idx = rev_edges.len() as u32;
                        rev_edges.push((u_idx, rev_head[t_idx as usize]));
                        rev_head[t_idx as usize] = rev_e_idx;
                    }
                }
            } else if let Some(edges) = ctx.graph.edges.get(&u_id) {
                for e in edges {
                    if !in_cost_bound(e.target_lon, e.target_lat) {
                        continue;
                    }
                    let t_id = e.target_id;
                    if ctx.graph.node_edge_offsets.contains_key(&t_id) {
                        enqueue_finalized(
                            t_id,
                            &mut fwd_finalized_idx,
                            &mut fwd_finalized_nodes,
                            &mut rev_head,
                            &mut fwd_queue,
                        );
                    } else if fwd_unfinalized.insert(t_id) {
                        fwd_queue.push(t_id);
                    }
                }
            }
        }

        let mut bwd_visited = vec![0u64; fwd_finalized_nodes.len().div_ceil(64)];
        let mut bwd_queue: Vec<u32> = Vec::with_capacity(exit_seeds.len());
        for u_idx in exit_seeds {
            let w = (u_idx as usize) >> 6;
            let b = 1u64 << (u_idx & 63);
            if (bwd_visited[w] & b) == 0 {
                bwd_visited[w] |= b;
                bwd_queue.push(u_idx);
            }
        }
        while let Some(v_idx) = bwd_queue.pop() {
            let mut cur = rev_head[v_idx as usize];
            while cur != u32::MAX {
                let (u_idx, next) = rev_edges[cur as usize];
                let w = (u_idx as usize) >> 6;
                let b = 1u64 << (u_idx & 63);
                if (bwd_visited[w] & b) == 0 {
                    bwd_visited[w] |= b;
                    bwd_queue.push(u_idx);
                }
                cur = next;
            }
        }

        let mut keep_nodes: FastHashSet<u64> = FastHashSet::default();
        let mut frontier_cells: FastHashSet<(i32, i32)> = FastHashSet::default();
        let mut keep_with_cell = |u_id: u64| {
            if u_id != 0 {
                keep_nodes.insert(u_id);
                let pos = crate::graph::node::unpack_node_id(u_id);
                if let Some(cell) = ctx.graph.cell_coords_at_microdeg(pos.lon, pos.lat) {
                    frontier_cells.insert(cell);
                }
            }
        };

        for (u_idx, &u_id) in fwd_finalized_nodes.iter().enumerate() {
            if (bwd_visited[u_idx >> 6] & (1u64 << (u_idx & 63))) != 0 {
                keep_with_cell(u_id);
            }
        }
        for &u_id in &fwd_unfinalized {
            keep_with_cell(u_id);
        }
        for id in [ctx.target_id1, ctx.target_id2] {
            keep_with_cell(id);
        }
        for id in [ctx.start_id1, ctx.start_id2]
            .into_iter()
            .chain(ctx.protected_nodes.iter().copied())
        {
            if id != 0 {
                keep_nodes.insert(id);
            }
        }

        for &u_id in ctx.graph.edges.keys() {
            let pos = crate::graph::node::unpack_node_id(u_id);
            if ctx
                .graph
                .cell_coords_at_microdeg(pos.lon, pos.lat)
                .is_some_and(|cell| frontier_cells.contains(&cell))
                && in_cost_bound(pos.lon, pos.lat)
            {
                keep_nodes.insert(u_id);
            }
        }

        for (idx, h) in self.history.iter().enumerate() {
            if (marked_history[idx >> 6] & (1u64 << (idx & 63))) != 0 {
                if h.node_id != 0 {
                    keep_nodes.insert(h.node_id);
                }
                if h.from_node_id != 0 {
                    keep_nodes.insert(h.from_node_id);
                }
            }
        }

        let mut frontier_edges_to_close: Vec<u32> = Vec::new();
        for &u_id in &keep_nodes {
            if let Some(&(start, count)) = ctx.graph.node_edge_offsets.get(&u_id) {
                let edges = &ctx.graph.flat_edges[start as usize..start as usize + count as usize];
                for e in edges {
                    if !keep_nodes.contains(&e.target_id) && !self.is_edge_closed(e.edge_idx) {
                        frontier_edges_to_close.push(e.edge_idx);
                    }
                }
            }
        }
        for edge_idx in frontier_edges_to_close {
            self.mark_edge_closed(edge_idx);
        }

        if let Some(graph_mut) = ctx.graph.as_mut() {
            graph_mut.compact_live_nodes(&mut keep_nodes, &frontier_cells);
        }

        let mut drained_items = Vec::with_capacity(self.open_set.len());
        self.open_set.drain_all(&mut drained_items);
        let mut live_edge_idxs: FastHashSet<u32> = FastHashSet::default();
        for item in drained_items {
            let sn_copy = *self.node_pool.get(item.node_idx);
            let keep = if sn_copy.node_id == 0 {
                true
            } else {
                let edge_open =
                    sn_copy.edge_idx == u32::MAX || !self.is_edge_closed(sn_copy.edge_idx);
                let bound_ok = !pass1_bound.is_some_and(|(_, max_cost)| {
                    sn_copy.cost.saturating_add(sn_copy.air_dist) > max_cost
                });
                edge_open && bound_ok && keep_nodes.contains(&sn_copy.node_id)
            };
            if keep {
                if sn_copy.node_id != 0 {
                    let (new_start, new_count) = ctx
                        .graph
                        .node_edge_offsets
                        .get(&sn_copy.node_id)
                        .copied()
                        .unwrap_or((u32::MAX, 0));
                    let sn = self.node_pool.get_mut(item.node_idx);
                    sn.out_edges_start = new_start;
                    sn.out_edges_count = new_count;
                }
                if sn_copy.edge_idx != u32::MAX {
                    live_edge_idxs.insert(sn_copy.edge_idx);
                }
                self.open_set.push(item);
            } else {
                self.node_pool.free(item.node_idx);
            }
        }

        let edge_states_free = &mut self.edge_states_free;
        self.edge_heads.retain(|edge_idx, &mut entry_idx| {
            if live_edge_idxs.contains(edge_idx) {
                true
            } else {
                edge_states_free.push(entry_idx);
                false
            }
        });
    }
}
