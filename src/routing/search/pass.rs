//! Single-pass A* search execution, seeding, edge expansion, and track reconstruction.

use std::collections::HashSet;
use std::sync::atomic::{AtomicBool, Ordering};

use super::polyline::{process_polyline, process_straight_edge};
use super::{
    get_node_cost, get_way_cost, AStarRouter, CostCuttingGuide, EdgeContext, GraphRef, PassConfigs,
    RoutingConfigs, SearchLimits, SearchPassParams,
};
use crate::dsl::evaluator::ProfileEvaluator;
use crate::dsl::lookups::LookupData;
use crate::dsl::parser::Profile;
use crate::error::BrouterError;
use crate::graph::matcher::MatchedWaypoint;
use crate::graph::routing_graph::{GraphEdge, NO_DESC};
use crate::graph::spatial::{self, calc_angle, distance};
use crate::rd5::micro_cache::DecodedTurnRestriction;
use crate::routing::cost::{CarKinematicModel, KinematicConfig, ModeFlags};
use crate::routing::nogo::{
    check_polyline_against_nogos, check_segment_against_nogos, InternalNogo, NogoCheckResult,
};
use crate::routing::path::{
    CrossingConfig, ElevationConfig, KinematicPrePath, PathState, StdPathCalculator,
};
use crate::routing::slicing::{
    slice_between_crosspoints, slice_from_crosspoint, slice_to_crosspoint,
};
use crate::routing::state::{
    CandidateState, EdgeState, FastHashMap, HeapItem, HistoryStep, NodePool, QuadHeap, SearchNode,
    SearchTrack, TrackStep,
};
use crate::types::{NodeId, Point2D, Point3D};

impl AStarRouter {
    pub(super) fn search_pass<'a>(
        &self,
        graph: &mut GraphRef<'_>,
        lookups: &'a LookupData,
        profile: &'a Profile,
        configs: &PassConfigs<'a>,
        params: &SearchPassParams<'a>,
        limits: &SearchLimits<'a>,
    ) -> Result<SearchTrack, BrouterError> {
        let mut ctx = SearchPassContext::new(graph, lookups, profile, configs, params);

        let total_edges = ctx.graph.total_edges;
        let mut state = SearchPassState::new(&ctx, profile, *limits, total_edges);
        state.check_abort()?;
        state.seed_pass(&ctx)?;
        state.run_search(&mut ctx)?;
        state.reconstruct_track(&ctx)
    }
}

/// Configuration and references for a single A* search pass.
pub(super) struct SearchPassContext<'a, 'g, 'r> {
    pub(super) graph: &'r mut GraphRef<'g>,
    pub(super) lookups: &'a LookupData,
    pub(super) profile: &'a Profile,
    pub(super) costs: std::sync::Arc<crate::graph::routing_graph::ProfileCostTable>,
    pub(super) node_foreign_var_count: usize,
    pub(super) node_foreign_var_0: Option<usize>,
    pub(super) start_mwp: &'a MatchedWaypoint,
    pub(super) target_mwp: &'a MatchedWaypoint,
    pub(super) start_id1: NodeId,
    pub(super) start_id2: NodeId,
    pub(super) target_id1: NodeId,
    pub(super) target_id2: NodeId,
    pub(super) air_distance_factor: f64,
    pub(super) kinematic_cfg: &'a KinematicConfig,
    pub(super) car_kinematic: Option<&'a CarKinematicModel>,
    pub(super) elev_cfg: &'a ElevationConfig,
    pub(super) crossing_cfg: CrossingConfig,
    pub(super) consider_tr: bool,
    pub(super) is_bike_mode: bool,
    pub(super) is_car_mode: bool,
    pub(super) cost_cutting: Option<CostCuttingGuide<'a>>,
    pub(super) ref_nodes: Option<&'a HashSet<NodeId>>,
    pub(super) protected_nodes: Vec<NodeId>,
    pub(super) nogos: &'a [InternalNogo],
    pub(super) start_direction: Option<f64>,
    pub(super) force_start_direction: bool,
}

impl<'a, 'g, 'r> SearchPassContext<'a, 'g, 'r> {
    #[inline(always)]
    fn routing_configs(&self) -> RoutingConfigs<'_> {
        RoutingConfigs {
            elev: self.elev_cfg,
            kinematic: self.kinematic_cfg,
            car_kinematic: self.car_kinematic,
            crossing: &self.crossing_cfg,
        }
    }

    pub(super) fn new(
        graph: &'r mut GraphRef<'g>,
        lookups: &'a LookupData,
        profile: &'a Profile,
        configs: &PassConfigs<'a>,
        params: &SearchPassParams<'a>,
    ) -> Self {
        let costs = graph.sync_profile_costs(profile, lookups);
        let start_id1 = params.start_mwp.node1.node_id();
        let start_id2 = params.start_mwp.node2.node_id();
        let target_id1 = params.target_mwp.node1.node_id();
        let target_id2 = params.target_mwp.node2.node_id();

        let crossing_cfg = CrossingConfig::from_profile(profile);
        let modes = ModeFlags::from_profile(profile);
        let consider_tr = profile.get_global_var(
            "considerTurnRestrictions",
            if modes.foot { 0.0 } else { 1.0 },
        ) != 0.0;
        let is_car_mode = modes.car;
        let is_bike_mode = modes.bike || modes.foot;

        let mut protected_nodes: Vec<u64> = Vec::with_capacity(16);
        for mut id in [target_id1, target_id2, start_id1, start_id2] {
            while let Some(&p) = graph.dead_end_parents.get(&id) {
                if p == 0 || protected_nodes.contains(&id) {
                    break;
                }
                protected_nodes.push(id);
                id = p;
            }
        }

        let f_vars = profile.node_block.foreign_var_indices();
        let node_foreign_var_count = f_vars.len();
        let node_foreign_var_0 = f_vars.into_iter().next();

        Self {
            graph,
            lookups,
            profile,
            costs,
            node_foreign_var_count,
            node_foreign_var_0,
            start_mwp: params.start_mwp,
            target_mwp: params.target_mwp,
            start_id1,
            start_id2,
            target_id1,
            target_id2,
            air_distance_factor: params.air_distance_factor,
            kinematic_cfg: configs.kinematic,
            car_kinematic: configs.car_kinematic,
            elev_cfg: configs.elev,
            crossing_cfg,
            consider_tr,
            is_bike_mode,
            is_car_mode,
            cost_cutting: params.cost_cutting,
            ref_nodes: params.ref_nodes,
            protected_nodes,
            nogos: params.nogos,
            start_direction: params.start_direction,
            force_start_direction: params.force_start_direction,
        }
    }
}

/// Mutable search state for a single A* search pass.
pub(super) struct SearchPassState<'a> {
    pub(super) evaluator: ProfileEvaluator<'a>,
    pub(super) open_set: QuadHeap,
    pub(super) node_pool: NodePool,
    pub(super) edge_heads: FastHashMap<u32, u32>,
    pub(super) closed_edges: Vec<u64>,
    pub(super) edge_states_pool: Vec<EdgeState>,
    pub(super) edge_states_free: Vec<u32>,
    pub(super) history: Vec<HistoryStep>,
    pub(super) history_free: Vec<u32>,
    pub(super) next_history_gc: usize,
    pub(super) sliced_map: FastHashMap<u32, Vec<Point3D>>,
    pub(super) poly_buf: Vec<Point3D>,
    pub(super) node_lookup_buf: Vec<i32>,
    pub(super) way_lookup_buf: Vec<i32>,
    pub(super) max_cost_limit: Option<u32>,
    pub(super) max_nodes: Option<usize>,
    pub(super) cancel: Option<&'a AtomicBool>,
    #[cfg(not(target_arch = "wasm32"))]
    pub(super) deadline: Option<std::time::Instant>,
    pub(super) final_cost: u32,
    pub(super) best_target_history: Option<u32>,
    pub(super) nodes_popped: usize,
    pub(super) last_gc_cells: usize,
}

impl<'a> SearchPassState<'a> {
    pub(super) fn new(
        ctx: &SearchPassContext<'a, '_, '_>,
        profile: &'a Profile,
        limits: SearchLimits<'a>,
        total_edges: usize,
    ) -> Self {
        let heap_cap = limits.heap_cap;
        let num_edge_words = total_edges.div_ceil(64);
        let init_history_cap = heap_cap.clamp(4_096, 65_536);
        Self {
            evaluator: ProfileEvaluator::new(profile, &ctx.lookups.way, &ctx.lookups.node),
            open_set: QuadHeap::with_capacity(heap_cap),
            node_pool: NodePool::with_capacity(heap_cap),
            edge_heads: FastHashMap::with_capacity_and_hasher(
                heap_cap.min(32_768),
                Default::default(),
            ),
            closed_edges: vec![0u64; num_edge_words],
            edge_states_pool: Vec::with_capacity(heap_cap.min(65_536)),
            edge_states_free: Vec::with_capacity(heap_cap.min(16_384)),
            history: Vec::with_capacity(init_history_cap),
            history_free: Vec::new(),
            next_history_gc: 65_536,
            sliced_map: FastHashMap::default(),
            poly_buf: Vec::with_capacity(64),
            node_lookup_buf: vec![0i32; ctx.lookups.node.names.len()],
            way_lookup_buf: vec![0i32; ctx.lookups.way.names.len()],
            max_cost_limit: limits.max_cost,
            max_nodes: limits.max_nodes,
            cancel: limits.cancel,
            #[cfg(not(target_arch = "wasm32"))]
            deadline: limits.deadline,
            final_cost: u32::MAX,
            best_target_history: None,
            nodes_popped: 0,
            last_gc_cells: ctx.graph.loaded_cell_count(),
        }
    }

    #[inline(always)]
    pub(super) fn check_abort(&self) -> Result<(), BrouterError> {
        if self.cancel.is_some_and(|flag| flag.load(Ordering::Relaxed)) {
            return Err(BrouterError::Cancelled);
        }
        #[cfg(not(target_arch = "wasm32"))]
        if self
            .deadline
            .is_some_and(|deadline| std::time::Instant::now() >= deadline)
        {
            return Err(BrouterError::Timeout);
        }
        Ok(())
    }

    #[inline(always)]
    fn alloc_history(&mut self, step: HistoryStep) -> u32 {
        if let Some(idx) = self.history_free.pop() {
            self.history[idx as usize] = step;
            idx
        } else {
            let idx = self.history.len() as u32;
            self.history.push(step);
            idx
        }
    }

    /// Marks all `HistoryStep` chains reachable from active open-set nodes, edge candidate states,
    /// sliced start/end paths, and `best_target_history`, then sweeps unreachable slots onto `history_free`.
    pub(super) fn gc_history(&mut self) -> Vec<u64> {
        let len = self.history.len();
        if len == 0 {
            return Vec::new();
        }
        let mut marked = vec![0u64; len.div_ceil(64)];
        let mut mark_chain = |mut idx: u32| {
            while idx != u32::MAX {
                let i = idx as usize;
                let w = i >> 6;
                let b = 1u64 << (i & 63);
                if (marked[w] & b) != 0 {
                    break;
                }
                marked[w] |= b;
                idx = self.history[i].prev_idx;
            }
        };

        if let Some(target_h) = self.best_target_history {
            mark_chain(target_h);
        }
        for &h_idx in self.sliced_map.keys() {
            mark_chain(h_idx);
        }
        for item in self.open_set.as_slice() {
            let sn = self.node_pool.get(item.node_idx);
            if sn.edge_idx != u32::MAX && self.is_edge_closed(sn.edge_idx) {
                continue;
            }
            mark_chain(sn.history_idx);
            if sn.edge_idx != u32::MAX {
                if let Some(es) = self.get_edge_state(sn.edge_idx) {
                    for cand in es.candidates() {
                        mark_chain(cand.history_idx);
                    }
                }
            }
        }

        self.history_free.clear();
        for idx in (0..len).rev() {
            if (marked[idx >> 6] & (1u64 << (idx & 63))) == 0 {
                self.history_free.push(idx as u32);
            }
        }
        self.next_history_gc = if self.history_free.len() < len / 4 {
            (len * 2).max(65_536)
        } else {
            len.max(65_536)
        };
        marked
    }

    #[inline(always)]
    pub(super) fn is_edge_closed(&self, edge_idx: u32) -> bool {
        let idx = edge_idx as usize;
        let word = idx >> 6;
        word < self.closed_edges.len() && (self.closed_edges[word] & (1u64 << (idx & 63))) != 0
    }

    #[inline(always)]
    pub(super) fn mark_edge_closed(&mut self, edge_idx: u32) {
        let idx = edge_idx as usize;
        let word = idx >> 6;
        if word >= self.closed_edges.len() {
            self.closed_edges.resize(word + 1, 0u64);
        }
        self.closed_edges[word] |= 1u64 << (idx & 63);
        if let Some(entry_idx) = self.edge_heads.remove(&edge_idx) {
            self.edge_states_free.push(entry_idx);
        }
    }

    #[inline(always)]
    fn get_edge_state(&self, edge_idx: u32) -> Option<&EdgeState> {
        self.edge_heads
            .get(&edge_idx)
            .map(|&entry_idx| &self.edge_states_pool[entry_idx as usize])
    }

    #[inline(always)]
    fn has_edge_state(&self, edge_idx: u32) -> bool {
        self.edge_heads.contains_key(&edge_idx)
    }

    #[inline(always)]
    pub(super) fn get_or_create_edge_state(&mut self, edge_idx: u32) -> &mut EdgeState {
        if let Some(&entry_idx) = self.edge_heads.get(&edge_idx) {
            &mut self.edge_states_pool[entry_idx as usize]
        } else if let Some(reused_idx) = self.edge_states_free.pop() {
            self.edge_states_pool[reused_idx as usize] = EdgeState::default();
            self.edge_heads.insert(edge_idx, reused_idx);
            &mut self.edge_states_pool[reused_idx as usize]
        } else {
            let new_idx = self.edge_states_pool.len() as u32;
            self.edge_states_pool.push(EdgeState::default());
            self.edge_heads.insert(edge_idx, new_idx);
            &mut self.edge_states_pool[new_idx as usize]
        }
    }

    /// Seeds the search open set from start waypoint projections and checks same-segment shortcuts.
    pub(super) fn seed_pass(&mut self, ctx: &SearchPassContext) -> Result<(), BrouterError> {
        // 1. Check if start and target are on the same segment
        let same_segment = (ctx.start_id1 == ctx.target_id1 && ctx.start_id2 == ctx.target_id2)
            || (ctx.start_id1 == ctx.target_id2 && ctx.start_id2 == ctx.target_id1);

        if same_segment {
            for &(s_id, t_id, s_node_pt) in &[
                (ctx.start_id1, ctx.start_id2, ctx.start_mwp.node1),
                (ctx.start_id2, ctx.start_id1, ctx.start_mwp.node2),
            ] {
                let edges = ctx.graph.get_edges(s_id);
                for (edge_idx, edge) in edges.iter().enumerate() {
                    if edge.target_id == t_id {
                        let Some(way_cost) =
                            get_way_cost(&ctx.costs.way_costs, edge.desc_id, edge.is_reverse)
                        else {
                            continue;
                        };
                        if way_cost.costfactor > 9998.0 {
                            continue;
                        }

                        let s_elev = ctx
                            .graph
                            .nodes
                            .get(&s_id)
                            .map(|n| n.selev)
                            .unwrap_or(i16::MIN);
                        let t_elev = ctx
                            .graph
                            .nodes
                            .get(&t_id)
                            .map(|n| n.selev)
                            .unwrap_or(i16::MIN);
                        let full_poly =
                            edge.polyline(ctx.graph, s_node_pt.lon, s_node_pt.lat, s_elev, t_elev);
                        if let Some(sliced) = slice_between_crosspoints(
                            &full_poly,
                            ctx.start_mwp.crosspoint,
                            ctx.target_mwp.crosspoint,
                        ) {
                            if sliced.len() >= 2 {
                                let nogo_res = check_polyline_against_nogos(&sliced, ctx.nogos);
                                let nogo_cost = match nogo_res {
                                    NogoCheckResult::Blocked => continue,
                                    NogoCheckResult::Pass { added_cost } => added_cost,
                                };
                                let mut path_state = PathState::default();
                                let mut path_selev = sliced[0].elev;
                                let edge_ctx = EdgeContext {
                                    crossing_class: None,
                                    old_prio: 0,
                                    prev_point: sliced[0].to_2d(),
                                    is_start: true,
                                    is_detail: false,
                                    pre_paths: &[],
                                };
                                let (mut cost, sliced_dist, _, _, _) = process_polyline(
                                    &sliced,
                                    &mut path_state,
                                    &mut path_selev,
                                    way_cost,
                                    &ctx.routing_configs(),
                                    &edge_ctx,
                                );
                                if cost == u32::MAX {
                                    continue;
                                }
                                if way_cost.istrafficbackbone {
                                    cost = 0;
                                }
                                let mut dir_penalty = 0u32;
                                if let Some(start_dir) = ctx.start_direction {
                                    let edge_dir = spatial::get_direction(
                                        sliced[0].to_2d(),
                                        sliced[1].to_2d(),
                                    );
                                    let diff =
                                        spatial::get_difference_from_direction(start_dir, edge_dir);
                                    if ctx.force_start_direction && diff > 90.0 {
                                        dir_penalty = 10_000;
                                    } else if diff > 45.0 {
                                        dir_penalty = ((diff - 45.0)
                                            * (way_cost.turncost as f64).max(50.0)
                                            / 90.0)
                                            as u32;
                                    }
                                }
                                let mut ref_penalty = 0u32;
                                if let Some(ref_nodes) = ctx.ref_nodes {
                                    if ref_nodes.contains(&s_id) && ref_nodes.contains(&t_id) {
                                        ref_penalty = sliced_dist.round().max(1.0) as u32;
                                    }
                                }
                                let cost = cost
                                    .saturating_add(nogo_cost)
                                    .saturating_add(dir_penalty)
                                    .saturating_add(ref_penalty);
                                if cost < self.final_cost {
                                    self.final_cost = cost;
                                    let h_idx = self.alloc_history(HistoryStep {
                                        node_id: 0,
                                        from_node_id: s_id,
                                        cost,
                                        global_edge_idx: edge.edge_idx,
                                        edge_idx: edge_idx as u16,
                                        maxspeed: way_cost.maxspeed,
                                        prev_idx: u32::MAX,
                                    });
                                    self.sliced_map.insert(h_idx, sliced.clone());
                                    let node_idx = self.node_pool.alloc(SearchNode {
                                        node_id: 0,
                                        from_node_id: s_id,
                                        ilon: ctx.target_mwp.crosspoint.lon,
                                        ilat: ctx.target_mwp.crosspoint.lat,
                                        cost,
                                        air_dist: 0,
                                        priority: cost,
                                        path_state,
                                        prev_lon: sliced[0].lon,
                                        prev_lat: sliced[0].lat,
                                        priority_classifier: 0,
                                        down_div: 0,
                                        up_div: 0,
                                        history_idx: h_idx,
                                        selev: 0,
                                        path_selev,
                                        last_classifier: 0,
                                        in_destination: false,
                                        can_leave_destination: false,
                                        has_tr: false,
                                        edge_idx: edge.edge_idx,
                                        rev_edge_idx: edge.rev_edge_idx,
                                        out_edges_start: 0,
                                        out_edges_count: 0,
                                        node_desc_id: NO_DESC,
                                    });
                                    self.open_set.push(HeapItem {
                                        priority: cost,
                                        node_idx,
                                    });
                                    self.best_target_history = Some(h_idx);
                                }
                            }
                        }
                    }
                }
            }
        }

        // 2. Seed start search paths
        if ctx.start_id1 == ctx.start_id2 {
            if let Some(node) = ctx.graph.nodes.get(&ctx.start_id1) {
                let air_dist = distance(
                    Point2D::new(node.ilon, node.ilat),
                    ctx.target_mwp.crosspoint,
                );
                let priority = (air_dist * ctx.air_distance_factor) as u32;

                let h_idx = self.alloc_history(HistoryStep {
                    node_id: ctx.start_id1,
                    from_node_id: 0,
                    cost: 0,
                    global_edge_idx: u32::MAX,
                    edge_idx: 0,
                    maxspeed: 0.0,
                    prev_idx: u32::MAX,
                });
                self.sliced_map
                    .insert(h_idx, vec![Point3D::new(node.ilon, node.ilat, node.selev)]);

                let (out_start, out_count) = ctx.graph.get_node_edge_slice(ctx.start_id1);
                let node_idx = self.node_pool.alloc(SearchNode {
                    node_id: ctx.start_id1,
                    from_node_id: 0,
                    ilon: node.ilon,
                    ilat: node.ilat,
                    cost: 0,
                    air_dist: air_dist as u32,
                    priority,
                    path_state: PathState::default(),
                    prev_lon: node.ilon,
                    prev_lat: node.ilat,
                    priority_classifier: 0,
                    down_div: 0,
                    up_div: 0,
                    history_idx: h_idx,
                    selev: node.selev,
                    path_selev: node.selev,
                    last_classifier: 0,
                    in_destination: false,
                    can_leave_destination: false,
                    has_tr: node.has_tr,
                    edge_idx: u32::MAX,
                    rev_edge_idx: u32::MAX,
                    out_edges_start: out_start,
                    out_edges_count: out_count,
                    node_desc_id: node.node_desc_id,
                });
                self.open_set.push(HeapItem { priority, node_idx });
            }
        } else {
            for &(s_id, t_id, s_node_pt, t_node_pt) in &[
                (
                    ctx.start_id1,
                    ctx.start_id2,
                    ctx.start_mwp.node1,
                    ctx.start_mwp.node2,
                ),
                (
                    ctx.start_id2,
                    ctx.start_id1,
                    ctx.start_mwp.node2,
                    ctx.start_mwp.node1,
                ),
            ] {
                let edges = ctx.graph.get_edges(s_id);
                for (edge_idx, edge) in edges.iter().enumerate() {
                    if edge.target_id == t_id {
                        let Some(way_cost) =
                            get_way_cost(&ctx.costs.way_costs, edge.desc_id, edge.is_reverse)
                        else {
                            continue;
                        };
                        if way_cost.costfactor > 9998.0 {
                            continue;
                        }

                        let s_node = ctx.graph.nodes.get(&s_id);
                        let t_node = ctx.graph.nodes.get(&t_id);
                        let s_elev = s_node.map(|n| n.selev).unwrap_or(i16::MIN);
                        let t_elev = t_node.map(|n| n.selev).unwrap_or(i16::MIN);
                        let full_poly =
                            edge.polyline(ctx.graph, s_node_pt.lon, s_node_pt.lat, s_elev, t_elev);
                        let sliced = slice_from_crosspoint(&full_poly, ctx.start_mwp.crosspoint);
                        if sliced.len() >= 2 {
                            let nogo_res = check_polyline_against_nogos(&sliced, ctx.nogos);
                            let nogo_cost = match nogo_res {
                                NogoCheckResult::Blocked => continue,
                                NogoCheckResult::Pass { added_cost } => added_cost,
                            };
                            let mut path_state = PathState::default();
                            let mut path_selev = sliced[0].elev;
                            let edge_ctx = EdgeContext {
                                crossing_class: None,
                                old_prio: 0,
                                prev_point: sliced[0].to_2d(),
                                is_start: true,
                                is_detail: false,
                                pre_paths: &[],
                            };
                            let (mut cost, _, _, _, penultimate_pt) = process_polyline(
                                &sliced,
                                &mut path_state,
                                &mut path_selev,
                                way_cost,
                                &ctx.routing_configs(),
                                &edge_ctx,
                            );
                            if cost == u32::MAX {
                                continue;
                            }
                            if way_cost.istrafficbackbone {
                                cost = 0;
                            }

                            let mut dir_penalty = 0u32;
                            if let Some(start_dir) = ctx.start_direction {
                                let edge_dir =
                                    spatial::get_direction(sliced[0].to_2d(), sliced[1].to_2d());
                                let diff =
                                    spatial::get_difference_from_direction(start_dir, edge_dir);
                                if ctx.force_start_direction && diff > 90.0 {
                                    dir_penalty = 10_000;
                                } else if diff > 45.0 {
                                    dir_penalty =
                                        ((diff - 45.0) * (way_cost.turncost as f64).max(50.0)
                                            / 90.0) as u32;
                                }
                            }

                            let mut total_cost =
                                cost.saturating_add(nogo_cost).saturating_add(dir_penalty);
                            if let Some(target_node) = t_node {
                                if target_node.node_desc_id != NO_DESC {
                                    let access_granted = if ctx.car_kinematic.is_some() {
                                        false
                                    } else {
                                        way_cost.nodeaccessgranted
                                    };
                                    let node_res = if ctx.node_foreign_var_count == 0
                                        || (ctx.node_foreign_var_count == 1
                                            && (way_cost.foreign_var_0 == 0.0
                                                || way_cost.foreign_var_0 == 1.0))
                                    {
                                        if let Some(&res) = get_node_cost(
                                            &ctx.costs.node_costs,
                                            target_node.node_desc_id,
                                            access_granted,
                                            way_cost.foreign_var_0 != 0.0,
                                        ) {
                                            res
                                        } else {
                                            continue;
                                        }
                                    } else if let Some(node_desc) = ctx
                                        .graph
                                        .node_descriptions
                                        .get(target_node.node_desc_id as usize)
                                    {
                                        if ctx.node_foreign_var_count > 0 {
                                            if let Some(desc_bytes) = edge.description(ctx.graph) {
                                                ctx.lookups.way.decode_into(
                                                    &mut self.way_lookup_buf,
                                                    edge.is_reverse,
                                                    desc_bytes,
                                                );
                                                self.evaluator.evaluate_way(&self.way_lookup_buf);
                                            }
                                        }
                                        ctx.lookups.node.decode_into(
                                            &mut self.node_lookup_buf,
                                            access_granted,
                                            node_desc,
                                        );
                                        self.evaluator.evaluate_node(&self.node_lookup_buf)
                                    } else {
                                        continue;
                                    };
                                    if node_res.initialcost >= 1_000_000.0 {
                                        continue;
                                    }
                                    if let Some(car_model) = ctx.car_kinematic {
                                        car_model.cut_ekin(
                                            &mut path_state.ekin,
                                            (node_res.maxspeed as f64) / 3.6,
                                        );
                                    }
                                    total_cost =
                                        total_cost.saturating_add(node_res.initialcost as u32);
                                }
                            }

                            let air_dist = distance(t_node_pt, ctx.target_mwp.crosspoint);
                            let priority = total_cost
                                .saturating_add((air_dist * ctx.air_distance_factor) as u32);

                            let (down_div, up_div) = if ctx.car_kinematic.is_some() {
                                (-1, 0)
                            } else {
                                StdPathCalculator::cost_divisors(way_cost)
                            };
                            let h_idx = self.alloc_history(HistoryStep {
                                node_id: t_id,
                                from_node_id: s_id,
                                cost: total_cost,
                                global_edge_idx: edge.edge_idx,
                                edge_idx: edge_idx as u16,
                                maxspeed: way_cost.maxspeed,
                                prev_idx: u32::MAX,
                            });
                            self.sliced_map.insert(h_idx, sliced);

                            let in_destination = (way_cost.classifiermask & 64) != 0;
                            let (out_edges_start, out_edges_count) =
                                if edge.target_edges_start == u32::MAX {
                                    ctx.graph.get_node_edge_slice(t_id)
                                } else {
                                    (edge.target_edges_start, edge.target_edges_count)
                                };

                            let node_idx = self.node_pool.alloc(SearchNode {
                                node_id: t_id,
                                from_node_id: s_id,
                                ilon: t_node_pt.lon,
                                ilat: t_node_pt.lat,
                                cost: total_cost,
                                air_dist: air_dist as u32,
                                priority,
                                path_state,
                                prev_lon: penultimate_pt.lon,
                                prev_lat: penultimate_pt.lat,
                                priority_classifier: way_cost.priorityclassifier,
                                down_div,
                                up_div,
                                history_idx: h_idx,
                                selev: t_elev,
                                path_selev,
                                last_classifier: way_cost.initialclassifier,
                                in_destination,
                                can_leave_destination: in_destination,
                                has_tr: edge.has_target_tr,
                                edge_idx: u32::MAX,
                                rev_edge_idx: u32::MAX,
                                out_edges_start,
                                out_edges_count,
                                node_desc_id: edge.target_node_desc_id,
                            });
                            self.open_set.push(HeapItem { priority, node_idx });
                        }
                    }
                }
            }
        }

        // Fallback if neither partial edge was formed
        if self.open_set.is_empty() && self.final_cost == u32::MAX {
            for &s_id in &[ctx.start_id1, ctx.start_id2] {
                if let Some(node) = ctx.graph.nodes.get(&s_id) {
                    let air_dist = distance(
                        Point2D::new(node.ilon, node.ilat),
                        ctx.target_mwp.crosspoint,
                    );
                    let priority = (air_dist * ctx.air_distance_factor) as u32;

                    let h_idx = self.alloc_history(HistoryStep {
                        node_id: s_id,
                        from_node_id: 0,
                        cost: 0,
                        global_edge_idx: u32::MAX,
                        edge_idx: 0,
                        maxspeed: 0.0,
                        prev_idx: u32::MAX,
                    });
                    self.sliced_map
                        .insert(h_idx, vec![Point3D::new(node.ilon, node.ilat, node.selev)]);

                    let (out_start, out_count) = ctx.graph.get_node_edge_slice(s_id);
                    let node_idx = self.node_pool.alloc(SearchNode {
                        node_id: s_id,
                        from_node_id: 0,
                        ilon: node.ilon,
                        ilat: node.ilat,
                        cost: 0,
                        air_dist: air_dist as u32,
                        priority,
                        path_state: PathState::default(),
                        prev_lon: node.ilon,
                        prev_lat: node.ilat,
                        priority_classifier: 0,
                        down_div: 0,
                        up_div: 0,
                        history_idx: h_idx,
                        selev: node.selev,
                        path_selev: node.selev,
                        last_classifier: 0,
                        in_destination: false,
                        can_leave_destination: false,
                        has_tr: node.has_tr,
                        edge_idx: u32::MAX,
                        rev_edge_idx: u32::MAX,
                        out_edges_start: out_start,
                        out_edges_count: out_count,
                        node_desc_id: node.node_desc_id,
                    });
                    self.open_set.push(HeapItem { priority, node_idx });
                }
            }
        }

        if self.open_set.is_empty() && self.best_target_history.is_none() {
            return Err(BrouterError::WaypointNotMapped(
                "Start nodes not found in graph".to_string(),
            ));
        }

        Ok(())
    }

    /// Ensures the expanded node's cell and 1-ring neighbor cells are loaded and its outgoing edges are finalized.
    #[inline(always)]
    fn ensure_node_ready(
        &mut self,
        ctx: &mut SearchPassContext<'a, '_, '_>,
        curr: &mut SearchNode,
    ) {
        if curr.out_edges_start != u32::MAX {
            return;
        }
        let Some(graph_mut) = ctx.graph.as_mut() else {
            return;
        };
        if !graph_mut.has_cell_provider() {
            return;
        }
        let prev_edges = graph_mut.total_edges;
        let prev_descs = graph_mut.descriptions.len();
        let prev_node_descs = graph_mut.node_descriptions.len();
        let (out_start, out_count) = graph_mut.ensure_node_finalized(curr.node_id);
        curr.out_edges_start = out_start;
        curr.out_edges_count = out_count;
        if curr.edge_idx != u32::MAX {
            if let Some(&(f_start, f_count)) = graph_mut.node_edge_offsets.get(&curr.from_node_id) {
                let f_end = f_start as usize + f_count as usize;
                for edge in &mut graph_mut.flat_edges[f_start as usize..f_end] {
                    if edge.edge_idx == curr.edge_idx {
                        edge.target_edges_start = out_start;
                        edge.target_edges_count = out_count;
                        curr.rev_edge_idx = edge.rev_edge_idx;
                        break;
                    }
                }
            }
        }
        if graph_mut.total_edges > prev_edges {
            let new_total = graph_mut.total_edges;
            let num_words = new_total.div_ceil(64);
            if self.closed_edges.len() < num_words {
                self.closed_edges.resize(num_words, 0u64);
            }
        }
        if graph_mut.descriptions.len() > prev_descs
            || graph_mut.node_descriptions.len() > prev_node_descs
        {
            ctx.costs = std::sync::Arc::default();
            ctx.costs = graph_mut.sync_profile_costs(ctx.profile, ctx.lookups);
        }
    }

    /// Executes the main priority-queue A* search loop.
    pub(super) fn run_search(
        &mut self,
        ctx: &mut SearchPassContext<'a, '_, '_>,
    ) -> Result<(), BrouterError> {
        self.check_abort()?;
        let effective_max_nodes = self
            .max_nodes
            .or_else(|| ctx.graph.has_cell_provider().then_some(12_000_000));
        let mut cands_buf: Vec<CandidateState> = Vec::with_capacity(8);
        let mut pre_paths_buf: Vec<KinematicPrePath> = Vec::with_capacity(8);
        while !self.open_set.is_empty() {
            if self.history_free.is_empty() && self.history.len() >= self.next_history_gc {
                self.gc_history();
            }
            if ctx.graph.has_cell_provider() {
                let cur_cells = ctx.graph.loaded_cell_count();
                if cur_cells >= 200 && cur_cells >= self.last_gc_cells + 100 {
                    self.gc_graph(ctx);
                    self.last_gc_cells = ctx.graph.loaded_cell_count();
                }
            }
            let Some(item) = self.open_set.pop() else {
                break;
            };
            let mut curr = self.node_pool.free(item.node_idx);
            self.nodes_popped += 1;
            if let Some(limit) = effective_max_nodes {
                if self.nodes_popped > limit {
                    return Err(BrouterError::NodeLimitExceeded(limit));
                }
            }
            if (self.nodes_popped & 1023) == 0
                && self.cancel.is_some_and(|flag| flag.load(Ordering::Relaxed))
            {
                return Err(BrouterError::Cancelled);
            }
            #[cfg(not(target_arch = "wasm32"))]
            if (self.nodes_popped & 4095) == 0
                && self
                    .deadline
                    .is_some_and(|deadline| std::time::Instant::now() >= deadline)
            {
                return Err(BrouterError::Timeout);
            }
            if curr.node_id == 0 {
                self.final_cost = curr.cost;
                self.best_target_history = Some(curr.history_idx);
                break;
            }
            if curr.priority >= self.final_cost {
                break;
            }
            if let Some(max_cost) = self.max_cost_limit {
                if ctx.air_distance_factor == 0.0 && curr.cost >= max_cost {
                    break;
                }
                if curr.cost.saturating_add(curr.air_dist) > max_cost {
                    continue;
                }
            }

            cands_buf.clear();
            if curr.edge_idx != u32::MAX {
                if self.is_edge_closed(curr.edge_idx) {
                    continue;
                }
                if let Some(edge_entry) = self.get_edge_state(curr.edge_idx) {
                    let mut dominated = false;
                    let curr_cand =
                        CandidateState::new(curr.cost, curr.path_state.ehbd, curr.path_state.ehbu);
                    for cand in edge_entry.candidates() {
                        if cand.cost < curr.cost
                            && curr_cand.is_definitely_worse_than(cand, curr.down_div, curr.up_div)
                        {
                            dominated = true;
                            break;
                        }
                    }
                    if dominated {
                        continue;
                    }
                    if ctx.car_kinematic.is_none() && edge_entry.candidates().len() > 1 {
                        cands_buf.extend_from_slice(edge_entry.candidates());
                    }
                }
                self.mark_edge_closed(curr.edge_idx);
            }

            self.ensure_node_ready(ctx, &mut curr);

            if curr.edge_idx != u32::MAX {
                // Bidirectional counterlink closure: if counterlink has no path yet and no turn restrictions, close it
                if !ctx.consider_tr
                    && curr.rev_edge_idx != u32::MAX
                    && !self.is_edge_closed(curr.rev_edge_idx)
                    && !self.has_edge_state(curr.rev_edge_idx)
                {
                    self.mark_edge_closed(curr.rev_edge_idx);
                }
            }

            // Pop cost-cutting with elevation correction
            if let Some(guide) = ctx.cost_cutting {
                if let Some(p0_link_cost) = guide.get_cost(curr.from_node_id, curr.node_id) {
                    let elev_corr = StdPathCalculator::elevation_correction(
                        curr.path_state.ehbd,
                        curr.path_state.ehbu,
                        curr.down_div,
                        curr.up_div,
                    );
                    let remaining_p0 = guide.pass0_total_cost.saturating_sub(p0_link_cost);
                    let cost_estimate = curr
                        .cost
                        .saturating_add(elev_corr)
                        .saturating_add(remaining_p0);
                    if let Some(ref mut max_cost) = self.max_cost_limit {
                        if cost_estimate < *max_cost {
                            *max_cost = cost_estimate;
                        }
                    }
                }
            }

            // Standalone target node check
            if ctx.target_id1 == ctx.target_id2
                && curr.node_id == ctx.target_id1
                && curr.cost < self.final_cost
            {
                self.final_cost = curr.cost;
                self.best_target_history = Some(curr.history_idx);
                break;
            }

            let edges = ctx
                .graph
                .get_edges_by_slice(curr.out_edges_start, curr.out_edges_count);
            if edges.is_empty() {
                continue;
            }

            // Check if curr node has turn restrictions (only if profile considers TRs and not start node)
            let curr_trs: &[DecodedTurnRestriction] =
                if ctx.consider_tr && curr.has_tr && curr.from_node_id != 0 {
                    ctx.graph
                        .turn_restrictions
                        .get(&curr.node_id)
                        .map(|v| v.as_slice())
                        .unwrap_or(&[])
                } else {
                    &[]
                };

            // Check if curr node has estimated_crossing_class (only if crossing evaluation is active)
            let crossing_class = if ctx.crossing_cfg.consider_crossing
                && curr.node_desc_id != NO_DESC
                && curr.priority_classifier >= ctx.crossing_cfg.crossing_prio_h
            {
                if let Some(nc) =
                    get_node_cost(&ctx.costs.node_costs, curr.node_desc_id, false, false)
                {
                    if nc.crossing_class > 0 {
                        Some(nc.crossing_class)
                    } else {
                        None
                    }
                } else {
                    None
                }
            } else {
                None
            };

            pre_paths_buf.clear();
            if ctx.car_kinematic.is_some() && curr.from_node_id != 0 {
                let p0 = Point2D::new(curr.prev_lon, curr.prev_lat);
                let p1 = Point2D::new(curr.ilon, curr.ilat);
                for e in edges.iter() {
                    if e.target_id == curr.from_node_id {
                        continue;
                    }
                    if let Some(wc) = get_way_cost(&ctx.costs.way_costs, e.desc_id, e.is_reverse) {
                        let p2 = if e.is_geometry_empty() {
                            Point2D::new(e.target_lon, e.target_lat)
                        } else {
                            e.fill_polyline(
                                ctx.graph,
                                &mut self.poly_buf,
                                curr.ilon,
                                curr.ilat,
                                curr.selev,
                                e.target_selev,
                            );
                            if self.poly_buf.len() >= 2 {
                                self.poly_buf[1].to_2d()
                            } else {
                                Point2D::new(e.target_lon, e.target_lat)
                            }
                        };
                        let (ang, _) = calc_angle(p0, p1, p2);
                        pre_paths_buf.push(KinematicPrePath {
                            angle: ang,
                            priorityclassifier: wc.priorityclassifier,
                            classifiermask: wc.classifiermask,
                        });
                    }
                }
            }

            for (edge_idx, edge) in edges.iter().enumerate() {
                self.relax_edge(
                    ctx,
                    &curr,
                    &cands_buf,
                    &pre_paths_buf,
                    edge_idx,
                    edge,
                    curr_trs,
                    crossing_class,
                );
            }
        }
        Ok(())
    }

    /// Evaluates and relaxes an outgoing directed edge from the currently expanded node.
    #[inline(always)]
    #[allow(clippy::too_many_arguments)]
    fn relax_edge(
        &mut self,
        ctx: &SearchPassContext,
        curr: &SearchNode,
        extra_cands: &[CandidateState],
        pre_paths: &[KinematicPrePath],
        edge_idx: usize,
        edge: &GraphEdge,
        curr_trs: &[DecodedTurnRestriction],
        crossing_class: Option<u8>,
    ) {
        // Prevent immediate backtrack / U-turn
        if curr.from_node_id != 0 && edge.target_id == curr.from_node_id {
            return;
        }

        // Fast-skip dead-end neighbors that cannot reach the destination
        if edge.is_target_dead_end
            && edge.target_id != ctx.target_id1
            && edge.target_id != ctx.target_id2
            && !ctx.protected_nodes.contains(&edge.target_id)
        {
            return;
        }

        // Fast-skip edges that have already been closed
        if self.is_edge_closed(edge.edge_idx) {
            return;
        }

        let Some(way_cost) = get_way_cost(&ctx.costs.way_costs, edge.desc_id, edge.is_reverse)
        else {
            return;
        };

        if way_cost.costfactor > 9998.0 {
            return; // forbidden way
        }

        // Initial cost on classifier change
        let new_classifier = way_cost.initialclassifier;
        let new_initial_cost = way_cost.initialcost;
        let mut classifier_cost = 0u32;
        if new_classifier != 0
            && curr.last_classifier != 0
            && new_classifier != curr.last_classifier
        {
            if new_initial_cost >= 1_000_000.0 {
                return;
            }
            classifier_cost = new_initial_cost as u32;
        }

        let is_destination = (way_cost.classifiermask & 64) != 0;
        let mut new_destination = curr.in_destination;
        let mut can_leave = curr.can_leave_destination;
        if curr.from_node_id == 0 {
            new_destination = is_destination;
            can_leave = is_destination;
        } else if is_destination {
            new_destination = true;
        } else if new_destination {
            if !can_leave {
                return;
            }
            new_destination = false;
            can_leave = false;
        }

        let mut air_dist_opt = None;
        if let Some(max_cost) = self.max_cost_limit {
            let d = spatial::distance(
                Point2D::new(edge.target_lon, edge.target_lat),
                ctx.target_mwp.crosspoint,
            ) as u32;
            if curr.cost.saturating_add(d) > max_cost {
                return;
            }
            air_dist_opt = Some(d);
        }

        let t_elev = if ctx.graph.is_resolved || edge.target_selev != i16::MIN {
            edge.target_selev
        } else {
            ctx.graph
                .nodes
                .get(&edge.target_id)
                .map(|n| n.selev)
                .unwrap_or(i16::MIN)
        };

        let is_straight = edge.is_geometry_empty();
        let prev_pt = Point2D::new(curr.prev_lon, curr.prev_lat);
        if is_straight {
            if !curr_trs.is_empty()
                && DecodedTurnRestriction::is_turn_forbidden(
                    curr_trs,
                    prev_pt,
                    Point2D::new(edge.target_lon, edge.target_lat),
                    ctx.is_bike_mode,
                    ctx.is_car_mode,
                )
            {
                return;
            }
        } else {
            edge.fill_polyline(
                ctx.graph,
                &mut self.poly_buf,
                curr.ilon,
                curr.ilat,
                curr.selev,
                t_elev,
            );
            if self.poly_buf.len() < 2 {
                return;
            }
            if !curr_trs.is_empty()
                && DecodedTurnRestriction::is_turn_forbidden(
                    curr_trs,
                    prev_pt,
                    self.poly_buf[1].to_2d(),
                    ctx.is_bike_mode,
                    ctx.is_car_mode,
                )
            {
                return;
            }
        }

        let is_target_link = (curr.node_id == ctx.target_id1 && edge.target_id == ctx.target_id2)
            || (curr.node_id == ctx.target_id2 && edge.target_id == ctx.target_id1);

        if is_target_link {
            if is_straight {
                edge.fill_polyline(
                    ctx.graph,
                    &mut self.poly_buf,
                    curr.ilon,
                    curr.ilat,
                    curr.selev,
                    t_elev,
                );
            }
            let sliced = slice_to_crosspoint(&self.poly_buf, ctx.target_mwp.crosspoint);
            if sliced.len() >= 2 {
                if let NogoCheckResult::Pass {
                    added_cost: nogo_cost,
                } = check_polyline_against_nogos(&sliced, ctx.nogos)
                {
                    let mut path_state = curr.path_state;
                    let mut path_selev = curr.path_selev;
                    let edge_ctx = EdgeContext {
                        crossing_class,
                        old_prio: curr.priority_classifier,
                        prev_point: prev_pt,
                        is_start: false,
                        is_detail: false,
                        pre_paths,
                    };
                    let (mut edge_cost, _, _, _, mut penultimate_pt) = process_polyline(
                        &sliced,
                        &mut path_state,
                        &mut path_selev,
                        way_cost,
                        &ctx.routing_configs(),
                        &edge_ctx,
                    );
                    let mut base_parent_cost = curr.cost;
                    let mut chosen_h_idx = curr.history_idx;
                    let mut valid = edge_cost != u32::MAX;
                    if valid && curr.cost == 0 && way_cost.istrafficbackbone {
                        edge_cost = 0;
                    }
                    if extra_cands.len() > 1 {
                        let mut best_combined = if valid {
                            base_parent_cost.saturating_add(edge_cost)
                        } else {
                            u32::MAX
                        };
                        for cand in extra_cands {
                            if (cand.history_idx == curr.history_idx && cand.cost == curr.cost)
                                || cand.cost >= best_combined
                            {
                                continue;
                            }
                            let cand_dest = cand.in_destination;
                            let cand_can_leave = cand.can_leave_destination;
                            if !is_destination && cand_dest && !cand_can_leave {
                                continue;
                            }
                            let mut cand_state = PathState {
                                ehbd: cand.ehbd,
                                ehbu: cand.ehbu,
                                ..Default::default()
                            };
                            let mut cand_selev = cand.path_selev;
                            let (mut cand_edge_cost, _, _, _, cand_penult) = process_polyline(
                                &sliced,
                                &mut cand_state,
                                &mut cand_selev,
                                way_cost,
                                &ctx.routing_configs(),
                                &edge_ctx,
                            );
                            if cand_edge_cost == u32::MAX {
                                continue;
                            }
                            if cand.cost == 0 && way_cost.istrafficbackbone {
                                cand_edge_cost = 0;
                            }
                            let combined = cand.cost.saturating_add(cand_edge_cost);
                            if !valid || combined < best_combined {
                                valid = true;
                                best_combined = combined;
                                base_parent_cost = cand.cost;
                                edge_cost = cand_edge_cost;
                                path_state = cand_state;
                                path_selev = cand_selev;
                                chosen_h_idx = cand.history_idx;
                                penultimate_pt = cand_penult;
                            }
                        }
                    }
                    if valid {
                        edge_cost = edge_cost
                            .saturating_add(classifier_cost)
                            .saturating_add(nogo_cost);
                        let target_cost = base_parent_cost.saturating_add(edge_cost);
                        if target_cost < self.final_cost {
                            self.final_cost = target_cost;
                            let h_idx = self.alloc_history(HistoryStep {
                                node_id: 0,
                                from_node_id: curr.node_id,
                                cost: target_cost,
                                global_edge_idx: edge.edge_idx,
                                edge_idx: edge_idx as u16,
                                maxspeed: way_cost.maxspeed,
                                prev_idx: chosen_h_idx,
                            });
                            self.sliced_map.insert(h_idx, sliced);
                            let node_idx = self.node_pool.alloc(SearchNode {
                                node_id: 0,
                                from_node_id: curr.node_id,
                                ilon: ctx.target_mwp.crosspoint.lon,
                                ilat: ctx.target_mwp.crosspoint.lat,
                                cost: target_cost,
                                air_dist: 0,
                                priority: target_cost,
                                path_state,
                                prev_lon: penultimate_pt.lon,
                                prev_lat: penultimate_pt.lat,
                                priority_classifier: curr.priority_classifier,
                                down_div: 0,
                                up_div: 0,
                                history_idx: h_idx,
                                selev: 0,
                                path_selev,
                                last_classifier: 0,
                                in_destination: false,
                                can_leave_destination: false,
                                has_tr: false,
                                edge_idx: edge.edge_idx,
                                rev_edge_idx: edge.rev_edge_idx,
                                out_edges_start: 0,
                                out_edges_count: 0,
                                node_desc_id: NO_DESC,
                            });
                            self.open_set.push(HeapItem {
                                priority: target_cost,
                                node_idx,
                            });
                            self.best_target_history = Some(h_idx);
                        }
                    }
                }
            }
        }

        let mut path_state = curr.path_state;
        let mut path_selev = curr.path_selev;
        let mut chosen_history_idx = curr.history_idx;
        let edge_ctx = EdgeContext {
            crossing_class,
            old_prio: curr.priority_classifier,
            prev_point: prev_pt,
            is_start: false,
            is_detail: false,
            pre_paths,
        };
        let routing_cfgs = ctx.routing_configs();
        let seg_dist_straight = if is_straight {
            if edge.straight_dist > 0.0 {
                edge.straight_dist as f64
            } else {
                spatial::distance(
                    Point2D::new(curr.ilon, curr.ilat),
                    Point2D::new(edge.target_lon, edge.target_lat),
                )
                .round()
                .max(1.0)
            }
        } else {
            0.0
        };
        let (nogo_cost, (mut edge_cost, edge_dist, _, _, penultimate_pt)) = if is_straight {
            let nogo_res = check_segment_against_nogos(
                Point2D::new(curr.ilon, curr.ilat),
                Point2D::new(edge.target_lon, edge.target_lat),
                ctx.nogos,
            );
            let nogo_cost = match nogo_res {
                NogoCheckResult::Blocked => return,
                NogoCheckResult::Pass { added_cost } => added_cost,
            };
            (
                nogo_cost,
                process_straight_edge(
                    Point3D::new(curr.ilon, curr.ilat, curr.selev),
                    Point3D::new(edge.target_lon, edge.target_lat, t_elev),
                    seg_dist_straight,
                    &mut path_state,
                    &mut path_selev,
                    way_cost,
                    &routing_cfgs,
                    &edge_ctx,
                ),
            )
        } else {
            let nogo_res = check_polyline_against_nogos(&self.poly_buf, ctx.nogos);
            let nogo_cost = match nogo_res {
                NogoCheckResult::Blocked => return,
                NogoCheckResult::Pass { added_cost } => added_cost,
            };
            (
                nogo_cost,
                process_polyline(
                    &self.poly_buf,
                    &mut path_state,
                    &mut path_selev,
                    way_cost,
                    &routing_cfgs,
                    &edge_ctx,
                ),
            )
        };
        if edge_cost == u32::MAX {
            return;
        }
        if curr.cost == 0 && way_cost.istrafficbackbone {
            edge_cost = 0;
        }

        // If multiple undominated elevation-hysteresis candidates exist on curr.edge_idx,
        // evaluate them and select the candidate producing the lowest total cost
        // (matching RoutingEngine.java:2257-2274).
        let mut base_parent_cost = curr.cost;
        if extra_cands.len() > 1 {
            let mut best_combined = base_parent_cost.saturating_add(edge_cost);
            for cand in extra_cands {
                if (cand.history_idx == curr.history_idx && cand.cost == curr.cost)
                    || cand.cost >= best_combined
                {
                    continue;
                }
                let mut cand_dest = cand.in_destination;
                let mut cand_can_leave = cand.can_leave_destination;
                if is_destination {
                    cand_dest = true;
                } else if cand_dest {
                    if !cand_can_leave {
                        continue;
                    }
                    cand_dest = false;
                    cand_can_leave = false;
                }
                let mut cand_state = PathState {
                    ehbd: cand.ehbd,
                    ehbu: cand.ehbu,
                    ..Default::default()
                };
                let mut cand_selev = cand.path_selev;
                let (mut cand_edge_cost, _, _, _, _) = if is_straight {
                    process_straight_edge(
                        Point3D::new(curr.ilon, curr.ilat, curr.selev),
                        Point3D::new(edge.target_lon, edge.target_lat, t_elev),
                        seg_dist_straight,
                        &mut cand_state,
                        &mut cand_selev,
                        way_cost,
                        &routing_cfgs,
                        &edge_ctx,
                    )
                } else {
                    process_polyline(
                        &self.poly_buf,
                        &mut cand_state,
                        &mut cand_selev,
                        way_cost,
                        &routing_cfgs,
                        &edge_ctx,
                    )
                };
                if cand_edge_cost == u32::MAX {
                    continue;
                }
                if cand.cost == 0 && way_cost.istrafficbackbone {
                    cand_edge_cost = 0;
                }
                let combined = cand.cost.saturating_add(cand_edge_cost);
                if combined < best_combined {
                    best_combined = combined;
                    base_parent_cost = cand.cost;
                    edge_cost = cand_edge_cost;
                    path_state = cand_state;
                    path_selev = cand_selev;
                    chosen_history_idx = cand.history_idx;
                    new_destination = cand_dest;
                    can_leave = cand_can_leave;
                }
            }
        }

        edge_cost = edge_cost
            .saturating_add(classifier_cost)
            .saturating_add(nogo_cost);

        if let Some(ref_nodes) = ctx.ref_nodes {
            let source_id = Point2D::new(curr.ilon, curr.ilat).node_id();
            let target_id = edge.target_id;
            if ref_nodes.contains(&source_id) && ref_nodes.contains(&target_id) {
                let reftrackcost = edge_dist.round().max(1.0) as u32;
                edge_cost = edge_cost.saturating_add(reftrackcost);
            }
        }

        // Check node costs for target node
        let target_desc_id = if edge.target_node_desc_id != NO_DESC {
            edge.target_node_desc_id
        } else if !ctx.graph.is_resolved {
            ctx.graph
                .nodes
                .get(&edge.target_id)
                .map(|n| n.node_desc_id)
                .unwrap_or(NO_DESC)
        } else {
            NO_DESC
        };
        if target_desc_id != NO_DESC {
            let access_granted = if ctx.car_kinematic.is_some() {
                false
            } else {
                way_cost.nodeaccessgranted
            };
            let node_res_opt = if ctx.node_foreign_var_count == 0
                || (ctx.node_foreign_var_count == 1
                    && (way_cost.foreign_var_0 == 0.0 || way_cost.foreign_var_0 == 1.0))
            {
                get_node_cost(
                    &ctx.costs.node_costs,
                    target_desc_id,
                    access_granted,
                    way_cost.foreign_var_0 != 0.0,
                )
                .copied()
            } else if ctx.node_foreign_var_count == 1 {
                if let Some(node_desc) = ctx.graph.node_descriptions.get(target_desc_id as usize) {
                    if let Some(fv_idx) = ctx.node_foreign_var_0 {
                        self.evaluator.way_vars[fv_idx] = way_cost.foreign_var_0;
                    }
                    ctx.lookups.node.decode_into(
                        &mut self.node_lookup_buf,
                        access_granted,
                        node_desc,
                    );
                    Some(self.evaluator.evaluate_node(&self.node_lookup_buf))
                } else {
                    None
                }
            } else if let Some(node_desc) = ctx.graph.node_descriptions.get(target_desc_id as usize)
            {
                if let Some(desc_bytes) = edge.description(ctx.graph) {
                    ctx.lookups.way.decode_into(
                        &mut self.way_lookup_buf,
                        edge.is_reverse,
                        desc_bytes,
                    );
                    self.evaluator.evaluate_way(&self.way_lookup_buf);
                }
                ctx.lookups
                    .node
                    .decode_into(&mut self.node_lookup_buf, access_granted, node_desc);
                Some(self.evaluator.evaluate_node(&self.node_lookup_buf))
            } else {
                None
            };
            if let Some(node_res) = node_res_opt {
                if node_res.initialcost >= 1_000_000.0 {
                    return; // blocked node
                }
                if let Some(car_model) = ctx.car_kinematic {
                    car_model.cut_ekin(&mut path_state.ekin, (node_res.maxspeed as f64) / 3.6);
                }
                edge_cost = edge_cost.saturating_add(node_res.initialcost as u32);
            }
        }

        let new_cost = base_parent_cost.saturating_add(edge_cost);
        let (down_div, up_div) = if ctx.car_kinematic.is_some() {
            (-1, 0)
        } else {
            StdPathCalculator::cost_divisors(way_cost)
        };

        if let Some(guide) = ctx.cost_cutting {
            if let Some(p0_link_cost) = guide.get_cost(curr.node_id, edge.target_id) {
                let elev_corr = StdPathCalculator::elevation_correction(
                    path_state.ehbd,
                    path_state.ehbu,
                    down_div,
                    up_div,
                );
                let remaining_p0 = guide.pass0_total_cost.saturating_sub(p0_link_cost);
                let cost_estimate = new_cost
                    .saturating_add(elev_corr)
                    .saturating_add(remaining_p0);
                if let Some(ref mut max_cost) = self.max_cost_limit {
                    if cost_estimate < *max_cost {
                        *max_cost = cost_estimate;
                    }
                }
            }
        }

        if new_cost >= self.final_cost {
            return;
        }
        if let Some(max_cost) = self.max_cost_limit {
            let d = air_dist_opt.unwrap_or_else(|| {
                spatial::distance(
                    Point2D::new(edge.target_lon, edge.target_lat),
                    ctx.target_mwp.crosspoint,
                ) as u32
            });
            if new_cost.saturating_add(d) > max_cost {
                return;
            }
            air_dist_opt = Some(d);
        }

        if self.is_edge_closed(edge.edge_idx) {
            return;
        }

        // Fast dominance check against existing candidate paths on this edge (if any exist)
        let mut new_cand = CandidateState::with_context(
            new_cost,
            path_state.ehbd,
            path_state.ehbu,
            u32::MAX,
            path_selev,
            new_destination,
            can_leave,
        );
        if let Some(&entry_idx) = self.edge_heads.get(&edge.edge_idx) {
            let edge_entry = &self.edge_states_pool[entry_idx as usize];
            let mut dominated = false;
            for cand in edge_entry.candidates() {
                if new_cand.is_definitely_worse_than(cand, down_div, up_div)
                    || (down_div >= 0
                        && new_cand.cost >= cand.cost
                        && (down_div == 0 || new_cand.ehbd >= cand.ehbd)
                        && (up_div == 0 || new_cand.ehbu >= cand.ehbu)
                        && new_cand.in_destination == cand.in_destination
                        && new_cand.can_leave_destination == cand.can_leave_destination
                        && new_cand.path_selev == cand.path_selev)
                {
                    dominated = true;
                    break;
                }
            }
            if dominated {
                return;
            }
        }

        let h_idx = self.alloc_history(HistoryStep {
            node_id: edge.target_id,
            from_node_id: curr.node_id,
            cost: new_cost,
            global_edge_idx: edge.edge_idx,
            edge_idx: edge_idx as u16,
            maxspeed: way_cost.maxspeed,
            prev_idx: chosen_history_idx,
        });
        new_cand.history_idx = h_idx;

        let edge_entry = self.get_or_create_edge_state(edge.edge_idx);
        edge_entry.retain(|cand| !cand.is_definitely_worse_than(&new_cand, down_div, up_div));

        edge_entry.push(new_cand);

        let air_dist = air_dist_opt.unwrap_or_else(|| {
            spatial::distance(
                Point2D::new(edge.target_lon, edge.target_lat),
                ctx.target_mwp.crosspoint,
            ) as u32
        });
        let priority = new_cost.saturating_add((air_dist as f64 * ctx.air_distance_factor) as u32);

        let node_idx = self.node_pool.alloc(SearchNode {
            node_id: edge.target_id,
            from_node_id: curr.node_id,
            ilon: edge.target_lon,
            ilat: edge.target_lat,
            cost: new_cost,
            air_dist,
            priority,
            path_state,
            prev_lon: penultimate_pt.lon,
            prev_lat: penultimate_pt.lat,
            priority_classifier: way_cost.priorityclassifier,
            down_div,
            up_div,
            history_idx: h_idx,
            selev: t_elev,
            path_selev,
            last_classifier: new_classifier,
            in_destination: new_destination,
            can_leave_destination: can_leave,
            has_tr: edge.has_target_tr,
            edge_idx: edge.edge_idx,
            rev_edge_idx: edge.rev_edge_idx,
            out_edges_start: edge.target_edges_start,
            out_edges_count: edge.target_edges_count,
            node_desc_id: edge.target_node_desc_id,
        });
        self.open_set.push(HeapItem { priority, node_idx });
    }

    /// Reconstructs the winning route track by backtracking through search history.
    pub(super) fn reconstruct_track(
        &self,
        _ctx: &SearchPassContext,
    ) -> Result<SearchTrack, BrouterError> {
        let Some(target_h_idx) = self.best_target_history else {
            return Err(BrouterError::RouteNotFound(
                "No path found between waypoints".to_string(),
            ));
        };

        let mut steps = Vec::new();
        let mut curr_idx = target_h_idx;
        while curr_idx != u32::MAX {
            let h = self.history[curr_idx as usize];
            let sliced = self.sliced_map.get(&curr_idx).cloned();
            steps.push(TrackStep {
                node_id: h.node_id,
                from_node_id: h.from_node_id,
                cost: h.cost,
                global_edge_idx: h.global_edge_idx,
                edge_idx: h.edge_idx,
                maxspeed: h.maxspeed,
                sliced_points: sliced,
            });
            curr_idx = h.prev_idx;
        }
        steps.reverse();

        Ok(SearchTrack {
            steps,
            total_cost: self.final_cost,
        })
    }
}
