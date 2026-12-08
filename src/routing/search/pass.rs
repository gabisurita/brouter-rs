//! Single-pass A* search execution, seeding, edge expansion, and track reconstruction.

use std::collections::HashSet;
use std::sync::atomic::{AtomicBool, Ordering};

use super::polyline::{process_polyline, SearchEdgeCtx};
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
    CandidateState, CarNodeState, EdgeTable, FastHashMap, HeapItem, HistoryStep, NodePool,
    QuadHeap, SearchNode, SearchTrack, TrackStep,
};
use crate::types::{NodeId, Point2D, Point3D};

impl AStarRouter {
    #[allow(clippy::too_many_arguments)]
    pub(super) fn search_pass<'a>(
        &self,
        graph: &mut GraphRef<'_>,
        lookups: &'a LookupData,
        profile: &'a Profile,
        configs: &PassConfigs<'a>,
        params: &SearchPassParams<'a>,
        limits: &SearchLimits<'a>,
        edge_table: &mut EdgeTable,
    ) -> Result<SearchTrack, BrouterError> {
        let mut ctx = SearchPassContext::new(graph, lookups, profile, configs, params);

        edge_table.reset(ctx.graph.total_edges);
        let mut state = SearchPassState::new(&ctx, profile, *limits, edge_table);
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
    fn way_divisors(&self, way_idx: u32) -> (i32, i32) {
        if self.car_kinematic.is_some() {
            (-1, 0)
        } else if let Some(wc) = self.costs.way_costs.get(way_idx as usize) {
            (wc.downhillcostdiv, wc.uphillcostdiv)
        } else {
            (0, 0)
        }
    }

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
pub(super) struct SearchPassState<'a, 'e> {
    pub(super) evaluator: ProfileEvaluator<'a>,
    pub(super) open_set: QuadHeap,
    pub(super) node_pool: NodePool,
    pub(super) edge_table: &'e mut EdgeTable,
    pub(super) history: Vec<HistoryStep>,
    pub(super) history_free: Vec<u32>,
    pub(super) root_from_nodes: Vec<(u32, NodeId)>,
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

// Keep history GC aggressive on wasm32 where linear memory is tightly bounded.
#[cfg(target_arch = "wasm32")]
const HISTORY_GC_MIN_THRESHOLD: usize = 65_536;

// On native desktop/server targets, HistoryStep is 24 bytes; a 4M-step threshold (~96 MiB)
// avoids repeated full mark-and-sweep passes on long routes while still bounding extreme searches.
#[cfg(not(target_arch = "wasm32"))]
const HISTORY_GC_MIN_THRESHOLD: usize = 4_194_304;

impl<'a, 'e> SearchPassState<'a, 'e> {
    pub(super) fn new(
        ctx: &SearchPassContext<'a, '_, '_>,
        profile: &'a Profile,
        limits: SearchLimits<'a>,
        edge_table: &'e mut EdgeTable,
    ) -> Self {
        let heap_cap = limits.heap_cap;
        let init_history_cap = heap_cap.clamp(4_096, 65_536);
        Self {
            evaluator: ProfileEvaluator::new(profile, &ctx.lookups.way, &ctx.lookups.node),
            open_set: QuadHeap::with_capacity(heap_cap),
            node_pool: NodePool::with_capacity(heap_cap, ctx.car_kinematic.is_some()),
            edge_table,
            history: Vec::with_capacity(init_history_cap),
            history_free: Vec::new(),
            root_from_nodes: Vec::with_capacity(4),
            next_history_gc: HISTORY_GC_MIN_THRESHOLD,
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

    #[inline(always)]
    fn alloc_root_history(&mut self, step: HistoryStep, from_node_id: NodeId) -> u32 {
        let idx = self.alloc_history(step);
        if from_node_id != 0 {
            self.root_from_nodes.push((idx, from_node_id));
        }
        idx
    }

    #[inline(always)]
    fn push_search_node(
        &mut self,
        has_car: bool,
        priority: u32,
        node: SearchNode,
        car_state: CarNodeState,
    ) {
        let node_idx = if has_car {
            self.node_pool.alloc_with_car(node, car_state)
        } else {
            self.node_pool.alloc(node)
        };
        self.open_set.push(HeapItem { priority, node_idx });
    }

    /// Marks all `HistoryStep` chains reachable from active open-set nodes, edge candidate states,
    /// sliced start/end paths, and `best_target_history`, then sweeps unreachable slots onto `history_free`.
    pub(super) fn gc_history(&mut self) -> Vec<u64> {
        let len = self.history.len();
        if len == 0 {
            return Vec::new();
        }
        let history = &self.history;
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
                idx = history[i].prev_idx;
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
            if sn.edge_idx != u32::MAX && self.edge_table.is_closed(sn.edge_idx) {
                continue;
            }
            mark_chain(sn.history_idx);
            if sn.edge_idx != u32::MAX {
                self.edge_table.for_each_candidate(sn.edge_idx, |cand| {
                    mark_chain(cand.history_idx);
                });
            }
        }

        self.history_free.clear();
        for idx in (0..len).rev() {
            if (marked[idx >> 6] & (1u64 << (idx & 63))) == 0 {
                self.history_free.push(idx as u32);
            }
        }
        self.next_history_gc = if self.history_free.len() < len / 4 {
            (len * 2).max(HISTORY_GC_MIN_THRESHOLD)
        } else {
            len.max(HISTORY_GC_MIN_THRESHOLD)
        };
        marked
    }

    #[inline(always)]
    pub(super) fn is_edge_closed(&self, edge_idx: u32) -> bool {
        self.edge_table.is_closed(edge_idx)
    }

    #[inline(always)]
    pub(super) fn mark_edge_closed(&mut self, edge_idx: u32) {
        self.edge_table.mark_closed(edge_idx);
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
                            get_way_cost(&ctx.costs.way_costs, edge.desc_id(), edge.is_reverse())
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
                                    let h_idx = self.alloc_root_history(
                                        HistoryStep {
                                            node_id: 0,
                                            cost,
                                            global_edge_idx: edge.edge_idx,
                                            edge_idx: edge_idx as u16,
                                            prev_idx: u32::MAX,
                                        },
                                        s_id,
                                    );
                                    self.sliced_map.insert(h_idx, sliced.clone());
                                    self.push_search_node(
                                        ctx.car_kinematic.is_some(),
                                        cost,
                                        SearchNode {
                                            from_node_id: s_id,
                                            ilon: ctx.target_mwp.crosspoint.lon,
                                            ilat: ctx.target_mwp.crosspoint.lat,
                                            prev_lon: sliced[0].lon,
                                            prev_lat: sliced[0].lat,
                                            cost,
                                            edge_idx: edge.edge_idx,
                                            rev_edge_idx: edge.rev_edge_idx,
                                            history_idx: h_idx,
                                            ehbd: path_state.ehbd,
                                            ehbu: path_state.ehbu,
                                            way_idx: u32::MAX,
                                            path_selev,
                                            flags: SearchNode::pack_flags(
                                                false, false, false, true,
                                            ),
                                            ..Default::default()
                                        },
                                        CarNodeState::from_path_state(&path_state),
                                    );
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

                let h_idx = self.alloc_root_history(
                    HistoryStep {
                        node_id: ctx.start_id1,
                        cost: 0,
                        global_edge_idx: u32::MAX,
                        edge_idx: 0,
                        prev_idx: u32::MAX,
                    },
                    0,
                );
                self.sliced_map
                    .insert(h_idx, vec![Point3D::new(node.ilon, node.ilat, node.selev)]);

                let (out_start, out_count) = ctx.graph.get_node_edge_slice(ctx.start_id1);
                self.push_search_node(
                    ctx.car_kinematic.is_some(),
                    priority,
                    SearchNode {
                        ilon: node.ilon,
                        ilat: node.ilat,
                        prev_lon: node.ilon,
                        prev_lat: node.ilat,
                        edge_idx: u32::MAX,
                        rev_edge_idx: u32::MAX,
                        out_edges_start: out_start,
                        history_idx: h_idx,
                        way_idx: u32::MAX,
                        out_edges_count: out_count,
                        selev: node.selev,
                        path_selev: node.selev,
                        flags: SearchNode::pack_flags(false, false, node.has_tr, false),
                        ..Default::default()
                    },
                    CarNodeState::default(),
                );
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
                            get_way_cost(&ctx.costs.way_costs, edge.desc_id(), edge.is_reverse())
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
                                                    edge.is_reverse(),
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

                            let h_idx = self.alloc_root_history(
                                HistoryStep {
                                    node_id: t_id,
                                    cost: total_cost,
                                    global_edge_idx: edge.edge_idx,
                                    edge_idx: edge_idx as u16,
                                    prev_idx: u32::MAX,
                                },
                                s_id,
                            );
                            self.sliced_map.insert(h_idx, sliced);

                            let in_destination = (way_cost.classifiermask & 64) != 0;
                            let (out_edges_start, out_edges_count) =
                                if edge.target_edges_start == u32::MAX {
                                    ctx.graph.get_node_edge_slice(t_id)
                                } else {
                                    (edge.target_edges_start, edge.target_edges_count)
                                };

                            self.push_search_node(
                                ctx.car_kinematic.is_some(),
                                priority,
                                SearchNode {
                                    from_node_id: s_id,
                                    ilon: t_node_pt.lon,
                                    ilat: t_node_pt.lat,
                                    prev_lon: penultimate_pt.lon,
                                    prev_lat: penultimate_pt.lat,
                                    cost: total_cost,
                                    edge_idx: u32::MAX,
                                    rev_edge_idx: u32::MAX,
                                    out_edges_start,
                                    history_idx: h_idx,
                                    ehbd: path_state.ehbd,
                                    ehbu: path_state.ehbu,
                                    way_idx: edge.way_idx() as u32,
                                    out_edges_count,
                                    selev: t_elev,
                                    path_selev,
                                    last_classifier: way_cost.initialclassifier,
                                    flags: SearchNode::pack_flags(
                                        in_destination,
                                        in_destination,
                                        edge.has_target_tr(),
                                        false,
                                    ),
                                },
                                CarNodeState::from_path_state(&path_state),
                            );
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

                    let h_idx = self.alloc_root_history(
                        HistoryStep {
                            node_id: s_id,
                            cost: 0,
                            global_edge_idx: u32::MAX,
                            edge_idx: 0,
                            prev_idx: u32::MAX,
                        },
                        0,
                    );
                    self.sliced_map
                        .insert(h_idx, vec![Point3D::new(node.ilon, node.ilat, node.selev)]);

                    let (out_start, out_count) = ctx.graph.get_node_edge_slice(s_id);
                    self.push_search_node(
                        ctx.car_kinematic.is_some(),
                        priority,
                        SearchNode {
                            ilon: node.ilon,
                            ilat: node.ilat,
                            prev_lon: node.ilon,
                            prev_lat: node.ilat,
                            edge_idx: u32::MAX,
                            rev_edge_idx: u32::MAX,
                            out_edges_start: out_start,
                            history_idx: h_idx,
                            way_idx: u32::MAX,
                            out_edges_count: out_count,
                            selev: node.selev,
                            path_selev: node.selev,
                            flags: SearchNode::pack_flags(false, false, node.has_tr, false),
                            ..Default::default()
                        },
                        CarNodeState::default(),
                    );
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
        let (out_start, out_count) = graph_mut.ensure_node_finalized(curr.node_id());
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
            self.edge_table.ensure_len(graph_mut.total_edges);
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
            let (mut curr, curr_car) = if ctx.car_kinematic.is_some() {
                self.node_pool.free_with_car(item.node_idx)
            } else {
                (self.node_pool.free(item.node_idx), CarNodeState::default())
            };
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
            if curr.is_target() {
                self.final_cost = curr.cost;
                self.best_target_history = Some(curr.history_idx);
                break;
            }
            if item.priority >= self.final_cost {
                break;
            }
            if let Some(max_cost) = self.max_cost_limit {
                if ctx.air_distance_factor == 0.0 && curr.cost >= max_cost {
                    break;
                }
                let air_dist = distance(
                    Point2D::new(curr.ilon, curr.ilat),
                    ctx.target_mwp.crosspoint,
                ) as u32;
                if curr.cost.saturating_add(air_dist) > max_cost {
                    continue;
                }
            }

            cands_buf.clear();
            if curr.edge_idx != u32::MAX
                && !self.edge_table.pop_check_and_close(
                    curr.edge_idx,
                    curr.cost,
                    curr.ehbd,
                    curr.ehbu,
                    || ctx.way_divisors(curr.way_idx),
                    ctx.car_kinematic.is_none(),
                    &mut cands_buf,
                )
            {
                continue;
            }

            self.ensure_node_ready(ctx, &mut curr);

            if curr.edge_idx != u32::MAX && !ctx.consider_tr && curr.rev_edge_idx != u32::MAX {
                // Bidirectional counterlink closure: if counterlink has no path yet and no turn restrictions, close it
                self.edge_table.close_if_untouched(curr.rev_edge_idx);
            }

            let curr_node_id = crate::graph::node::make_node_id(curr.ilon, curr.ilat);

            // Pop cost-cutting with elevation correction
            if let Some(guide) = ctx.cost_cutting {
                if let Some(p0_link_cost) = guide.get_cost(curr.from_node_id, curr_node_id) {
                    let (down_div, up_div) = ctx.way_divisors(curr.way_idx);
                    let elev_corr = StdPathCalculator::elevation_correction(
                        curr.ehbd, curr.ehbu, down_div, up_div,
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
                && curr_node_id == ctx.target_id1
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
                if ctx.consider_tr && curr.has_tr() && curr.from_node_id != 0 {
                    ctx.graph
                        .turn_restrictions
                        .get(&curr_node_id)
                        .map(|v| v.as_slice())
                        .unwrap_or(&[])
                } else {
                    &[]
                };

            let curr_prio = if ctx.crossing_cfg.consider_crossing || ctx.car_kinematic.is_some() {
                ctx.costs
                    .way_costs
                    .get(curr.way_idx as usize)
                    .map_or(0, |w| w.priorityclassifier)
            } else {
                0
            };

            // Check if curr node has estimated_crossing_class (only if crossing evaluation is active)
            let crossing_class = if ctx.crossing_cfg.consider_crossing
                && curr_prio >= ctx.crossing_cfg.crossing_prio_h
            {
                let node_desc_id = ctx
                    .graph
                    .nodes
                    .get(&curr_node_id)
                    .map_or(NO_DESC, |n| n.node_desc_id);
                if node_desc_id != NO_DESC {
                    get_node_cost(&ctx.costs.node_costs, node_desc_id, false, false)
                        .filter(|nc| nc.crossing_class > 0)
                        .map(|nc| nc.crossing_class)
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
                    if let Some(wc) =
                        get_way_cost(&ctx.costs.way_costs, e.desc_id(), e.is_reverse())
                    {
                        let p2 = if e.is_geometry_empty() {
                            e.target_pos()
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
                                e.target_pos()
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

            let flat_base = if ctx.graph.edge_idx_is_flat {
                curr.out_edges_start
            } else {
                u32::MAX
            };
            let way_blocked = ctx.costs.way_blocked.as_slice();
            for (edge_idx, edge) in edges.iter().enumerate() {
                // 1. Fast-skip closed edges via L2-resident 2-bit flag table BEFORE reading GraphEdge
                if flat_base != u32::MAX && self.edge_table.is_closed(flat_base + edge_idx as u32) {
                    continue;
                }

                // 2. Prevent immediate backtrack / U-turn
                if curr.from_node_id != 0 && edge.target_id == curr.from_node_id {
                    continue;
                }

                // 3. Fast-skip dead-end neighbors that cannot reach the destination
                if edge.is_target_dead_end()
                    && edge.target_id != ctx.target_id1
                    && edge.target_id != ctx.target_id2
                    && !ctx.protected_nodes.contains(&edge.target_id)
                {
                    continue;
                }

                // 4. Closed-edge check for compacted lazy graphs where edge_idx != flat_idx
                if flat_base == u32::MAX && self.edge_table.is_closed(edge.edge_idx) {
                    continue;
                }
                debug_assert!(
                    flat_base == u32::MAX || edge.edge_idx == flat_base + edge_idx as u32
                );

                // 5. Fast-skip absent/blocked ways using 1-byte table before touching WayCostResult
                let way_idx = edge.way_idx();
                if way_idx >= way_blocked.len() || way_blocked[way_idx] != 0 {
                    continue;
                }

                self.relax_edge(
                    ctx,
                    &curr,
                    curr_node_id,
                    curr_prio,
                    curr_car,
                    &cands_buf,
                    &pre_paths_buf,
                    edge_idx,
                    edge,
                    way_idx,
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
        curr_node_id: NodeId,
        curr_prio: i32,
        curr_car: CarNodeState,
        extra_cands: &[CandidateState],
        pre_paths: &[KinematicPrePath],
        edge_idx: usize,
        edge: &GraphEdge,
        way_idx: usize,
        curr_trs: &[DecodedTurnRestriction],
        crossing_class: Option<u8>,
    ) {
        let way_cost = &ctx.costs.way_costs[way_idx];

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
        let mut new_destination = curr.in_destination();
        let mut can_leave = curr.can_leave_destination();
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

        let target_pos = edge.target_pos();
        let mut air_dist_opt = None;
        if let Some(max_cost) = self.max_cost_limit {
            let d = spatial::distance(target_pos, ctx.target_mwp.crosspoint) as u32;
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
        let is_target_link = (curr_node_id == ctx.target_id1 && edge.target_id == ctx.target_id2)
            || (curr_node_id == ctx.target_id2 && edge.target_id == ctx.target_id1);
        let use_fast_search = !is_target_link && ctx.car_kinematic.is_none();

        let s_pt = Point3D::new(curr.ilon, curr.ilat, curr.selev);
        let t_pt = Point3D::new(target_pos.lon, target_pos.lat, t_elev);

        let mut ehbd = curr.ehbd;
        let mut ehbu = curr.ehbu;
        let mut car_state = curr_car;
        let mut path_selev = curr.path_selev;
        let mut chosen_history_idx = curr.history_idx;
        let seg_dist_straight = if is_straight {
            let precomputed = edge.straight_dist();
            if precomputed > 0.0 {
                precomputed
            } else {
                spatial::distance(s_pt.to_2d(), target_pos).round().max(1.0)
            }
        } else {
            0.0
        };

        let search_ctx = SearchEdgeCtx {
            s_pt,
            t_pt,
            way_cost,
            elev_cfg: ctx.elev_cfg,
            crossing_cfg: &ctx.crossing_cfg,
            crossing_class,
            old_prio: curr_prio,
            prev_point: prev_pt,
            nogos: ctx.nogos,
            curr_trs,
            is_bike_mode: ctx.is_bike_mode,
            is_car_mode: ctx.is_car_mode,
        };

        let (nogo_cost, mut edge_cost, edge_dist, penultimate_pt) = if use_fast_search {
            if is_straight {
                if !curr_trs.is_empty()
                    && DecodedTurnRestriction::is_turn_forbidden(
                        curr_trs,
                        prev_pt,
                        target_pos,
                        ctx.is_bike_mode,
                        ctx.is_car_mode,
                    )
                {
                    return;
                }
                let nogo_cost = if !ctx.nogos.is_empty() {
                    match check_segment_against_nogos(s_pt.to_2d(), target_pos, ctx.nogos) {
                        NogoCheckResult::Blocked => return,
                        NogoCheckResult::Pass { added_cost } => added_cost,
                    }
                } else {
                    0
                };
                let cost = search_ctx.process_straight(
                    seg_dist_straight,
                    &mut ehbd,
                    &mut ehbu,
                    &mut path_selev,
                );
                (nogo_cost, cost, seg_dist_straight, s_pt.to_2d())
            } else {
                let geom = edge.geometry(ctx.graph);
                let Some((cost, dist, nogo_cost, penult)) = search_ctx.process_curved(
                    geom,
                    edge.is_reverse(),
                    &mut ehbd,
                    &mut ehbu,
                    &mut path_selev,
                    &mut self.poly_buf,
                ) else {
                    return;
                };
                (nogo_cost, cost, dist, penult)
            }
        } else {
            if is_straight {
                if !curr_trs.is_empty()
                    && DecodedTurnRestriction::is_turn_forbidden(
                        curr_trs,
                        prev_pt,
                        target_pos,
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
                        let mut target_state = curr_car.to_path_state(curr.ehbd, curr.ehbu);
                        let mut target_selev = curr.path_selev;
                        let edge_ctx = EdgeContext {
                            crossing_class,
                            old_prio: curr_prio,
                            prev_point: prev_pt,
                            is_start: false,
                            is_detail: false,
                            pre_paths,
                        };
                        let (mut t_edge_cost, _, _, _, mut penultimate_pt) = process_polyline(
                            &sliced,
                            &mut target_state,
                            &mut target_selev,
                            way_cost,
                            &ctx.routing_configs(),
                            &edge_ctx,
                        );
                        let mut base_parent_cost = curr.cost;
                        let mut chosen_h_idx = curr.history_idx;
                        let mut valid = t_edge_cost != u32::MAX;
                        if valid && curr.cost == 0 && way_cost.istrafficbackbone {
                            t_edge_cost = 0;
                        }
                        if extra_cands.len() > 1 {
                            let mut best_combined = if valid {
                                base_parent_cost.saturating_add(t_edge_cost)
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
                                    t_edge_cost = cand_edge_cost;
                                    target_state = cand_state;
                                    target_selev = cand_selev;
                                    chosen_h_idx = cand.history_idx;
                                    penultimate_pt = cand_penult;
                                }
                            }
                        }
                        if valid {
                            t_edge_cost = t_edge_cost
                                .saturating_add(classifier_cost)
                                .saturating_add(nogo_cost);
                            let target_cost = base_parent_cost.saturating_add(t_edge_cost);
                            if target_cost < self.final_cost {
                                self.final_cost = target_cost;
                                let h_idx = self.alloc_history(HistoryStep {
                                    node_id: 0,
                                    cost: target_cost,
                                    global_edge_idx: edge.edge_idx,
                                    edge_idx: edge_idx as u16,
                                    prev_idx: chosen_h_idx,
                                });
                                self.sliced_map.insert(h_idx, sliced);
                                self.push_search_node(
                                    ctx.car_kinematic.is_some(),
                                    target_cost,
                                    SearchNode {
                                        from_node_id: curr_node_id,
                                        ilon: ctx.target_mwp.crosspoint.lon,
                                        ilat: ctx.target_mwp.crosspoint.lat,
                                        prev_lon: penultimate_pt.lon,
                                        prev_lat: penultimate_pt.lat,
                                        cost: target_cost,
                                        edge_idx: edge.edge_idx,
                                        rev_edge_idx: edge.rev_edge_idx,
                                        history_idx: h_idx,
                                        ehbd: target_state.ehbd,
                                        ehbu: target_state.ehbu,
                                        way_idx: curr.way_idx,
                                        path_selev: target_selev,
                                        flags: SearchNode::pack_flags(false, false, false, true),
                                        ..Default::default()
                                    },
                                    CarNodeState::from_path_state(&target_state),
                                );
                                self.best_target_history = Some(h_idx);
                            }
                        }
                    }
                }
            }

            let edge_ctx = EdgeContext {
                crossing_class,
                old_prio: curr_prio,
                prev_point: prev_pt,
                is_start: false,
                is_detail: false,
                pre_paths,
            };
            let routing_cfgs = ctx.routing_configs();
            let straight_pts = [s_pt, t_pt];
            let poly: &[Point3D] = if is_straight {
                &straight_pts
            } else {
                &self.poly_buf
            };
            let nc = match check_polyline_against_nogos(poly, ctx.nogos) {
                NogoCheckResult::Blocked => return,
                NogoCheckResult::Pass { added_cost } => added_cost,
            };
            let mut path_state = car_state.to_path_state(ehbd, ehbu);
            let (ec, ed, _, _, penult) = process_polyline(
                poly,
                &mut path_state,
                &mut path_selev,
                way_cost,
                &routing_cfgs,
                &edge_ctx,
            );
            ehbd = path_state.ehbd;
            ehbu = path_state.ehbu;
            car_state = CarNodeState::from_path_state(&path_state);
            (nc, ec, ed, penult)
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
                let mut cand_ehbd = cand.ehbd;
                let mut cand_ehbu = cand.ehbu;
                let mut cand_selev = cand.path_selev;
                let cand_search_ctx = SearchEdgeCtx {
                    nogos: &[],
                    curr_trs: &[],
                    ..search_ctx
                };
                let mut cand_edge_cost = if use_fast_search {
                    if is_straight {
                        cand_search_ctx.process_straight(
                            seg_dist_straight,
                            &mut cand_ehbd,
                            &mut cand_ehbu,
                            &mut cand_selev,
                        )
                    } else {
                        let geom = edge.geometry(ctx.graph);
                        let Some((c, _, _, _)) = cand_search_ctx.process_curved(
                            geom,
                            edge.is_reverse(),
                            &mut cand_ehbd,
                            &mut cand_ehbu,
                            &mut cand_selev,
                            &mut self.poly_buf,
                        ) else {
                            continue;
                        };
                        c
                    }
                } else {
                    let edge_ctx = EdgeContext {
                        crossing_class,
                        old_prio: curr_prio,
                        prev_point: prev_pt,
                        is_start: false,
                        is_detail: false,
                        pre_paths,
                    };
                    let routing_cfgs = ctx.routing_configs();
                    let straight_pts = [s_pt, t_pt];
                    let poly: &[Point3D] = if is_straight {
                        &straight_pts
                    } else {
                        &self.poly_buf
                    };
                    let mut cand_state = PathState {
                        ehbd: cand_ehbd,
                        ehbu: cand_ehbu,
                        ..Default::default()
                    };
                    let c = process_polyline(
                        poly,
                        &mut cand_state,
                        &mut cand_selev,
                        way_cost,
                        &routing_cfgs,
                        &edge_ctx,
                    )
                    .0;
                    cand_ehbd = cand_state.ehbd;
                    cand_ehbu = cand_state.ehbu;
                    c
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
                    ehbd = cand_ehbd;
                    ehbu = cand_ehbu;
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
            let target_id = edge.target_id;
            if ref_nodes.contains(&curr_node_id) && ref_nodes.contains(&target_id) {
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
                        edge.is_reverse(),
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
                    car_model.cut_ekin(&mut car_state.ekin, (node_res.maxspeed as f64) / 3.6);
                }
                edge_cost = edge_cost.saturating_add(node_res.initialcost as u32);
            }
        }

        let new_cost = base_parent_cost.saturating_add(edge_cost);
        let (down_div, up_div) = if ctx.car_kinematic.is_some() {
            (-1, 0)
        } else {
            (way_cost.downhillcostdiv, way_cost.uphillcostdiv)
        };

        if let Some(guide) = ctx.cost_cutting {
            if let Some(p0_link_cost) = guide.get_cost(curr_node_id, edge.target_id) {
                let elev_corr =
                    StdPathCalculator::elevation_correction(ehbd, ehbu, down_div, up_div);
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
            let d = air_dist_opt
                .unwrap_or_else(|| spatial::distance(target_pos, ctx.target_mwp.crosspoint) as u32);
            if new_cost.saturating_add(d) > max_cost {
                return;
            }
            air_dist_opt = Some(d);
        }

        // Fast dominance check against existing candidate paths on this edge (if any exist)
        let edge_slot = self.edge_table.open_slot(edge.edge_idx);
        let mut new_cand = CandidateState::with_context(
            new_cost,
            ehbd,
            ehbu,
            u32::MAX,
            path_selev,
            new_destination,
            can_leave,
        );
        if edge_slot != 0
            && self
                .edge_table
                .is_dominated_at_slot(edge_slot, &new_cand, down_div, up_div)
        {
            return;
        }

        let h_idx = self.alloc_history(HistoryStep {
            node_id: edge.target_id,
            cost: new_cost,
            global_edge_idx: edge.edge_idx,
            edge_idx: edge_idx as u16,
            prev_idx: chosen_history_idx,
        });
        new_cand.history_idx = h_idx;

        self.edge_table
            .insert_at_slot(edge.edge_idx, edge_slot, new_cand, down_div, up_div);

        let priority = if ctx.air_distance_factor == 0.0 {
            new_cost
        } else {
            let air_dist = air_dist_opt
                .unwrap_or_else(|| spatial::distance(target_pos, ctx.target_mwp.crosspoint) as u32);
            new_cost.saturating_add((air_dist as f64 * ctx.air_distance_factor) as u32)
        };

        self.push_search_node(
            ctx.car_kinematic.is_some(),
            priority,
            SearchNode {
                from_node_id: curr_node_id,
                ilon: target_pos.lon,
                ilat: target_pos.lat,
                prev_lon: penultimate_pt.lon,
                prev_lat: penultimate_pt.lat,
                cost: new_cost,
                edge_idx: edge.edge_idx,
                rev_edge_idx: edge.rev_edge_idx,
                out_edges_start: edge.target_edges_start,
                history_idx: h_idx,
                ehbd,
                ehbu,
                way_idx: way_idx as u32,
                out_edges_count: edge.target_edges_count,
                selev: t_elev,
                path_selev,
                last_classifier: new_classifier,
                flags: SearchNode::pack_flags(
                    new_destination,
                    can_leave,
                    edge.has_target_tr(),
                    false,
                ),
            },
            car_state,
        );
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
            let from_node_id = if h.prev_idx != u32::MAX {
                self.history[h.prev_idx as usize].node_id
            } else {
                self.root_from_nodes
                    .iter()
                    .find(|&&(idx, _)| idx == curr_idx)
                    .map_or(0, |&(_, id)| id)
            };
            let sliced = self.sliced_map.get(&curr_idx).cloned();
            steps.push(TrackStep {
                node_id: h.node_id,
                from_node_id,
                cost: h.cost,
                global_edge_idx: h.global_edge_idx,
                edge_idx: h.edge_idx,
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
