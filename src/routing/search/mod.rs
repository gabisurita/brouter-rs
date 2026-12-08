//! Rust implementation corresponding to:
//! - Java class: `btools.router.RoutingEngine`
//! - Java source: `https://github.com/abrensch/brouter/blob/master/brouter-core/src/main/java/btools/router/RoutingEngine.java`
//! - Java class: `btools.router.OsmPath`
//! - Java source: `https://github.com/abrensch/brouter/blob/master/brouter-core/src/main/java/btools/router/OsmPath.java`
//! - Java class: `btools.router.OsmPathElement`
//! - Java source: `https://github.com/abrensch/brouter/blob/master/brouter-core/src/main/java/btools/router/OsmPathElement.java`
//!
//! # Summary
//! 2-pass guided A* routing search with dynamic cost-cutting, elevation hysteresis,
//! kinematic speed/power modeling, and GeoJSON route generation.

use std::collections::HashSet;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

use super::cost::{CarKinematicModel, KinematicConfig};
use super::nogo::{clean_nogos, InternalNogo, NogoArea};
use super::path::{CrossingConfig, ElevationConfig, KinematicPrePath};
use super::state::{FastHashMap, Pass0CostGuide};
use crate::dsl::evaluator::ProfileEvaluator;
use crate::dsl::lookups::LookupData;
use crate::dsl::parser::Profile;
use crate::error::BrouterError;
use crate::graph::matcher::MatchedWaypoint;
use crate::graph::routing_graph::{RoutingGraph, SnapRequest, NO_DESC};
use crate::graph::spatial::{self, calc_angle, distance};
use crate::types::{Cost, NodeId, Point2D};

pub use super::track::{post_elevation_check, RoutePoint, RouteResult, MESSAGES_HEADER};
pub use super::voice::{TransportMode, VoiceHint, VoiceHintProcessor, WayMessage};

mod gc;
mod pass;
mod polyline;
mod retrack;
mod roundtrip;

use retrack::{finalize_raw_leg, make_beeline_hint, RawLeg};
pub use roundtrip::{build_round_trip_waypoints, RoundTripOptions};

/// Extended routing options for multi-waypoint queries (`RoutingParamCollector`).
#[derive(Debug, Clone, Default)]
pub struct RoutingOptions<'a> {
    pub alternative_idx: usize,
    pub nogos: &'a [NogoArea],
    pub start_direction: Option<f64>,
    pub force_start_direction: bool,
    pub turn_instruction_mode: Option<i32>,
    pub direct_legs: &'a [bool],
    /// Optional cancellation flag checked periodically during search.
    pub cancel: Option<&'a AtomicBool>,
    /// Optional maximum number of popped A* nodes per search pass.
    pub max_nodes: Option<usize>,
    /// Optional wall-clock timeout for the full route computation (ignored on `wasm32`).
    pub timeout: Option<Duration>,
}

impl<'a> RoutingOptions<'a> {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn alternative_idx(mut self, alternative_idx: usize) -> Self {
        self.alternative_idx = alternative_idx;
        self
    }

    pub fn nogos(mut self, nogos: &'a [NogoArea]) -> Self {
        self.nogos = nogos;
        self
    }

    pub fn start_direction(mut self, start_direction: Option<f64>) -> Self {
        self.start_direction = start_direction;
        self
    }

    pub fn force_start_direction(mut self, force_start_direction: bool) -> Self {
        self.force_start_direction = force_start_direction;
        self
    }

    pub fn turn_instruction_mode(mut self, turn_instruction_mode: Option<i32>) -> Self {
        self.turn_instruction_mode = turn_instruction_mode;
        self
    }

    pub fn direct_legs(mut self, direct_legs: &'a [bool]) -> Self {
        self.direct_legs = direct_legs;
        self
    }

    pub fn cancel(mut self, cancel: Option<&'a AtomicBool>) -> Self {
        self.cancel = cancel;
        self
    }

    pub fn max_nodes(mut self, max_nodes: Option<usize>) -> Self {
        self.max_nodes = max_nodes;
        self
    }

    pub fn timeout(mut self, timeout: Option<Duration>) -> Self {
        self.timeout = timeout;
        self
    }
}

/// Named parameters for computing a route with [`AStarRouter::route`].
pub struct RouteRequest<'a, G = &'a mut RoutingGraph> {
    pub graph: G,
    pub lookups: &'a LookupData,
    pub profile: &'a Profile,
    pub waypoints: &'a [(f64, f64)],
    pub options: RoutingOptions<'a>,
}

impl<'a, G> RouteRequest<'a, G> {
    pub fn new(
        graph: G,
        lookups: &'a LookupData,
        profile: &'a Profile,
        waypoints: &'a [(f64, f64)],
    ) -> Self {
        Self {
            graph,
            lookups,
            profile,
            waypoints,
            options: RoutingOptions::default(),
        }
    }

    pub fn options(mut self, options: RoutingOptions<'a>) -> Self {
        self.options = options;
        self
    }

    pub fn alternative_idx(mut self, alternative_idx: usize) -> Self {
        self.options.alternative_idx = alternative_idx;
        self
    }

    pub fn nogos(mut self, nogos: &'a [NogoArea]) -> Self {
        self.options.nogos = nogos;
        self
    }

    pub fn start_direction(mut self, start_direction: Option<f64>) -> Self {
        self.options.start_direction = start_direction;
        self
    }

    pub fn force_start_direction(mut self, force_start_direction: bool) -> Self {
        self.options.force_start_direction = force_start_direction;
        self
    }

    pub fn turn_instruction_mode(mut self, turn_instruction_mode: Option<i32>) -> Self {
        self.options.turn_instruction_mode = turn_instruction_mode;
        self
    }

    pub fn direct_legs(mut self, direct_legs: &'a [bool]) -> Self {
        self.options.direct_legs = direct_legs;
        self
    }

    pub fn cancel(mut self, cancel: Option<&'a AtomicBool>) -> Self {
        self.options.cancel = cancel;
        self
    }

    pub fn max_nodes(mut self, max_nodes: Option<usize>) -> Self {
        self.options.max_nodes = max_nodes;
        self
    }

    pub fn timeout(mut self, timeout: Option<Duration>) -> Self {
        self.options.timeout = timeout;
        self
    }
}

/// Fluent query builder returned by [`AStarRouter::query`].
pub struct RouteQuery<'r, 'a, G> {
    router: &'r AStarRouter,
    request: RouteRequest<'a, G>,
}

impl<'r, 'a, G: Into<GraphRef<'a>>> RouteQuery<'r, 'a, G> {
    pub fn options(mut self, options: RoutingOptions<'a>) -> Self {
        self.request.options = options;
        self
    }

    pub fn alternative_idx(mut self, alternative_idx: usize) -> Self {
        self.request.options.alternative_idx = alternative_idx;
        self
    }

    pub fn nogos(mut self, nogos: &'a [NogoArea]) -> Self {
        self.request.options.nogos = nogos;
        self
    }

    pub fn start_direction(mut self, start_direction: Option<f64>) -> Self {
        self.request.options.start_direction = start_direction;
        self
    }

    pub fn force_start_direction(mut self, force_start_direction: bool) -> Self {
        self.request.options.force_start_direction = force_start_direction;
        self
    }

    pub fn turn_instruction_mode(mut self, turn_instruction_mode: Option<i32>) -> Self {
        self.request.options.turn_instruction_mode = turn_instruction_mode;
        self
    }

    pub fn direct_legs(mut self, direct_legs: &'a [bool]) -> Self {
        self.request.options.direct_legs = direct_legs;
        self
    }

    pub fn cancel(mut self, cancel: Option<&'a AtomicBool>) -> Self {
        self.request.options.cancel = cancel;
        self
    }

    pub fn max_nodes(mut self, max_nodes: Option<usize>) -> Self {
        self.request.options.max_nodes = max_nodes;
        self
    }

    pub fn timeout(mut self, timeout: Option<Duration>) -> Self {
        self.request.options.timeout = timeout;
        self
    }

    pub fn compute(self) -> Result<RouteResult, BrouterError> {
        self.router.route(self.request)
    }
}

/// A* router engine implementing 2-pass guided search.
#[derive(Default)]
pub struct AStarRouter {
    pub kinematic_cfg: KinematicConfig,
    pub elev_cfg: ElevationConfig,
}

pub type CostCuttingGuide<'a> = &'a Pass0CostGuide;

/// Configuration bundle for edge cost and physics evaluation.
#[derive(Clone, Copy)]
pub struct RoutingConfigs<'a> {
    pub elev: &'a ElevationConfig,
    pub kinematic: &'a KinematicConfig,
    pub car_kinematic: Option<&'a CarKinematicModel>,
    pub crossing: &'a CrossingConfig,
}

/// Context of the preceding path step when entering an edge.
#[derive(Clone, Copy, Debug)]
pub struct EdgeContext<'a> {
    pub crossing_class: Option<u8>,
    pub old_prio: i32,
    pub prev_point: Point2D,
    pub is_start: bool,
    pub is_detail: bool,
    pub pre_paths: &'a [KinematicPrePath],
}

/// Reference wrapper supporting both shared preloaded graphs and mutable lazy-loaded graphs.
pub enum GraphRef<'a> {
    Shared(&'a RoutingGraph),
    Mutable(&'a mut RoutingGraph),
}

impl<'a> From<&'a RoutingGraph> for GraphRef<'a> {
    #[inline(always)]
    fn from(graph: &'a RoutingGraph) -> Self {
        Self::Shared(graph)
    }
}

impl<'a> From<&'a mut RoutingGraph> for GraphRef<'a> {
    #[inline(always)]
    fn from(graph: &'a mut RoutingGraph) -> Self {
        Self::Mutable(graph)
    }
}

impl<'a> std::ops::Deref for GraphRef<'a> {
    type Target = RoutingGraph;
    #[inline(always)]
    fn deref(&self) -> &RoutingGraph {
        match self {
            Self::Shared(g) => g,
            Self::Mutable(g) => g,
        }
    }
}

impl<'a> GraphRef<'a> {
    #[inline(always)]
    pub fn as_mut(&mut self) -> Option<&mut RoutingGraph> {
        match self {
            Self::Shared(_) => None,
            Self::Mutable(g) => Some(*g),
        }
    }

    /// Snaps a geographic coordinate described by [`SnapRequest`] to the nearest accessible road edge,
    /// using lazy on-demand cell loading when [`GraphRef::Mutable`] is held.
    #[inline]
    pub fn snap(
        &mut self,
        req: SnapRequest<'_>,
        evaluator: &mut ProfileEvaluator,
        lookups: &LookupData,
    ) -> Option<MatchedWaypoint> {
        match self {
            Self::Shared(g) => g.snap(req, evaluator, lookups),
            Self::Mutable(g) => g.snap_lazy(req, evaluator, lookups),
        }
    }
}

/// Kinematic and elevation configuration bundle for a search pass.
#[derive(Clone, Copy)]
pub struct PassConfigs<'a> {
    pub kinematic: &'a KinematicConfig,
    pub car_kinematic: Option<&'a CarKinematicModel>,
    pub elev: &'a ElevationConfig,
}

/// Waypoint and heuristics parameters for a search pass.
pub struct SearchPassParams<'a> {
    pub start_mwp: &'a MatchedWaypoint,
    pub target_mwp: &'a MatchedWaypoint,
    pub air_distance_factor: f64,
    pub cost_cutting: Option<CostCuttingGuide<'a>>,
    pub ref_nodes: Option<&'a HashSet<NodeId>>,
    pub nogos: &'a [InternalNogo],
    pub start_direction: Option<f64>,
    pub force_start_direction: bool,
}

/// Shared cancellation and resource-limit control passed through legs and search passes.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct SearchControl<'a> {
    pub(super) cancel: Option<&'a AtomicBool>,
    pub(super) max_nodes: Option<usize>,
    #[cfg(not(target_arch = "wasm32"))]
    pub(super) deadline: Option<std::time::Instant>,
}

impl<'a> SearchControl<'a> {
    pub(super) fn from_options(options: &RoutingOptions<'a>) -> Self {
        #[cfg(not(target_arch = "wasm32"))]
        let deadline = options.timeout.map(|d| {
            std::time::Instant::now()
                .checked_add(d)
                .unwrap_or_else(std::time::Instant::now)
        });
        Self {
            cancel: options.cancel,
            max_nodes: options.max_nodes,
            #[cfg(not(target_arch = "wasm32"))]
            deadline,
        }
    }

    #[inline(always)]
    pub(super) fn check_cancelled(&self) -> Result<(), BrouterError> {
        if self.cancel.is_some_and(|flag| flag.load(Ordering::Relaxed)) {
            return Err(BrouterError::Cancelled);
        }
        Ok(())
    }

    #[inline(always)]
    pub(super) fn check_timeout(&self) -> Result<(), BrouterError> {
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
    pub(super) fn check_abort(&self) -> Result<(), BrouterError> {
        self.check_cancelled()?;
        self.check_timeout()
    }
}

/// Resource and termination bounds for a search pass.
#[derive(Clone, Copy, Debug)]
pub struct SearchLimits<'a> {
    pub max_cost: Option<Cost>,
    pub heap_cap: usize,
    pub max_nodes: Option<usize>,
    pub cancel: Option<&'a AtomicBool>,
    #[cfg(not(target_arch = "wasm32"))]
    pub deadline: Option<std::time::Instant>,
}

impl<'a> SearchLimits<'a> {
    pub(super) fn new(max_cost: Option<Cost>, heap_cap: usize, control: SearchControl<'a>) -> Self {
        Self {
            max_cost,
            heap_cap,
            max_nodes: control.max_nodes,
            cancel: control.cancel,
            #[cfg(not(target_arch = "wasm32"))]
            deadline: control.deadline,
        }
    }
}

/// Retrieves pre-evaluated way costs for a given description ID and direction.
#[inline(always)]
fn get_way_cost(
    cached_way_costs: &[crate::dsl::evaluator::WayCostResult],
    desc_id: u32,
    is_reverse: bool,
) -> Option<&crate::dsl::evaluator::WayCostResult> {
    if desc_id == NO_DESC {
        None
    } else {
        let idx = ((desc_id as usize) << 1) | (is_reverse as usize);
        cached_way_costs.get(idx)
    }
}

/// Retrieves pre-evaluated node costs for a given node description ID, access permission, and foreign var state.
#[inline(always)]
fn get_node_cost(
    cached_node_costs: &[crate::dsl::evaluator::NodeCostResult],
    node_desc_id: u32,
    access_granted: bool,
    foreign_var_0_one: bool,
) -> Option<&crate::dsl::evaluator::NodeCostResult> {
    if node_desc_id == NO_DESC {
        None
    } else {
        let idx = ((node_desc_id as usize) << 2)
            | ((foreign_var_0_one as usize) << 1)
            | (access_granted as usize);
        cached_node_costs.get(idx)
    }
}

impl AStarRouter {
    pub fn new() -> Self {
        Self::default()
    }

    /// Computes a route for a [`RouteRequest`], supporting both shared (`&RoutingGraph`)
    /// and lazy on-demand (`&mut RoutingGraph`) graphs.
    pub fn route<'a, G: Into<GraphRef<'a>>>(
        &self,
        request: RouteRequest<'a, G>,
    ) -> Result<RouteResult, BrouterError> {
        let mut gref = request.graph.into();
        self.route_with_graph_ref(
            &mut gref,
            request.lookups,
            request.profile,
            request.waypoints,
            &request.options,
        )
    }

    /// Starts a fluent [`RouteQuery`] builder for the given graph, lookups, profile, and waypoints.
    pub fn query<'r, 'a, G: Into<GraphRef<'a>>>(
        &'r self,
        graph: G,
        lookups: &'a LookupData,
        profile: &'a Profile,
        waypoints: &'a [(f64, f64)],
    ) -> RouteQuery<'r, 'a, G> {
        RouteQuery {
            router: self,
            request: RouteRequest::new(graph, lookups, profile, waypoints),
        }
    }

    /// Computes a route across `waypoints` using an existing [`GraphRef`].
    pub fn route_with_graph_ref(
        &self,
        graph: &mut GraphRef<'_>,
        lookups: &LookupData,
        profile: &Profile,
        waypoints: &[(f64, f64)],
        options: &RoutingOptions<'_>,
    ) -> Result<RouteResult, BrouterError> {
        if waypoints.len() < 2 {
            return Err(BrouterError::InvalidInput(
                "At least two waypoints required for routing".to_string(),
            ));
        }
        let control = SearchControl::from_options(options);
        control.check_abort()?;
        let timode = options
            .turn_instruction_mode
            .unwrap_or_else(|| profile.get_global_var("turnInstructionMode", 0.0) as i32);
        let kinematic_cfg = KinematicConfig::from_profile(profile);
        let correct_via_points = profile.get_global_var("correctMisplacedViaPoints", 0.0) != 0.0;
        let via_corr_dist = profile.get_global_var("correctMisplacedViaPointsDistance", 0.0) as f64;

        let mut legs: Vec<RawLeg> = Vec::with_capacity(waypoints.len() - 1);
        for i in 0..waypoints.len() - 1 {
            control.check_abort()?;
            let is_direct = options.direct_legs.get(i).copied().unwrap_or(false);
            let leg = if is_direct {
                self.find_beeline_leg(waypoints[i], waypoints[i + 1], &kinematic_cfg, timode)
            } else {
                let leg_start_dir = if i == 0 {
                    options.start_direction
                } else {
                    None
                };
                self.route_leg_raw(
                    graph,
                    lookups,
                    profile,
                    waypoints[i],
                    waypoints[i + 1],
                    options.alternative_idx,
                    options.nogos,
                    leg_start_dir,
                    options.force_start_direction && i == 0,
                    timode,
                    control,
                )?
            };
            legs.push(leg);
        }

        let mut iter = legs.into_iter();
        let mut merged = iter.next().ok_or_else(|| {
            BrouterError::InvalidInput("Cannot merge empty route legs".to_string())
        })?;
        let mut beeline_hints = Vec::new();
        if merged.is_beeline && timode > 0 {
            if let Some(bh) = make_beeline_hint(&merged.result, 0) {
                beeline_hints.push(bh);
            }
        }

        for mut next in iter {
            if correct_via_points && !merged.is_beeline && !next.is_beeline {
                if let Some(trim_count) = merged
                    .result
                    .snap_path_connection_trim(&mut next.result, via_corr_dist)
                {
                    let kept_len = merged.result.points.len();
                    merged.raw_selevs.truncate(kept_len);
                    merged.detours_by_track_idx.retain(|&idx, _| idx < kept_len);
                    if next.raw_selevs.len() >= trim_count {
                        next.raw_selevs.drain(0..trim_count);
                    }
                    let mut shifted = FastHashMap::default();
                    for (idx, v) in next.detours_by_track_idx.drain() {
                        if idx >= trim_count {
                            shifted.insert(idx - trim_count, v);
                        }
                    }
                    next.detours_by_track_idx = shifted;
                }
            }

            let our_size = merged.result.points.len();
            let skip_count = match (merged.result.points.last(), next.result.points.first()) {
                (Some(last), Some(first))
                    if (last.lon - first.lon).abs() < 1e-5
                        && (last.lat - first.lat).abs() < 1e-5 =>
                {
                    1usize
                }
                _ => 0usize,
            };
            let idx_offset = our_size.saturating_sub(skip_count);

            if next.is_beeline && timode > 0 {
                if let Some(bh) = make_beeline_hint(&next.result, idx_offset) {
                    beeline_hints.push(bh);
                }
            }
            if !merged.is_beeline
                && !next.is_beeline
                && skip_count == 1
                && our_size >= 2
                && next.result.points.len() >= 2
            {
                let p0 = Point2D::new(
                    spatial::lon_to_ilon(merged.result.points[our_size - 2].lon),
                    spatial::lat_to_ilat(merged.result.points[our_size - 2].lat),
                );
                let p1 = Point2D::new(
                    spatial::lon_to_ilon(merged.result.points[our_size - 1].lon),
                    spatial::lat_to_ilat(merged.result.points[our_size - 1].lat),
                );
                let p2 = Point2D::new(
                    spatial::lon_to_ilon(next.result.points[1].lon),
                    spatial::lat_to_ilat(next.result.points[1].lat),
                );
                let (ang, _) = calc_angle(p0, p1, p2);
                if let Some(Some(ref mut next_first_msg)) = next.result.messages.get_mut(1) {
                    next_first_msg.turnangle = ang as f32;
                }
                let p1_node_id = p1.node_id();
                if timode > 0
                    && !merged.detours_by_track_idx.contains_key(&idx_offset)
                    && !next.detours_by_track_idx.contains_key(&0)
                    && graph.nodes.contains_key(&p1_node_id)
                {
                    let costs = graph.sync_profile_costs(profile, lookups);
                    let from_node = &graph.nodes[&p1_node_id];
                    let mut junction_detours = Vec::new();
                    let mut tmp_poly = Vec::new();
                    for e in graph.get_edges(p1_node_id) {
                        if e.target_id == p0.node_id() || e.target_id == p2.node_id() {
                            continue;
                        }
                        let p_cand = if e.is_geometry_empty() {
                            e.target_pos()
                        } else {
                            e.fill_polyline(
                                graph,
                                &mut tmp_poly,
                                from_node.ilon,
                                from_node.ilat,
                                from_node.selev,
                                e.target_selev,
                            );
                            if tmp_poly.len() >= 2 {
                                tmp_poly[1].to_2d()
                            } else {
                                e.target_pos()
                            }
                        };
                        if p_cand == p0 || p_cand == p2 {
                            continue;
                        }
                        if let Some(wc) =
                            get_way_cost(&costs.way_costs, e.desc_id(), e.is_reverse())
                        {
                            if wc.priorityclassifier > 0
                                || wc.costfactor < 9999.0
                                || (wc.classifiermask & 1) != 0
                            {
                                let (bad_ang, _) = calc_angle(p0, p1, p_cand);
                                if (bad_ang - ang).abs() < 0.5
                                    && distance(p1, p2) <= distance(p1, p_cand) + 1.0
                                {
                                    continue;
                                }
                                let alt_dist = distance(p1, p_cand).round().max(1.0) as i32;
                                junction_detours.push(WayMessage {
                                    linkdist: alt_dist,
                                    costfactor: wc.costfactor,
                                    priorityclassifier: wc.priorityclassifier,
                                    classifiermask: wc.classifiermask,
                                    turnangle: bad_ang as f32,
                                    ..Default::default()
                                });
                            }
                        }
                    }
                    if !junction_detours.is_empty() {
                        merged
                            .detours_by_track_idx
                            .insert(idx_offset, junction_detours);
                    }
                }
            }

            let next_is_beeline = next.is_beeline;
            merged.result.append(next.result);
            merged
                .raw_selevs
                .extend(next.raw_selevs.into_iter().skip(skip_count));
            for (idx, v) in next.detours_by_track_idx {
                merged.detours_by_track_idx.insert(idx + idx_offset, v);
            }
            merged.is_beeline = next_is_beeline;
        }

        Ok(finalize_raw_leg(
            merged,
            graph,
            profile,
            timode,
            beeline_hints,
            true,
            Some(&kinematic_cfg),
        ))
    }

    fn find_beeline_leg(
        &self,
        start: (f64, f64),
        target: (f64, f64),
        kinematic_cfg: &KinematicConfig,
        timode: i32,
    ) -> RawLeg {
        let start_pt = Point2D::new(spatial::lon_to_ilon(start.0), spatial::lat_to_ilat(start.1));
        let target_pt = Point2D::new(
            spatial::lon_to_ilon(target.0),
            spatial::lat_to_ilat(target.1),
        );
        let dist_m = distance(start_pt, target_pt).round().max(1.0);
        let (speed, energy) =
            kinematic_cfg.compute_speed_and_energy(dist_m, 0.0, kinematic_cfg.max_speed);
        let time_s = if speed > 0.0 {
            (dist_m / speed) as f32
        } else {
            1.0
        };
        let energy_j = energy.max(0.0) as f32;
        let cost = dist_m as u32;

        let msg = WayMessage {
            linkdist: dist_m as i32,
            costfactor: 1.0,
            way_key_values: "beeline=yes".to_string(),
            lon: target_pt.lon,
            lat: target_pt.lat,
            ele: 0,
            time: time_s,
            energy: energy_j,
            ..Default::default()
        };

        RawLeg {
            result: RouteResult {
                total_distance_m: dist_m,
                total_time_s: time_s,
                total_energy_j: energy_j,
                total_cost: cost,
                filtered_ascend_m: 0.0,
                plain_ascend_m: 0.0,
                points: vec![
                    RoutePoint {
                        lon: start.0,
                        lat: start.1,
                        elevation_m: 0.0,
                        distance_from_start_m: 0.0,
                        time_from_start_s: 0.0,
                        energy_j: 0.0,
                        cost: 0,
                    },
                    RoutePoint {
                        lon: target.0,
                        lat: target.1,
                        elevation_m: 0.0,
                        distance_from_start_m: dist_m,
                        time_from_start_s: time_s,
                        energy_j,
                        cost,
                    },
                ],
                messages: vec![None, Some(msg)],
                voice_hints: Vec::new(),
                turn_instruction_mode: timode,
            },
            raw_selevs: vec![0, 0],
            detours_by_track_idx: FastHashMap::default(),
            is_beeline: true,
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub fn route_leg_ref(
        &self,
        graph: &mut GraphRef<'_>,
        lookups: &LookupData,
        profile: &Profile,
        start: (f64, f64),
        target: (f64, f64),
        alternative_idx: usize,
        nogos: &[NogoArea],
        start_direction: Option<f64>,
        force_start_direction: bool,
        turn_instruction_mode: i32,
    ) -> Result<RouteResult, BrouterError> {
        let raw = self.route_leg_raw(
            graph,
            lookups,
            profile,
            start,
            target,
            alternative_idx,
            nogos,
            start_direction,
            force_start_direction,
            turn_instruction_mode,
            SearchControl::default(),
        )?;
        Ok(finalize_raw_leg(
            raw,
            graph,
            profile,
            turn_instruction_mode,
            Vec::new(),
            false,
            None,
        ))
    }

    #[allow(clippy::too_many_arguments)]
    fn route_leg_raw(
        &self,
        graph: &mut GraphRef<'_>,
        lookups: &LookupData,
        profile: &Profile,
        start: (f64, f64),
        target: (f64, f64),
        alternative_idx: usize,
        nogos: &[NogoArea],
        start_direction: Option<f64>,
        force_start_direction: bool,
        turn_instruction_mode: i32,
        control: SearchControl<'_>,
    ) -> Result<RawLeg, BrouterError> {
        control.check_abort()?;
        let (start_lon, start_lat) = start;
        let (target_lon, target_lat) = target;
        let mut evaluator = ProfileEvaluator::new(profile, &lookups.way, &lookups.node);

        // 1. Snap waypoints
        if let Some(g_mut) = graph.as_mut() {
            if g_mut.has_cell_provider() && !g_mut.loaded_cells.is_empty() {
                g_mut.reset_for_pass([0, 0, 0, 0]);
            }
        }
        let start_pt = Point2D::new(
            spatial::lon_to_ilon(start_lon),
            spatial::lat_to_ilat(start_lat),
        );
        let target_pt = Point2D::new(
            spatial::lon_to_ilon(target_lon),
            spatial::lat_to_ilat(target_lat),
        );
        let dir_start_to_target =
            start_direction.unwrap_or_else(|| spatial::get_direction(start_pt, target_pt));
        let dir_target_to_start = spatial::get_direction(target_pt, start_pt);

        let radii: &[f64] = if graph.has_cell_provider() {
            &[250.0, 1_500.0, 10_000.0]
        } else {
            &[250.0, 10_000.0]
        };

        let start_mwp = radii
            .iter()
            .find_map(|&r| {
                graph.snap(
                    SnapRequest::new("from", start_lon, start_lat, r)
                        .with_direction(dir_start_to_target),
                    &mut evaluator,
                    lookups,
                )
            })
            .ok_or_else(|| {
                BrouterError::WaypointNotMapped(
                    "Start position could not be mapped to graph".to_string(),
                )
            })?;

        let target_mwp = radii
            .iter()
            .find_map(|&r| {
                graph.snap(
                    SnapRequest::new("to", target_lon, target_lat, r)
                        .with_direction(dir_target_to_start),
                    &mut evaluator,
                    lookups,
                )
            })
            .ok_or_else(|| {
                BrouterError::WaypointNotMapped(
                    "Target position could not be mapped to graph".to_string(),
                )
            })?;

        let endpoint_ids = [
            start_mwp.node1.node_id(),
            start_mwp.node2.node_id(),
            target_mwp.node1.node_id(),
            target_mwp.node2.node_id(),
        ];
        if let Some(g_mut) = graph.as_mut() {
            if g_mut.has_cell_provider() {
                g_mut.spatial_grid.clear();
                g_mut.spatial_grid.shrink_to_fit();
                for id in endpoint_ids {
                    if id != 0 {
                        g_mut.ensure_node_finalized(id);
                    }
                }
            }
        }

        let cleaned_nogos = clean_nogos(
            nogos,
            &[
                start_mwp.crosspoint,
                target_mwp.crosspoint,
                start_pt,
                target_pt,
            ],
        );

        let kinematic_cfg = KinematicConfig::from_profile(profile);
        let car_kinematic_cfg = CarKinematicModel::from_profile(profile);
        let elev_cfg = ElevationConfig::from_profile(profile);

        let pass1_coeff = profile.get_global_var("pass1coefficient", 1.5) as f64;
        let pass2_coeff = profile.get_global_var("pass2coefficient", 0.0) as f64;

        let air_dist_km = distance(start_mwp.crosspoint, target_mwp.crosspoint) / 1000.0;
        let heap_cap = if air_dist_km < 1.0 {
            1_024
        } else if air_dist_km < 5.0 {
            4_096
        } else if air_dist_km < 25.0 {
            32_768
        } else {
            262_144
        };

        let pass_configs = PassConfigs {
            kinematic: &kinematic_cfg,
            car_kinematic: car_kinematic_cfg.as_ref(),
            elev: &elev_cfg,
        };

        let mut ref_nodes: HashSet<NodeId> = HashSet::new();
        let mut target_result = None;

        let mut edge_table = crate::routing::state::EdgeTable::new(graph.total_edges, heap_cap);
        for alt in 0..=alternative_idx {
            control.check_abort()?;
            if alt > 0 {
                if let Some(g_mut) = graph.as_mut() {
                    if g_mut.has_cell_provider() {
                        g_mut.reset_for_pass(endpoint_ids);
                    }
                }
            }
            let ref_param = if alt > 0 { Some(&ref_nodes) } else { None };

            // 2. Run Pass 0 (fast initial search with pass1coefficient)
            let pass0_params = SearchPassParams {
                start_mwp: &start_mwp,
                target_mwp: &target_mwp,
                air_distance_factor: pass1_coeff,
                cost_cutting: None,
                ref_nodes: ref_param,
                nogos: &cleaned_nogos,
                start_direction,
                force_start_direction,
            };
            let pass0_limits = SearchLimits::new(None, heap_cap, control);
            let pass0_track = self.search_pass(
                graph,
                lookups,
                profile,
                &pass_configs,
                &pass0_params,
                &pass0_limits,
                &mut edge_table,
            )?;

            let winning_track = if pass2_coeff >= 0.0 {
                control.check_abort()?;
                if let Some(g_mut) = graph.as_mut() {
                    if g_mut.has_cell_provider() {
                        g_mut.reset_for_pass(endpoint_ids);
                    }
                }
                let mut cost_guide =
                    Pass0CostGuide::new(pass0_track.steps.len(), pass0_track.total_cost);
                for step in &pass0_track.steps {
                    cost_guide.record_edge(step.from_node_id, step.node_id, step.cost);
                }

                let cost_cutting_threshold = Some(pass0_track.total_cost.saturating_add(5000));

                let pass1_params = SearchPassParams {
                    start_mwp: &start_mwp,
                    target_mwp: &target_mwp,
                    air_distance_factor: pass2_coeff,
                    cost_cutting: Some(&cost_guide),
                    ref_nodes: ref_param,
                    nogos: &cleaned_nogos,
                    start_direction,
                    force_start_direction,
                };
                let pass1_limits = SearchLimits::new(cost_cutting_threshold, heap_cap, control);
                let pass1_res = self.search_pass(
                    graph,
                    lookups,
                    profile,
                    &pass_configs,
                    &pass1_params,
                    &pass1_limits,
                    &mut edge_table,
                );

                match pass1_res {
                    Ok(pass1_track) => {
                        if pass1_track.total_cost <= pass0_track.total_cost {
                            pass1_track
                        } else {
                            pass0_track
                        }
                    }
                    Err(BrouterError::Cancelled) => return Err(BrouterError::Cancelled),
                    Err(BrouterError::Timeout) => return Err(BrouterError::Timeout),
                    Err(_) => pass0_track,
                }
            } else {
                pass0_track
            };

            if let Some(g_mut) = graph.as_mut() {
                if g_mut.has_cell_provider() {
                    let missing_any = winning_track.steps.iter().any(|step| {
                        (step.from_node_id != 0
                            && !g_mut.node_edge_offsets.contains_key(&step.from_node_id))
                            || (step.node_id != 0
                                && !g_mut.node_edge_offsets.contains_key(&step.node_id))
                    });
                    if missing_any {
                        g_mut.reset_for_pass(endpoint_ids);
                    }
                    for step in &winning_track.steps {
                        if step.from_node_id != 0 {
                            g_mut.ensure_node_finalized(step.from_node_id);
                        }
                        if step.node_id != 0 {
                            g_mut.ensure_node_finalized(step.node_id);
                        }
                    }
                }
            }

            let costs = graph.sync_profile_costs(profile, lookups);

            // 3. Run Pass 2 (re-tracking): walk the winning path, decode geometry, evaluate kinematics
            let raw_leg = self.retrack_path(
                graph,
                lookups,
                profile,
                &costs,
                &winning_track.steps,
                winning_track.total_cost,
                &kinematic_cfg,
                car_kinematic_cfg.as_ref(),
                turn_instruction_mode,
            )?;

            if alt < alternative_idx {
                for step in &winning_track.steps {
                    if step.from_node_id != 0 {
                        ref_nodes.insert(step.from_node_id);
                    }
                    if step.node_id != 0 {
                        ref_nodes.insert(step.node_id);
                    }
                }
                for pt in &raw_leg.result.points {
                    let id =
                        Point2D::new(spatial::lon_to_ilon(pt.lon), spatial::lat_to_ilat(pt.lat))
                            .node_id();
                    ref_nodes.insert(id);
                }
            }

            if alt == alternative_idx {
                target_result = Some(raw_leg);
                break;
            }
        }

        target_result
            .ok_or_else(|| BrouterError::RouteNotFound("Failed to calculate route".to_string()))
    }
}

#[cfg(test)]
mod tests {
    use super::pass::{SearchPassContext, SearchPassState};
    use super::*;
    use crate::graph::node::make_node_id;
    use crate::graph::routing_graph::CellProvider;
    use crate::rd5::codec::tag_coder::TagValueWrapper;
    use crate::rd5::micro_cache::{DecodedLink, DecodedMicroCache, DecodedNode};
    use crate::routing::state::{CandidateState, HeapItem, SearchNode};
    use std::collections::HashMap;
    use std::sync::Arc;

    #[test]
    fn test_gc_graph_closes_evicted_frontier_edges_and_prunes_open_set() {
        struct PocketProvider {
            cells: HashMap<(i32, i32), DecodedMicroCache>,
        }

        impl CellProvider for PocketProvider {
            fn divisor_for_degree(&self, _lon_degree: i32, _lat_degree: i32) -> i32 {
                80
            }

            fn load_cell(
                &self,
                _lon_degree: i32,
                _lat_degree: i32,
                lon_idx: i32,
                lat_idx: i32,
            ) -> std::io::Result<Option<(DecodedMicroCache, u8)>> {
                Ok(self.cells.get(&(lon_idx, lat_idx)).cloned().map(|c| (c, 3)))
            }
        }

        let lookups = LookupData::parse("---context:way\n---context:node\n").unwrap();
        let profile = Profile::parse(
            "oneway_test",
            "---context:global\n\
             ---context:way\n\
             assign costfactor = if reversedirection=yes then 10000 else 1.0\n\
             ---context:node\n",
            &lookups,
        )
        .unwrap();

        let way_tags = || {
            Some(TagValueWrapper {
                data: vec![1],
                access_type: 2,
            })
        };

        let lat: i32 = 141_005_000;
        let lat_idx = lat.div_euclid(12_500);
        // B in C_front (lon_idx = 14401)
        let b_lon: i32 = 180_015_000;
        let b_cell = (b_lon.div_euclid(12_500), lat_idx);
        // X in C_pocket (lon_idx = 14400)
        let x_lon: i32 = 180_005_000;
        let x_cell = (x_lon.div_euclid(12_500), lat_idx);
        // X2, X3 in C_pocket2 (lat_idx + 1)
        let pocket2_lat: i32 = 141_018_000;
        let pocket2_cell = (x_lon.div_euclid(12_500), pocket2_lat.div_euclid(12_500));
        // T in C_target (lon_idx = 14403), forwarding to T2 so post-GC finalization appends edges
        let t_lon: i32 = 180_040_000;
        let t2_lon: i32 = 180_045_000;
        let t_cell = (t_lon.div_euclid(12_500), lat_idx);

        let mut cells = HashMap::new();
        cells.insert(
            b_cell,
            DecodedMicroCache {
                lon_idx: b_cell.0,
                lat_idx: b_cell.1,
                nodes: vec![DecodedNode {
                    ilon: b_lon,
                    ilat: lat,
                    selev: 100,
                    node_tags: None,
                    turn_restrictions: Vec::new(),
                    links: vec![
                        DecodedLink {
                            target_lon: t_lon,
                            target_lat: lat,
                            is_reverse: false,
                            way_tags: way_tags(),
                            geometry: Vec::new(),
                        },
                        DecodedLink {
                            target_lon: x_lon,
                            target_lat: lat,
                            is_reverse: false,
                            way_tags: way_tags(),
                            geometry: Vec::new(),
                        },
                    ],
                }],
            },
        );
        cells.insert(
            x_cell,
            DecodedMicroCache {
                lon_idx: x_cell.0,
                lat_idx: x_cell.1,
                nodes: vec![DecodedNode {
                    ilon: x_lon,
                    ilat: lat,
                    selev: 100,
                    node_tags: None,
                    turn_restrictions: Vec::new(),
                    links: vec![
                        DecodedLink {
                            target_lon: x_lon,
                            target_lat: pocket2_lat,
                            is_reverse: false,
                            way_tags: way_tags(),
                            geometry: Vec::new(),
                        },
                        DecodedLink {
                            target_lon: x_lon + 1000,
                            target_lat: pocket2_lat,
                            is_reverse: false,
                            way_tags: way_tags(),
                            geometry: Vec::new(),
                        },
                    ],
                }],
            },
        );
        cells.insert(
            pocket2_cell,
            DecodedMicroCache {
                lon_idx: pocket2_cell.0,
                lat_idx: pocket2_cell.1,
                nodes: vec![
                    DecodedNode {
                        ilon: x_lon,
                        ilat: pocket2_lat,
                        selev: 100,
                        node_tags: None,
                        turn_restrictions: Vec::new(),
                        links: vec![DecodedLink {
                            target_lon: x_lon + 1000,
                            target_lat: pocket2_lat,
                            is_reverse: false,
                            way_tags: way_tags(),
                            geometry: Vec::new(),
                        }],
                    },
                    DecodedNode {
                        ilon: x_lon + 1000,
                        ilat: pocket2_lat,
                        selev: 100,
                        node_tags: None,
                        turn_restrictions: Vec::new(),
                        links: Vec::new(),
                    },
                ],
            },
        );
        cells.insert(
            t_cell,
            DecodedMicroCache {
                lon_idx: t_cell.0,
                lat_idx: t_cell.1,
                nodes: vec![
                    DecodedNode {
                        ilon: t_lon,
                        ilat: lat,
                        selev: 100,
                        node_tags: None,
                        turn_restrictions: Vec::new(),
                        links: vec![DecodedLink {
                            target_lon: t2_lon,
                            target_lat: lat,
                            is_reverse: false,
                            way_tags: way_tags(),
                            geometry: Vec::new(),
                        }],
                    },
                    DecodedNode {
                        ilon: t2_lon,
                        ilat: lat,
                        selev: 100,
                        node_tags: None,
                        turn_restrictions: Vec::new(),
                        links: Vec::new(),
                    },
                ],
            },
        );

        let b_id = make_node_id(b_lon, lat);
        let x_id = make_node_id(x_lon, lat);
        let x2_id = make_node_id(x_lon, pocket2_lat);
        let x3_id = make_node_id(x_lon + 1000, pocket2_lat);
        let t2_id = make_node_id(t2_lon, lat);

        let mut graph = RoutingGraph::with_cell_provider(Arc::new(PocketProvider { cells }));
        graph.ensure_node_finalized(b_id);
        graph.ensure_node_finalized(x_id);
        graph.ensure_node_finalized(x2_id);
        graph.ensure_node_finalized(x3_id);
        let b_to_x_edge_idx = graph
            .get_edges(b_id)
            .iter()
            .find(|e| e.target_id == x_id)
            .unwrap()
            .edge_idx;
        let x_out_edge_idx = graph.get_edges(x_id)[0].edge_idx;

        let start_mwp = MatchedWaypoint::new("from", Point2D::new(b_lon, lat), 50.0);
        let target_mwp = MatchedWaypoint::new("to", Point2D::new(t2_lon, lat), 50.0);

        let kinematic_cfg = KinematicConfig::from_profile(&profile);
        let elev_cfg = ElevationConfig::from_profile(&profile);
        let pass_cfg = PassConfigs {
            kinematic: &kinematic_cfg,
            car_kinematic: None,
            elev: &elev_cfg,
        };
        let params = SearchPassParams {
            start_mwp: &start_mwp,
            target_mwp: &target_mwp,
            air_distance_factor: 1.5,
            cost_cutting: None,
            ref_nodes: None,
            nogos: &[],
            start_direction: None,
            force_start_direction: false,
        };

        let mut gref = GraphRef::from(&mut graph);
        let mut ctx = SearchPassContext::new(&mut gref, &lookups, &profile, &pass_cfg, &params);
        let mut edge_table = crate::routing::state::EdgeTable::new(ctx.graph.total_edges, 1024);
        let mut state = SearchPassState::new(
            &ctx,
            &profile,
            SearchLimits::new(None, 1024, SearchControl::default()),
            &mut edge_table,
        );

        // Seed B and a dead pocket node X on the open set
        let b_slice = ctx.graph.get_node_edge_slice(b_id);
        let b_idx = state.node_pool.alloc(SearchNode {
            from_node_id: 0,
            ilon: b_lon,
            ilat: lat,
            cost: 0,
            history_idx: u32::MAX,
            edge_idx: u32::MAX,
            rev_edge_idx: u32::MAX,
            out_edges_start: b_slice.0,
            out_edges_count: b_slice.1,
            selev: 100,
            path_selev: 100,
            way_idx: u32::MAX,
            ..Default::default()
        });
        state.open_set.push(HeapItem {
            priority: 1500,
            node_idx: b_idx,
        });

        state
            .edge_table
            .push_raw(b_to_x_edge_idx, CandidateState::new(500, 0, 0));
        let x_slice = ctx.graph.get_node_edge_slice(x_id);
        let x_idx = state.node_pool.alloc(SearchNode {
            from_node_id: b_id,
            ilon: x_lon,
            ilat: lat,
            cost: 500,
            history_idx: u32::MAX,
            edge_idx: b_to_x_edge_idx,
            rev_edge_idx: u32::MAX,
            out_edges_start: x_slice.0,
            out_edges_count: x_slice.1,
            selev: 100,
            path_selev: 100,
            way_idx: u32::MAX,
            ..Default::default()
        });
        state.open_set.push(HeapItem {
            priority: 3500,
            node_idx: x_idx,
        });

        // Close an evicted trailing edge index (which collides with the next post-GC flat offset)
        // to catch any stale `edge_idx_is_flat == true` bug even in release builds.
        state.mark_edge_closed(x_out_edge_idx);

        state.gc_graph(&mut ctx);

        assert!(
            !ctx.graph.edge_idx_is_flat,
            "Trailing-only compaction truncates flat_edges below total_edges and must clear edge_idx_is_flat"
        );
        assert!(
            state.is_edge_closed(b_to_x_edge_idx),
            "Frontier edge into evicted pocket must be closed"
        );
        assert!(
            !ctx.graph.nodes.contains_key(&x_id),
            "Unreachable pocket node must be evicted"
        );
        assert_eq!(
            state.open_set.len(),
            1,
            "Dead pocket open-set entry must be pruned"
        );
        assert!(
            !state.edge_table.has_open_state(b_to_x_edge_idx),
            "Closed/pruned edge must be removed from edge_table"
        );

        state.run_search(&mut ctx).unwrap();
        let track = state.reconstruct_track(&ctx).unwrap();
        assert_eq!(track.steps.last().unwrap().node_id, t2_id);
        assert!(
            !ctx.graph.loaded_cells.contains_key(&x_cell),
            "Evicted pocket cell must not be re-opened after GC"
        );
    }

    #[test]
    fn test_routing_cancellation_timeout_and_node_limit() {
        let lookups = LookupData::parse("---context:way\n---context:node\n").unwrap();
        let profile = Profile::parse(
            "cancel_test",
            "---context:global\n\
             assign pass1coefficient = 1.5\n\
             assign pass2coefficient = 0\n\
             ---context:way\n\
             assign costfactor = 1.0\n\
             ---context:node\n\
             assign initialcost = 0\n",
            &lookups,
        )
        .unwrap();

        let base_lon = 180_000_000i32;
        let lat = 141_000_000i32;
        let mut nodes = Vec::new();
        for i in 0..8i32 {
            let ilon = base_lon + i * 200;
            let mut links = Vec::new();
            if i + 1 < 8 {
                links.push(DecodedLink {
                    target_lon: base_lon + (i + 1) * 200,
                    target_lat: lat,
                    is_reverse: false,
                    way_tags: Some(TagValueWrapper {
                        data: vec![1],
                        access_type: 2,
                    }),
                    geometry: Vec::new(),
                });
            }
            nodes.push(DecodedNode {
                ilon,
                ilat: lat,
                selev: 100,
                node_tags: None,
                turn_restrictions: Vec::new(),
                links,
            });
        }
        let mut graph = RoutingGraph::new();
        graph.add_micro_cache(DecodedMicroCache {
            lon_idx: 0,
            lat_idx: 0,
            nodes,
        });
        graph.resolve_edge_target_elevations();

        let start = (spatial::ilon_to_lon(base_lon), spatial::ilat_to_lat(lat));
        let target = (
            spatial::ilon_to_lon(base_lon + 7 * 200),
            spatial::ilat_to_lat(lat),
        );
        let router = AStarRouter::new();

        // 1. Pre-cancelled flag returns BrouterError::Cancelled immediately
        let cancel = AtomicBool::new(true);
        let err = router
            .query(&graph, &lookups, &profile, &[start, target])
            .cancel(Some(&cancel))
            .compute()
            .unwrap_err();
        assert_eq!(err, BrouterError::Cancelled);

        // 2. Zero timeout returns BrouterError::Timeout
        let err = router
            .query(&graph, &lookups, &profile, &[start, target])
            .timeout(Some(Duration::ZERO))
            .compute()
            .unwrap_err();
        assert_eq!(err, BrouterError::Timeout);

        // 3. Tight max_nodes limit returns BrouterError::NodeLimitExceeded
        let err = router
            .query(&graph, &lookups, &profile, &[start, target])
            .max_nodes(Some(2))
            .compute()
            .unwrap_err();
        assert_eq!(err, BrouterError::NodeLimitExceeded(2));

        // 4. Normal query with generous limits succeeds
        let cancel_ok = AtomicBool::new(false);
        let route = router
            .query(&graph, &lookups, &profile, &[start, target])
            .cancel(Some(&cancel_ok))
            .max_nodes(Some(1_000))
            .timeout(Some(Duration::from_secs(5)))
            .compute()
            .unwrap();
        assert!(route.total_distance_m > 0.0);
    }
}
