//! Rust implementation corresponding to:
//! - Java class: `btools.mapaccess.OsmNodesMap`
//! - Java source: `https://github.com/abrensch/brouter/blob/master/brouter-mapaccess/src/main/java/btools/mapaccess/OsmNodesMap.java`
//! - Java class: `btools.mapaccess.NodesCache`
//! - Java source: `https://github.com/abrensch/brouter/blob/master/brouter-mapaccess/src/main/java/btools/mapaccess/NodesCache.java`
//!
//! # Summary
//! High-performance in-memory routing graph container holding nodes and directed edges,
//! built from decoded RD5 MicroCache tiles with spatial waypoint snapping.

use std::sync::{Arc, RwLock};

#[cfg(feature = "rayon")]
use rayon::prelude::*;

use super::fast_map::{FastHashMap, FastHashSet};
use super::matcher::{MatchedWaypoint, WaypointMatcher};
use super::node::{make_node_id, unpack_node_id, OsmNode};
use super::spatial;
use crate::dsl::evaluator::ProfileEvaluator;
use crate::dsl::lookups::LookupData;
use crate::dsl::parser::Profile;
use crate::rd5::micro_cache::{DecodedGeometryPoint, DecodedMicroCache, DecodedTurnRestriction};
use crate::types::{BoundingBox, ElevationQuarterMeters, MicroDegrees, NodeId, Point2D, Point3D};

pub const NO_DESC: u32 = u32::MAX;
const NO_DESC_PACKED: u32 = 0x1FFF_FFFF;
const WAY_IDX_MASK: u32 = (NO_DESC_PACKED << 1) | 1;
const FLAG_DEAD_END: u32 = 1 << 30;
const FLAG_HAS_TR: u32 = 1 << 31;

/// Parameters for snapping a geographic coordinate to an accessible road edge in [`RoutingGraph`].
#[derive(Debug, Clone, Copy)]
pub struct SnapRequest<'a> {
    pub name: &'a str,
    pub lon_deg: f64,
    pub lat_deg: f64,
    pub max_distance_m: f64,
    pub direction_to_next: f64,
}

impl<'a> SnapRequest<'a> {
    pub fn new(name: &'a str, lon_deg: f64, lat_deg: f64, max_distance_m: f64) -> Self {
        Self {
            name,
            lon_deg,
            lat_deg,
            max_distance_m,
            direction_to_next: -1.0,
        }
    }

    pub fn with_direction(mut self, direction_to_next: f64) -> Self {
        self.direction_to_next = direction_to_next;
        self
    }
}

/// Compact 40-byte directed edge in the routing graph.
///
/// Kept as a single struct rather than split hot/cold arrays: average OSM node out-degree is
/// 2.46 edges (~98 bytes per node), so splitting into two separate arrays caused two DRAM and
/// TLB misses per popped node and regressed search latency by 8% to 18%. Hot filter fields sit
/// in the first 16 bytes, and target coordinates are unpacked directly from `target_id`.
#[derive(Debug, Clone, Copy)]
pub struct GraphEdge {
    pub target_id: NodeId,
    pub edge_idx: u32,
    /// Bit-packed way descriptor and target flags:
    /// - bit 0: `is_reverse`
    /// - bits 1..30: `desc_id` (`NO_DESC_PACKED` when absent)
    /// - bit 30: `is_target_dead_end`
    /// - bit 31: `has_target_tr`
    pub way_flags: u32,
    pub target_edges_start: u32,
    pub rev_edge_idx: u32,
    pub target_node_desc_id: u32,
    /// Start offset in `geometry_pool` when `geom_len > 0`, or rounded straight-line
    /// distance in meters when `geom_len == 0` (`0` if unset).
    pub geom_or_dist: u32,
    pub target_edges_count: u16,
    pub geom_len: u16,
    pub target_selev: ElevationQuarterMeters,
}

const _: () = assert!(std::mem::size_of::<GraphEdge>() == 40);

impl GraphEdge {
    #[inline(always)]
    fn pack_desc(desc_id: u32) -> u32 {
        if desc_id == NO_DESC {
            NO_DESC_PACKED
        } else {
            debug_assert!(desc_id < NO_DESC_PACKED, "way description id overflow");
            desc_id
        }
    }

    #[inline(always)]
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        target_id: NodeId,
        desc_id: u32,
        is_reverse: bool,
        has_target_tr: bool,
        target_selev: ElevationQuarterMeters,
        target_node_desc_id: u32,
        geom_start: u32,
        geom_len: u16,
    ) -> Self {
        let way_flags =
            (Self::pack_desc(desc_id) << 1) | (is_reverse as u32) | ((has_target_tr as u32) << 31);
        Self {
            target_id,
            edge_idx: 0,
            way_flags,
            target_edges_start: u32::MAX,
            rev_edge_idx: u32::MAX,
            target_node_desc_id,
            geom_or_dist: if geom_len > 0 { geom_start } else { 0 },
            target_edges_count: 0,
            geom_len,
            target_selev,
        }
    }

    #[inline(always)]
    pub fn target_pos(&self) -> Point2D {
        unpack_node_id(self.target_id)
    }

    #[inline(always)]
    pub fn target_lon(&self) -> MicroDegrees {
        (self.target_id >> 32) as MicroDegrees
    }

    #[inline(always)]
    pub fn target_lat(&self) -> MicroDegrees {
        self.target_id as u32 as MicroDegrees
    }

    #[inline(always)]
    pub fn is_reverse(&self) -> bool {
        (self.way_flags & 1) != 0
    }

    #[inline(always)]
    pub fn desc_id(&self) -> u32 {
        let d = (self.way_flags >> 1) & NO_DESC_PACKED;
        if d == NO_DESC_PACKED {
            NO_DESC
        } else {
            d
        }
    }

    /// Returns `(desc_id << 1) | is_reverse`, or `>= 0x3FFF_FFFE` when `desc_id == NO_DESC`.
    #[inline(always)]
    pub fn way_idx(&self) -> usize {
        (self.way_flags & WAY_IDX_MASK) as usize
    }

    #[inline(always)]
    pub fn is_target_dead_end(&self) -> bool {
        (self.way_flags & FLAG_DEAD_END) != 0
    }

    #[inline(always)]
    pub fn has_target_tr(&self) -> bool {
        (self.way_flags & FLAG_HAS_TR) != 0
    }

    #[inline(always)]
    pub fn set_desc_id(&mut self, desc_id: u32) {
        self.way_flags =
            (self.way_flags & !(NO_DESC_PACKED << 1)) | (Self::pack_desc(desc_id) << 1);
    }

    #[inline(always)]
    pub fn set_target_dead_end(&mut self, dead_end: bool) {
        if dead_end {
            self.way_flags |= FLAG_DEAD_END;
        } else {
            self.way_flags &= !FLAG_DEAD_END;
        }
    }

    #[inline(always)]
    pub fn set_has_target_tr(&mut self, has_tr: bool) {
        if has_tr {
            self.way_flags |= FLAG_HAS_TR;
        } else {
            self.way_flags &= !FLAG_HAS_TR;
        }
    }

    /// Returns true if the edge has no intermediate geometry points.
    #[inline(always)]
    pub fn is_geometry_empty(&self) -> bool {
        self.geom_len == 0
    }

    /// Returns the intermediate geometry points slice from the graph pool.
    #[inline(always)]
    pub fn geometry<'a>(&self, graph: &'a RoutingGraph) -> &'a [DecodedGeometryPoint] {
        if self.geom_len == 0 {
            &[]
        } else {
            let start = self.geom_or_dist as usize;
            &graph.geometry_pool[start..start + self.geom_len as usize]
        }
    }

    /// Returns precomputed rounded straight-line distance in meters, or `0.0` if curved or unset.
    #[inline(always)]
    pub fn straight_dist(&self) -> f64 {
        if self.geom_len == 0 {
            self.geom_or_dist as f64
        } else {
            0.0
        }
    }

    /// Returns the raw description bytes from the graph if present.
    #[inline]
    pub fn description<'a>(&self, graph: &'a RoutingGraph) -> Option<&'a [u8]> {
        let desc_id = self.desc_id();
        if desc_id == NO_DESC {
            None
        } else {
            graph
                .descriptions
                .get(desc_id as usize)
                .map(|v| v.as_slice())
        }
    }

    /// Fills an existing polyline buffer (source, intermediates, target) without allocating.
    pub fn fill_polyline(
        &self,
        graph: &RoutingGraph,
        pts: &mut Vec<Point3D>,
        s_lon: i32,
        s_lat: i32,
        s_elev: i16,
        t_elev: i16,
    ) {
        let geom = self.geometry(graph);
        let t_pos = self.target_pos();
        pts.clear();
        pts.reserve(geom.len() + 2);
        pts.push(Point3D::new(s_lon, s_lat, s_elev));

        if !self.is_reverse() {
            let mut olon = s_lon;
            let mut olat = s_lat;
            let mut oelev = s_elev;
            for gp in geom {
                olon += gp.dlon;
                olat += gp.dlat;
                oelev = oelev.wrapping_add(gp.delev as i16);
                pts.push(Point3D::new(olon, olat, oelev));
            }
        } else {
            let mut olon = t_pos.lon;
            let mut olat = t_pos.lat;
            let mut oelev = t_elev;
            let start_rev = pts.len();
            for gp in geom {
                olon += gp.dlon;
                olat += gp.dlat;
                oelev = oelev.wrapping_add(gp.delev as i16);
                pts.push(Point3D::new(olon, olat, oelev));
            }
            pts[start_rev..].reverse();
        }

        pts.push(Point3D::new(t_pos.lon, t_pos.lat, t_elev));
    }

    /// Expands the full polyline of coordinates (source, intermediates, target)
    /// in forward traversal order (source to target).
    pub fn polyline(
        &self,
        graph: &RoutingGraph,
        s_lon: i32,
        s_lat: i32,
        s_elev: i16,
        t_elev: i16,
    ) -> Vec<Point3D> {
        let mut pts = Vec::with_capacity(self.geom_len as usize + 2);
        self.fill_polyline(graph, &mut pts, s_lon, s_lat, s_elev, t_elev);
        pts
    }
}

#[inline(always)]
fn edges_match(existing: &GraphEdge, incoming: &GraphEdge) -> bool {
    let e_desc = existing.desc_id();
    let i_desc = incoming.desc_id();
    existing.target_id == incoming.target_id
        && existing.is_reverse() == incoming.is_reverse()
        && (e_desc == i_desc || e_desc == NO_DESC || i_desc == NO_DESC)
}

#[inline(always)]
fn merge_edge(existing: &mut GraphEdge, incoming: GraphEdge) {
    if existing.geom_len == 0 && incoming.geom_len > 0 {
        existing.geom_or_dist = incoming.geom_or_dist;
        existing.geom_len = incoming.geom_len;
    }
    if existing.desc_id() == NO_DESC && incoming.desc_id() != NO_DESC {
        existing.set_desc_id(incoming.desc_id());
    }
    if existing.target_selev == i16::MIN && incoming.target_selev != i16::MIN {
        existing.target_selev = incoming.target_selev;
    }
    if existing.target_node_desc_id == NO_DESC && incoming.target_node_desc_id != NO_DESC {
        existing.target_node_desc_id = incoming.target_node_desc_id;
    }
    if !existing.has_target_tr() && incoming.has_target_tr() {
        existing.set_has_target_tr(true);
    }
}

/// Provides on-demand `MicroCache` cell data (`divisor == 32` or `80`) for lazy graph expansion.
pub trait CellProvider: Send + Sync {
    /// Returns the grid divisor (`32` or `80`) for the `1° × 1°` square `(lon_degree, lat_degree)`.
    fn divisor_for_degree(&self, lon_degree: i32, lat_degree: i32) -> i32;

    /// Loads and decodes a single `MicroCache` cell at `(lon_idx, lat_idx)` within `(lon_degree, lat_degree)`.
    /// Also returns the `elevation_type` (`1` or `3`) for the parent `1° × 1°` square if known.
    fn load_cell(
        &self,
        lon_degree: i32,
        lat_degree: i32,
        lon_idx: i32,
        lat_idx: i32,
    ) -> std::io::Result<Option<(DecodedMicroCache, u8)>>;

    /// Loads a shared reference to a decoded `MicroCache` cell, allowing providers to serve
    /// repeated requests from an internal cache without cloning decoded node vectors.
    fn load_cell_shared(
        &self,
        lon_degree: i32,
        lat_degree: i32,
        lon_idx: i32,
        lat_idx: i32,
    ) -> std::io::Result<Option<(Arc<DecodedMicroCache>, u8)>> {
        self.load_cell(lon_degree, lat_degree, lon_idx, lat_idx)
            .map(|opt| opt.map(|(mc, elev)| (Arc::new(mc), elev)))
    }
}

#[derive(Clone, Default)]
pub struct CellProviderHandle(pub Option<Arc<dyn CellProvider>>);

impl std::fmt::Debug for CellProviderHandle {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_tuple("CellProviderHandle")
            .field(&self.0.as_ref().map(|_| "<CellProvider>"))
            .finish()
    }
}

/// Pre-evaluated way and node costs for a compiled `Profile` across all interned descriptions in a `RoutingGraph`.
#[derive(Debug, Default, Clone)]
pub struct ProfileCostTable {
    pub way_costs: Vec<crate::dsl::evaluator::WayCostResult>,
    /// Compact 1-byte blocked flag parallel to `way_costs` (`1` iff `costfactor > 9998.0`).
    pub way_blocked: Vec<u8>,
    pub node_costs: Vec<crate::dsl::evaluator::NodeCostResult>,
}

/// In-memory graph representing the road network for routing.
#[derive(Debug, Default, Clone)]
pub struct RoutingGraph {
    pub nodes: FastHashMap<u64, OsmNode>,
    pub edges: FastHashMap<u64, Vec<GraphEdge>>,
    pub flat_edges: Vec<GraphEdge>,
    pub geometry_pool: Vec<DecodedGeometryPoint>,
    pub node_edge_offsets: FastHashMap<u64, (u32, u16)>,
    pub turn_restrictions: FastHashMap<u64, Vec<DecodedTurnRestriction>>,
    pub profile_cost_cache: Arc<RwLock<FastHashMap<u64, Arc<ProfileCostTable>>>>,
    pub elevation_types: FastHashMap<(i32, i32), u8>,
    pub descriptions: Vec<Vec<u8>>,
    pub desc_to_id: FastHashMap<Vec<u8>, u32>,
    pub node_descriptions: Vec<Vec<u8>>,
    pub node_desc_to_id: FastHashMap<Vec<u8>, u32>,
    pub spatial_grid: FastHashMap<(i32, i32), Vec<u64>>,
    pub is_resolved: bool,
    /// True whenever `flat_edges[i].edge_idx == i` for every flat edge (false only after lazy
    /// `compact_live_nodes` shifts physical slices while preserving logical `edge_idx`).
    pub edge_idx_is_flat: bool,
    pub total_edges: usize,
    pub dead_end_parents: FastHashMap<u64, u64>,
    pub cell_provider: CellProviderHandle,
    pub loaded_cells: FastHashMap<(i32, i32), bool>,
    pub cell_divisors: FastHashMap<(i32, i32), i32>,
    pub non_empty_loaded_cells: usize,
    pub track_spatial_grid: bool,
    pub spatial_grid_dirty: bool,
}

pub const GRID_CELL_SIZE: i32 = 10_000;
pub const MICRO_CACHE_CELL_SIZE: i32 = 12_500;

#[inline(always)]
fn spread_bits_32(v: u32) -> u64 {
    let mut x = v as u64;
    x = (x | (x << 16)) & 0x0000_FFFF_0000_FFFF;
    x = (x | (x << 8)) & 0x00FF_00FF_00FF_00FF;
    x = (x | (x << 4)) & 0x0F0F_0F0F_0F0F_0F0F;
    x = (x | (x << 2)) & 0x3333_3333_3333_3333;
    x = (x | (x << 1)) & 0x5555_5555_5555_5555;
    x
}

#[inline(always)]
fn morton_2d(x: u32, y: u32) -> u64 {
    spread_bits_32(x) | (spread_bits_32(y) << 1)
}

impl RoutingGraph {
    pub fn new() -> Self {
        Self {
            nodes: FastHashMap::default(),
            edges: FastHashMap::default(),
            flat_edges: Vec::new(),
            geometry_pool: Vec::new(),
            node_edge_offsets: FastHashMap::default(),
            turn_restrictions: FastHashMap::default(),
            profile_cost_cache: Arc::new(RwLock::new(FastHashMap::default())),
            elevation_types: FastHashMap::default(),
            descriptions: Vec::new(),
            desc_to_id: FastHashMap::default(),
            node_descriptions: Vec::new(),
            node_desc_to_id: FastHashMap::default(),
            spatial_grid: FastHashMap::default(),
            is_resolved: false,
            edge_idx_is_flat: true,
            total_edges: 0,
            dead_end_parents: FastHashMap::default(),
            cell_provider: CellProviderHandle(None),
            loaded_cells: FastHashMap::default(),
            cell_divisors: FastHashMap::default(),
            non_empty_loaded_cells: 0,
            track_spatial_grid: false,
            spatial_grid_dirty: false,
        }
    }

    pub fn with_cell_provider(provider: Arc<dyn CellProvider>) -> Self {
        let mut g = Self::new();
        g.cell_provider = CellProviderHandle(Some(provider));
        g
    }

    pub fn set_cell_provider(&mut self, provider: Option<Arc<dyn CellProvider>>) {
        self.cell_provider = CellProviderHandle(provider);
    }

    #[inline(always)]
    pub fn has_cell_provider(&self) -> bool {
        self.cell_provider.0.is_some()
    }

    /// Clears transient graph topology (nodes, edges, geometry pool, spatial grid, and loaded-cell tracking).
    fn clear_topology(&mut self) {
        self.nodes.clear();
        self.nodes.shrink_to_fit();
        self.edges.clear();
        self.edges.shrink_to_fit();
        self.flat_edges.clear();
        self.flat_edges.shrink_to_fit();
        self.geometry_pool.clear();
        self.geometry_pool.shrink_to_fit();
        self.node_edge_offsets.clear();
        self.node_edge_offsets.shrink_to_fit();
        self.turn_restrictions.clear();
        self.turn_restrictions.shrink_to_fit();
        self.spatial_grid.clear();
        self.spatial_grid.shrink_to_fit();
        self.dead_end_parents.clear();
        self.dead_end_parents.shrink_to_fit();
        self.loaded_cells.clear();
        self.loaded_cells.shrink_to_fit();
        self.non_empty_loaded_cells = 0;
        self.track_spatial_grid = false;
        self.spatial_grid_dirty = false;
        self.total_edges = 0;
        self.is_resolved = false;
        self.edge_idx_is_flat = true;
    }

    /// Clears all graph nodes, edges, interned descriptions, and cached cells while preserving the attached `CellProvider`.
    pub fn clear_graph_data(&mut self) {
        self.clear_topology();
        if let Ok(mut cache) = self.profile_cost_cache.write() {
            cache.clear();
        }
        self.elevation_types.clear();
        self.descriptions.clear();
        self.descriptions.shrink_to_fit();
        self.desc_to_id.clear();
        self.desc_to_id.shrink_to_fit();
        self.node_descriptions.clear();
        self.node_descriptions.shrink_to_fit();
        self.node_desc_to_id.clear();
        self.node_desc_to_id.shrink_to_fit();
        self.cell_divisors.clear();
        self.cell_divisors.shrink_to_fit();
    }

    /// Returns the number of non-empty `1/80°` cells currently loaded in the graph.
    #[inline(always)]
    pub fn loaded_cell_count(&self) -> usize {
        self.non_empty_loaded_cells
    }

    /// Resets transient graph topology between search passes while keeping interned way/node descriptions
    /// and cached profile cost evaluations, then finalizes the snapped waypoint endpoint nodes.
    pub fn reset_for_pass(&mut self, endpoint_ids: [u64; 4]) {
        if !self.has_cell_provider() {
            return;
        }
        self.clear_topology();
        for id in endpoint_ids {
            if id != 0 {
                self.ensure_node_finalized(id);
            }
        }
    }

    /// Compacts the in-memory graph in-place to retain only `keep_nodes` and `frontier_cells`.
    ///
    /// Logical `edge.edge_idx` and `edge.rev_edge_idx` identifiers are preserved across compactions
    /// while physical slices in `flat_edges` and `geometry_pool` are packed in-place and shrunk.
    pub fn compact_live_nodes(
        &mut self,
        keep_nodes: &mut FastHashSet<u64>,
        frontier_cells: &FastHashSet<(i32, i32)>,
    ) {
        fn retain_and_shrink<K: Eq + std::hash::Hash, V>(
            map: &mut FastHashMap<K, V>,
            min_cap: usize,
            pred: impl FnMut(&K, &mut V) -> bool,
        ) {
            map.retain(pred);
            if map.capacity() > (map.len() * 2).max(min_cap) {
                map.shrink_to((map.len() * 3 / 2).max(min_cap));
            }
        }

        self.spatial_grid.clear();
        self.spatial_grid.shrink_to_fit();
        self.spatial_grid_dirty = !self.nodes.is_empty();

        retain_and_shrink(&mut self.edges, 4096, |k, _| keep_nodes.contains(k));
        for edges_vec in self.edges.values() {
            for e in edges_vec {
                keep_nodes.insert(e.target_id);
            }
        }

        retain_and_shrink(&mut self.node_edge_offsets, 4096, |k, _| {
            keep_nodes.contains(k)
        });

        let mut kept_slices: Vec<(u64, u32, u16)> = self
            .node_edge_offsets
            .iter()
            .filter(|&(_, &(_, count))| count > 0)
            .map(|(&s_id, &(start, count))| (s_id, start, count))
            .collect();
        kept_slices.sort_unstable_by_key(|&(_, start, _)| start);

        let mut write_pos = 0usize;
        for (s_id, old_start, count) in kept_slices {
            let new_start = write_pos as u32;
            let c = count as usize;
            if write_pos != old_start as usize {
                self.flat_edges
                    .copy_within(old_start as usize..old_start as usize + c, write_pos);
                self.edge_idx_is_flat = false;
            }
            if let Some(slot) = self.node_edge_offsets.get_mut(&s_id) {
                *slot = (new_start, count);
            }
            write_pos += c;
        }
        self.flat_edges.truncate(write_pos);
        if write_pos != self.total_edges {
            self.edge_idx_is_flat = false;
        }
        if self.flat_edges.capacity() > (write_pos * 2).max(16_384) {
            self.flat_edges.shrink_to((write_pos * 3 / 2).max(16_384));
        }

        for e in &mut self.flat_edges {
            let (t_start, t_count) = self
                .node_edge_offsets
                .get(&e.target_id)
                .copied()
                .unwrap_or((u32::MAX, 0));
            e.target_edges_start = t_start;
            e.target_edges_count = t_count;
        }

        let mut total_geom = 0usize;
        let mut geom_edges = 0usize;
        for e in self.flat_edges.iter().chain(self.edges.values().flatten()) {
            if e.geom_len > 0 {
                total_geom += e.geom_len as usize;
                geom_edges += 1;
            }
        }
        if geom_edges == 0 {
            // Note: leave `geom_or_dist` untouched when `geom_len == 0` so precomputed
            // straight-line distances survive compaction.
            self.geometry_pool.clear();
            self.geometry_pool.shrink_to_fit();
        } else {
            let old_pool = &self.geometry_pool;
            let mut new_geom = Vec::with_capacity(total_geom.min(old_pool.len()));
            let mut relocated_geom: FastHashMap<u64, u32> =
                FastHashMap::with_capacity_and_hasher(geom_edges, Default::default());
            let mut relocate_geom = |e: &mut GraphEdge| {
                if e.geom_len > 0 {
                    let start = e.geom_or_dist as usize;
                    let key = ((e.geom_len as u64) << 32) | (e.geom_or_dist as u64);
                    let new_start = *relocated_geom.entry(key).or_insert_with(|| {
                        let s = new_geom.len() as u32;
                        new_geom.extend_from_slice(&old_pool[start..start + e.geom_len as usize]);
                        s
                    });
                    e.geom_or_dist = new_start;
                }
            };
            for e in &mut self.flat_edges {
                relocate_geom(e);
            }
            for e in self.edges.values_mut().flatten() {
                relocate_geom(e);
            }
            self.geometry_pool = new_geom;
        }

        retain_and_shrink(&mut self.nodes, 4096, |k, _| keep_nodes.contains(k));
        retain_and_shrink(&mut self.turn_restrictions, 256, |k, _| {
            keep_nodes.contains(k)
        });
        retain_and_shrink(&mut self.dead_end_parents, 1024, |k, _| {
            keep_nodes.contains(k)
        });
        retain_and_shrink(&mut self.loaded_cells, 512, |cell, &mut non_empty| {
            !non_empty || frontier_cells.contains(cell)
        });
        self.non_empty_loaded_cells = self.loaded_cells.values().filter(|&&v| v).count();
    }

    pub fn with_capacities(node_cap: usize, edge_cap: usize) -> Self {
        Self {
            nodes: FastHashMap::with_capacity_and_hasher(node_cap, Default::default()),
            edges: FastHashMap::with_capacity_and_hasher(edge_cap, Default::default()),
            flat_edges: Vec::with_capacity(edge_cap),
            node_edge_offsets: FastHashMap::with_capacity_and_hasher(node_cap, Default::default()),
            ..Self::new()
        }
    }

    /// Evaluates or incrementally updates both way and node costs for `profile` across all
    /// currently interned descriptions in the graph. Keyed by `profile.content_hash`.
    pub fn sync_profile_costs(
        &self,
        profile: &Profile,
        lookups: &LookupData,
    ) -> Arc<ProfileCostTable> {
        let expected_way_len = self.descriptions.len() * 2;
        let expected_node_len = self.node_descriptions.len() * 4;

        if let Ok(cache) = self.profile_cost_cache.read() {
            if let Some(table) = cache.get(&profile.content_hash) {
                if table.way_costs.len() == expected_way_len
                    && table.node_costs.len() == expected_node_len
                {
                    return Arc::clone(table);
                }
            }
        }

        let mut cache = self
            .profile_cost_cache
            .write()
            .unwrap_or_else(|e| e.into_inner());
        let entry = cache
            .entry(profile.content_hash)
            .or_insert_with(|| Arc::new(ProfileCostTable::default()));
        let table = Arc::make_mut(entry);

        if table.way_costs.len() < expected_way_len {
            let start_way = table.way_costs.len() / 2;
            let remaining = &self.descriptions[start_way..];

            #[cfg(feature = "rayon")]
            if start_way == 0 && remaining.len() >= 1024 {
                table.way_costs = remaining
                    .par_chunks(512)
                    .flat_map_iter(|chunk| {
                        let mut way_buf = vec![0i32; lookups.way.names.len()];
                        let mut ev = ProfileEvaluator::new(profile, &lookups.way, &lookups.node);
                        let mut results = Vec::with_capacity(chunk.len() * 2);
                        for desc_bytes in chunk {
                            lookups.way.decode_into(&mut way_buf, false, desc_bytes);
                            results.push(ev.evaluate_way(&way_buf));
                            way_buf[0] = 2;
                            results.push(ev.evaluate_way(&way_buf));
                        }
                        results
                    })
                    .collect();
            } else {
                table
                    .way_costs
                    .reserve(expected_way_len - table.way_costs.len());
                let mut way_buf = vec![0i32; lookups.way.names.len()];
                let mut ev = ProfileEvaluator::new(profile, &lookups.way, &lookups.node);
                for desc_bytes in remaining {
                    lookups.way.decode_into(&mut way_buf, false, desc_bytes);
                    table.way_costs.push(ev.evaluate_way(&way_buf));
                    way_buf[0] = 2;
                    table.way_costs.push(ev.evaluate_way(&way_buf));
                }
            }

            #[cfg(not(feature = "rayon"))]
            {
                table
                    .way_costs
                    .reserve(expected_way_len - table.way_costs.len());
                let mut way_buf = vec![0i32; lookups.way.names.len()];
                let mut ev = ProfileEvaluator::new(profile, &lookups.way, &lookups.node);
                for desc_bytes in remaining {
                    lookups.way.decode_into(&mut way_buf, false, desc_bytes);
                    table.way_costs.push(ev.evaluate_way(&way_buf));
                    way_buf[0] = 2;
                    table.way_costs.push(ev.evaluate_way(&way_buf));
                }
            }

            let prev_blocked = table.way_blocked.len();
            if prev_blocked < table.way_costs.len() {
                table.way_blocked.extend(
                    table.way_costs[prev_blocked..]
                        .iter()
                        .map(|wc| u8::from(wc.costfactor > 9998.0)),
                );
            }
        }

        if table.node_costs.len() < expected_node_len {
            let start_node = table.node_costs.len() / 4;
            table
                .node_costs
                .reserve(expected_node_len - table.node_costs.len());
            let crossing_tag_idx = lookups.node.get_name_idx("estimated_crossing_class");
            let mut node_buf = vec![0i32; lookups.node.names.len()];
            let mut ev = ProfileEvaluator::new(profile, &lookups.way, &lookups.node);

            for desc_bytes in &self.node_descriptions[start_node..] {
                lookups.node.decode_into(&mut node_buf, false, desc_bytes);
                let crossing_class = crossing_tag_idx
                    .and_then(|c_idx| {
                        let v_idx = *node_buf.get(c_idx)?;
                        if v_idx > 0 {
                            lookups
                                .node
                                .values
                                .get(c_idx)?
                                .get(v_idx as usize)?
                                .value
                                .parse::<u8>()
                                .ok()
                        } else {
                            None
                        }
                    })
                    .unwrap_or(0);

                if let Some(fv_idx) = ev.node_foreign_var_0 {
                    ev.way_vars[fv_idx] = 0.0;
                }
                let mut r0 = ev.evaluate_node(&node_buf);
                r0.crossing_class = crossing_class;
                table.node_costs.push(r0);

                node_buf[0] = 2;
                let mut r1 = ev.evaluate_node(&node_buf);
                r1.crossing_class = crossing_class;
                table.node_costs.push(r1);

                if let Some(fv_idx) = ev.node_foreign_var_0 {
                    ev.way_vars[fv_idx] = 1.0;
                    node_buf[0] = 1;
                    let mut r2 = ev.evaluate_node(&node_buf);
                    r2.crossing_class = crossing_class;
                    table.node_costs.push(r2);

                    node_buf[0] = 2;
                    let mut r3 = ev.evaluate_node(&node_buf);
                    r3.crossing_class = crossing_class;
                    table.node_costs.push(r3);
                    ev.way_vars[fv_idx] = 0.0;
                } else {
                    table.node_costs.push(r0);
                    table.node_costs.push(r1);
                }
            }
        }

        Arc::clone(entry)
    }

    /// Preloads profile way and node costs into the graph's cache.
    pub fn preload_profile_costs(
        &self,
        profile: &Profile,
        lookups: &LookupData,
    ) -> Arc<ProfileCostTable> {
        self.sync_profile_costs(profile, lookups)
    }

    /// Returns outgoing edges for the given node ID.
    #[inline(always)]
    pub fn get_edges(&self, s_id: u64) -> &[GraphEdge] {
        if let Some(&(start, count)) = self.node_edge_offsets.get(&s_id) {
            &self.flat_edges[start as usize..(start as usize + count as usize)]
        } else if let Some(v) = self.edges.get(&s_id) {
            v.as_slice()
        } else {
            &[]
        }
    }

    /// Returns outgoing edges directly by precomputed slice offset and count.
    #[inline(always)]
    pub fn get_edges_by_slice(&self, start: u32, count: u16) -> &[GraphEdge] {
        if count == 0 {
            &[]
        } else {
            &self.flat_edges[start as usize..(start as usize + count as usize)]
        }
    }

    /// Returns the precomputed outgoing edge slice offset and count for a node ID.
    #[inline(always)]
    pub fn get_node_edge_slice(&self, s_id: u64) -> (u32, u16) {
        let default_start = if self.has_cell_provider() {
            u32::MAX
        } else {
            0
        };
        self.node_edge_offsets
            .get(&s_id)
            .copied()
            .unwrap_or((default_start, 0))
    }

    pub fn get_or_intern_description(&mut self, desc: Option<&[u8]>) -> u32 {
        match desc {
            None => NO_DESC,
            Some(d) => {
                if let Some(&id) = self.desc_to_id.get(d) {
                    id
                } else {
                    let id = self.descriptions.len() as u32;
                    assert!(id < NO_DESC_PACKED, "way description table overflow");
                    let v = d.to_vec();
                    self.desc_to_id.insert(v.clone(), id);
                    self.descriptions.push(v);
                    id
                }
            }
        }
    }

    pub fn get_or_intern_node_description(&mut self, desc: Option<&[u8]>) -> u32 {
        match desc {
            None => NO_DESC,
            Some(d) => {
                if let Some(&id) = self.node_desc_to_id.get(d) {
                    id
                } else {
                    let id = self.node_descriptions.len() as u32;
                    let v = d.to_vec();
                    self.node_desc_to_id.insert(v.clone(), id);
                    self.node_descriptions.push(v);
                    id
                }
            }
        }
    }

    fn insert_or_update_edge(&mut self, s_id: u64, edge: GraphEdge) {
        if let Some(&(start, count)) = self.node_edge_offsets.get(&s_id) {
            let slice = &mut self.flat_edges[start as usize..(start as usize + count as usize)];
            if let Some(existing) = slice.iter_mut().find(|e| edges_match(e, &edge)) {
                merge_edge(existing, edge);
            }
            return;
        }
        let edge_list = self
            .edges
            .entry(s_id)
            .or_insert_with(|| Vec::with_capacity(2));
        if let Some(existing) = edge_list.iter_mut().find(|e| edges_match(e, &edge)) {
            merge_edge(existing, edge);
        } else {
            edge_list.push(edge);
        }
    }

    /// Incorporates a borrowed decoded MicroCache cell into the graph.
    pub fn add_micro_cache_ref(&mut self, cache: &DecodedMicroCache) {
        let track_grid = self.track_spatial_grid;
        if !track_grid && !cache.nodes.is_empty() {
            self.spatial_grid_dirty = true;
        }
        for node in &cache.nodes {
            let s_id = make_node_id(node.ilon, node.ilat);
            let s_lon = node.ilon;
            let s_lat = node.ilat;
            let s_elev = node.selev;

            let s_has_tr = !node.turn_restrictions.is_empty();
            if s_has_tr {
                self.turn_restrictions
                    .insert(s_id, node.turn_restrictions.clone());
            }
            let n_desc_slice = node.node_tags.as_ref().map(|t| t.data.as_slice());
            let s_node_desc_id = self.get_or_intern_node_description(n_desc_slice);

            let osm_node = OsmNode {
                ilon: s_lon,
                ilat: s_lat,
                node_desc_id: s_node_desc_id,
                selev: s_elev,
                has_tr: s_has_tr,
            };
            self.nodes.insert(s_id, osm_node);

            if track_grid {
                let cell = (
                    s_lon.div_euclid(GRID_CELL_SIZE),
                    s_lat.div_euclid(GRID_CELL_SIZE),
                );
                self.spatial_grid.entry(cell).or_default().push(s_id);
            }

            for link in &node.links {
                let t_id = make_node_id(link.target_lon, link.target_lat);
                let (t_selev, t_node_desc_id, t_has_tr) = self
                    .nodes
                    .get(&t_id)
                    .map(|n| (n.selev, n.node_desc_id, n.has_tr))
                    .unwrap_or((i16::MIN, NO_DESC, false));

                self.nodes
                    .entry(t_id)
                    .or_insert_with(|| OsmNode::new(link.target_lon, link.target_lat));

                let desc_id = self
                    .get_or_intern_description(link.way_tags.as_ref().map(|t| t.data.as_slice()));

                let (geom_start, geom_len) = if link.geometry.is_empty() {
                    (0, 0)
                } else {
                    let start = self.geometry_pool.len() as u32;
                    let len = link.geometry.len().min(u16::MAX as usize);
                    self.geometry_pool.extend_from_slice(&link.geometry[..len]);
                    (start, len as u16)
                };

                let edge_fwd = GraphEdge::new(
                    t_id,
                    desc_id,
                    link.is_reverse,
                    t_has_tr,
                    t_selev,
                    t_node_desc_id,
                    geom_start,
                    geom_len,
                );
                self.insert_or_update_edge(s_id, edge_fwd);

                let edge_rev = GraphEdge::new(
                    s_id,
                    desc_id,
                    !link.is_reverse,
                    s_has_tr,
                    s_elev,
                    s_node_desc_id,
                    geom_start,
                    geom_len,
                );
                self.insert_or_update_edge(t_id, edge_rev);
            }
        }
    }

    /// Incorporates a decoded MicroCache cell into the graph.
    pub fn add_micro_cache(&mut self, cache: DecodedMicroCache) {
        self.add_micro_cache_ref(&cache);
    }

    /// Returns the `(lon_idx, lat_idx)` cell coordinates for microdegree coordinate `(ilon, ilat)` if the parent square's divisor is known.
    #[inline]
    pub fn cell_coords_at_microdeg(&self, ilon: i32, ilat: i32) -> Option<(i32, i32)> {
        let lon_deg = ilon.div_euclid(1_000_000);
        let lat_deg = ilat.div_euclid(1_000_000);
        let &divisor = self.cell_divisors.get(&(lon_deg, lat_deg))?;
        if divisor <= 0 {
            return None;
        }
        let cell_size = 1_000_000 / divisor;
        Some((ilon.div_euclid(cell_size), ilat.div_euclid(cell_size)))
    }

    /// Returns true if the `MicroCache` cell containing `(ilon, ilat)` has been checked/loaded
    /// (i.e. its parent `.rd5` segment was available).
    #[inline]
    pub fn is_cell_checked_at_microdeg(&self, ilon: i32, ilat: i32) -> bool {
        let Some(cell) = self.cell_coords_at_microdeg(ilon, ilat) else {
            return false;
        };
        self.loaded_cells.contains_key(&cell)
    }

    /// Lazily loads the `MicroCache` cell containing microdegree coordinate `(ilon, ilat)` if not already attempted.
    #[inline]
    pub fn ensure_cell_at_microdeg(&mut self, ilon: i32, ilat: i32) -> bool {
        let Some(provider) = self.cell_provider.0.clone() else {
            return false;
        };
        let lon_deg = ilon.div_euclid(1_000_000);
        let lat_deg = ilat.div_euclid(1_000_000);
        let divisor = if let Some(&d) = self.cell_divisors.get(&(lon_deg, lat_deg)) {
            d
        } else {
            let d = provider.divisor_for_degree(lon_deg, lat_deg);
            if d <= 0 {
                return false;
            }
            self.cell_divisors.insert((lon_deg, lat_deg), d);
            d
        };
        let cell_size = 1_000_000 / divisor;
        let lon_idx = ilon.div_euclid(cell_size);
        let lat_idx = ilat.div_euclid(cell_size);
        if self.loaded_cells.contains_key(&(lon_idx, lat_idx)) {
            return false;
        }
        match provider.load_cell_shared(lon_deg, lat_deg, lon_idx, lat_idx) {
            Ok(Some((cache, elev_type))) => {
                self.elevation_types.insert((lon_deg, lat_deg), elev_type);
                self.loaded_cells.insert((lon_idx, lat_idx), true);
                self.non_empty_loaded_cells += 1;
                self.add_micro_cache_ref(&cache);
                true
            }
            Ok(None) => {
                self.loaded_cells.insert((lon_idx, lat_idx), false);
                false
            }
            Err(_) => {
                self.cell_divisors.remove(&(lon_deg, lat_deg));
                false
            }
        }
    }

    /// Ensures all `MicroCache` cells overlapping the given microdegree bounding box are loaded.
    pub fn ensure_bbox_cells_loaded(
        &mut self,
        min_ilon: i32,
        min_ilat: i32,
        max_ilon: i32,
        max_ilat: i32,
    ) {
        if !self.has_cell_provider() {
            return;
        }
        if (self.spatial_grid.is_empty() || self.spatial_grid_dirty) && !self.nodes.is_empty() {
            self.spatial_grid.clear();
            for &s_id in self.nodes.keys() {
                let s_pos = super::node::unpack_node_id(s_id);
                let cell = (
                    s_pos.lon.div_euclid(GRID_CELL_SIZE),
                    s_pos.lat.div_euclid(GRID_CELL_SIZE),
                );
                self.spatial_grid.entry(cell).or_default().push(s_id);
            }
            self.spatial_grid_dirty = false;
        } else if self.nodes.is_empty() {
            self.spatial_grid_dirty = false;
        }
        self.track_spatial_grid = true;
        let mut y = min_ilat;
        while y <= max_ilat + MICRO_CACHE_CELL_SIZE {
            let cy = y.min(max_ilat);
            let mut x = min_ilon;
            while x <= max_ilon + MICRO_CACHE_CELL_SIZE {
                let cx = x.min(max_ilon);
                self.ensure_cell_at_microdeg(cx, cy);
                if x >= max_ilon {
                    break;
                }
                x += MICRO_CACHE_CELL_SIZE;
            }
            if y >= max_ilat {
                break;
            }
            y += MICRO_CACHE_CELL_SIZE;
        }
        self.track_spatial_grid = false;
    }

    /// Ensures that for all candidate nodes in the spatial grid range `[min_cx..=max_cx, min_cy..=max_cy]`,
    /// any external link whose geometry is stored in the neighbor cell (`is_reverse && geometry.is_empty()`)
    /// has its neighbor cell loaded before waypoint or track snapping.
    pub fn ensure_external_link_cells_for_grid(
        &mut self,
        min_cx: i32,
        max_cx: i32,
        min_cy: i32,
        max_cy: i32,
    ) {
        if !self.has_cell_provider() || self.spatial_grid.is_empty() {
            return;
        }
        const CELL_GCD: i32 = 6_250;
        let mut target_coords: Vec<(i32, i32)> = Vec::new();
        for cx in min_cx..=max_cx {
            for cy in min_cy..=max_cy {
                if let Some(nodes) = self.spatial_grid.get(&(cx, cy)) {
                    for &s_id in nodes {
                        for e in self.get_edges(s_id) {
                            if e.is_reverse() && e.is_geometry_empty() {
                                let t_pos = e.target_pos();
                                target_coords.push((t_pos.lon, t_pos.lat));
                            }
                        }
                    }
                }
            }
        }
        self.track_spatial_grid = true;
        let mut last_cell = (i32::MIN, i32::MIN);
        for (t_ilon, t_ilat) in target_coords {
            let cell = (t_ilon.div_euclid(CELL_GCD), t_ilat.div_euclid(CELL_GCD));
            if cell != last_cell {
                last_cell = cell;
                self.ensure_cell_at_microdeg(t_ilon, t_ilat);
            }
        }
        self.track_spatial_grid = false;
    }

    /// Ensures that node `s_id` has its own cell and all neighbor cells loaded, and that its
    /// outgoing edges are resolved and moved into `self.flat_edges`.
    /// Returns `(out_edges_start, out_edges_count)`.
    pub fn ensure_node_finalized(&mut self, s_id: u64) -> (u32, u16) {
        if let Some(&slice) = self.node_edge_offsets.get(&s_id) {
            return slice;
        }
        if !self.has_cell_provider() {
            return (0, 0);
        }
        let s_pos = super::node::unpack_node_id(s_id);
        self.ensure_cell_at_microdeg(s_pos.lon, s_pos.lat);
        if !self.is_cell_checked_at_microdeg(s_pos.lon, s_pos.lat) {
            return (0, 0);
        }
        const CELL_GCD: i32 = 6_250; // gcd(12_500, 31_250)
        let mut last_cell = (
            s_pos.lon.div_euclid(CELL_GCD),
            s_pos.lat.div_euclid(CELL_GCD),
        );

        let mut stack_coords = [(0i32, 0i32); 8];
        let mut stack_len = 0usize;
        let mut overflow_coords: Option<Vec<(i32, i32)>> = None;
        if let Some(edges) = self.edges.get(&s_id) {
            if edges.len() <= stack_coords.len() {
                for (i, e) in edges.iter().enumerate() {
                    let t_pos = e.target_pos();
                    stack_coords[i] = (t_pos.lon, t_pos.lat);
                }
                stack_len = edges.len();
            } else {
                overflow_coords = Some(
                    edges
                        .iter()
                        .map(|e| {
                            let t_pos = e.target_pos();
                            (t_pos.lon, t_pos.lat)
                        })
                        .collect(),
                );
            }
        }

        if let Some(coords) = overflow_coords {
            for (t_ilon, t_ilat) in coords {
                let cell = (t_ilon.div_euclid(CELL_GCD), t_ilat.div_euclid(CELL_GCD));
                if cell != last_cell {
                    last_cell = cell;
                    self.ensure_cell_at_microdeg(t_ilon, t_ilat);
                }
            }
        } else {
            for &(t_ilon, t_ilat) in &stack_coords[..stack_len] {
                let cell = (t_ilon.div_euclid(CELL_GCD), t_ilat.div_euclid(CELL_GCD));
                if cell != last_cell {
                    last_cell = cell;
                    self.ensure_cell_at_microdeg(t_ilon, t_ilat);
                }
            }
        }

        let Some(edges) = self.edges.remove(&s_id) else {
            if self.nodes.contains_key(&s_id) {
                self.node_edge_offsets.insert(s_id, (0, 0));
            }
            return (0, 0);
        };

        let start = self.flat_edges.len() as u32;
        let count = edges.len() as u16;
        let base_edge_idx = self.total_edges as u32;
        if start != base_edge_idx {
            self.edge_idx_is_flat = false;
        }
        self.total_edges += edges.len();
        let mut has_self_loop = false;

        for (e_i, mut edge) in edges.into_iter().enumerate() {
            let edge_idx = base_edge_idx + e_i as u32;
            edge.edge_idx = edge_idx;
            let target_id = edge.target_id;
            let target_pos = edge.target_pos();
            if let Some(target_node) = self.nodes.get(&target_id) {
                if edge.target_selev == i16::MIN && target_node.selev != i16::MIN {
                    edge.target_selev = target_node.selev;
                }
                edge.target_node_desc_id = target_node.node_desc_id;
                edge.set_has_target_tr(target_node.has_tr);
            }
            if edge.is_geometry_empty() {
                edge.geom_or_dist = spatial::distance(s_pos, target_pos).round().max(1.0) as u32;
            }
            let is_self_loop = target_id == s_id;
            if is_self_loop {
                has_self_loop = true;
            }
            let target_cell_checked =
                self.is_cell_checked_at_microdeg(target_pos.lon, target_pos.lat);
            let t_offset = if is_self_loop {
                None
            } else {
                self.node_edge_offsets.get(&target_id).copied()
            };
            let is_dead = if is_self_loop || !target_cell_checked {
                false
            } else if let Some(&parent) = self.dead_end_parents.get(&target_id) {
                parent == s_id
            } else if let Some((t_start, t_count)) = t_offset {
                if t_count == 0 {
                    true
                } else {
                    let t_slice =
                        &self.flat_edges[t_start as usize..(t_start as usize + t_count as usize)];
                    let only_s = t_slice.iter().all(|te| te.target_id == s_id);
                    if only_s {
                        self.dead_end_parents.insert(target_id, s_id);
                    }
                    only_s
                }
            } else if let Some(t_edges) = self.edges.get(&target_id) {
                let only_s = !t_edges.is_empty() && t_edges.iter().all(|te| te.target_id == s_id);
                if only_s {
                    self.dead_end_parents.insert(target_id, s_id);
                }
                only_s
            } else {
                !self.nodes.contains_key(&target_id)
            };
            edge.set_target_dead_end(is_dead);

            if let Some((t_start, t_count)) = t_offset {
                edge.target_edges_start = t_start;
                edge.target_edges_count = t_count;
                let t_start_idx = t_start as usize;
                let t_end = t_start_idx + t_count as usize;
                let desc_id = edge.desc_id();
                let is_rev = edge.is_reverse();
                let mut exact_rev: Option<usize> = None;
                let mut fallback_rev: Option<usize> = None;
                for (offset, rev_edge) in self.flat_edges[t_start_idx..t_end].iter_mut().enumerate()
                {
                    if rev_edge.target_id == s_id {
                        rev_edge.target_edges_start = start;
                        rev_edge.target_edges_count = count;
                        if exact_rev.is_none()
                            && rev_edge.desc_id() == desc_id
                            && rev_edge.is_reverse() != is_rev
                            && rev_edge.rev_edge_idx == u32::MAX
                        {
                            exact_rev = Some(t_start_idx + offset);
                        } else if fallback_rev.is_none() {
                            fallback_rev = Some(t_start_idx + offset);
                        }
                    }
                }
                if let Some(rev_idx) = exact_rev.or(fallback_rev) {
                    edge.rev_edge_idx = self.flat_edges[rev_idx].edge_idx;
                    if self.flat_edges[rev_idx].rev_edge_idx == u32::MAX {
                        self.flat_edges[rev_idx].rev_edge_idx = edge_idx;
                    }
                }
            }
            self.flat_edges.push(edge);
        }
        self.node_edge_offsets.insert(s_id, (start, count));
        if has_self_loop {
            let s_idx = start as usize;
            let e_idx = s_idx + count as usize;
            for i in s_idx..e_idx {
                if self.flat_edges[i].target_id != s_id {
                    continue;
                }
                self.flat_edges[i].target_edges_start = start;
                self.flat_edges[i].target_edges_count = count;
                if self.flat_edges[i].rev_edge_idx != u32::MAX {
                    continue;
                }
                let edge_idx = self.flat_edges[i].edge_idx;
                let desc_id = self.flat_edges[i].desc_id();
                let is_rev = self.flat_edges[i].is_reverse();
                let mut exact_rev: Option<usize> = None;
                let mut fallback_rev: Option<usize> = None;
                for (offset, cand) in self.flat_edges[s_idx..e_idx].iter().enumerate() {
                    let j = s_idx + offset;
                    if j == i || cand.target_id != s_id {
                        continue;
                    }
                    if cand.desc_id() == desc_id
                        && cand.is_reverse() != is_rev
                        && cand.rev_edge_idx == u32::MAX
                    {
                        exact_rev = Some(j);
                        break;
                    } else if fallback_rev.is_none() {
                        fallback_rev = Some(j);
                    }
                }
                if let Some(rev_j) = exact_rev.or(fallback_rev) {
                    self.flat_edges[i].rev_edge_idx = self.flat_edges[rev_j].edge_idx;
                    if self.flat_edges[rev_j].rev_edge_idx == u32::MAX {
                        self.flat_edges[rev_j].rev_edge_idx = edge_idx;
                    }
                }
            }
        }
        self.is_resolved = true;
        (start, count)
    }

    /// Returns the number of nodes in the graph.
    #[inline]
    pub fn node_count(&self) -> usize {
        self.nodes.len()
    }

    /// Returns total number of directed edges in the graph.
    pub fn edge_count(&self) -> usize {
        self.flat_edges.len() + self.edges.values().map(|v| v.len()).sum::<usize>()
    }

    /// Snaps a geographic coordinate described by [`SnapRequest`] to the nearest accessible road edge,
    /// lazily loading `1/80°` cells around the coordinate if a `CellProvider` is attached.
    pub fn snap_lazy(
        &mut self,
        req: SnapRequest<'_>,
        evaluator: &mut ProfileEvaluator,
        lookups: &LookupData,
    ) -> Option<MatchedWaypoint> {
        if self.has_cell_provider() {
            let wp_lon = spatial::lon_to_ilon(req.lon_deg);
            let wp_lat = spatial::lat_to_ilat(req.lat_deg);
            let scales = spatial::get_lon_lat_to_meter_scales(wp_lat);
            let max_dlon = (req.max_distance_m / scales[0]).ceil() as i32 + 500;
            let max_dlat = (req.max_distance_m / scales[1]).ceil() as i32 + 500;
            let min_lon = wp_lon - max_dlon;
            let max_lon = wp_lon + max_dlon;
            let min_lat = wp_lat - max_dlat;
            let max_lat = wp_lat + max_dlat;

            let min_cx = (min_lon - 20000).div_euclid(GRID_CELL_SIZE);
            let max_cx = (max_lon + 20000).div_euclid(GRID_CELL_SIZE);
            let min_cy = (min_lat - 20000).div_euclid(GRID_CELL_SIZE);
            let max_cy = (max_lat + 20000).div_euclid(GRID_CELL_SIZE);

            self.ensure_bbox_cells_loaded(
                min_cx * GRID_CELL_SIZE,
                min_cy * GRID_CELL_SIZE,
                (max_cx + 1) * GRID_CELL_SIZE,
                (max_cy + 1) * GRID_CELL_SIZE,
            );
            self.ensure_external_link_cells_for_grid(min_cx, max_cx, min_cy, max_cy);
        }

        let res = self.snap(req, evaluator, lookups);
        if let Some(ref mwp) = res {
            if self.has_cell_provider() {
                self.ensure_node_finalized(mwp.node1.node_id());
                self.ensure_node_finalized(mwp.node2.node_id());
            }
        }
        res
    }

    /// Returns true if the undirected passable component containing `(s_id, t_id)` has at least `min_nodes` nodes.
    /// Rejects isolated OSM micro-islands (such as courtyard service roads surrounded by footways or private ways).
    #[inline]
    pub fn is_connected_passable_edge(
        &self,
        s_id: u64,
        t_id: u64,
        min_nodes: usize,
        evaluator: &mut ProfileEvaluator,
        lookups: &LookupData,
        way_lookup_buf: &mut [i32],
    ) -> bool {
        if min_nodes <= 1 {
            return true;
        }
        let mut stack_seen = [0u64; 12];
        let mut heap_seen = if min_nodes > stack_seen.len() {
            vec![0u64; min_nodes]
        } else {
            Vec::new()
        };
        let seen: &mut [u64] = if min_nodes > stack_seen.len() {
            &mut heap_seen
        } else {
            &mut stack_seen[..min_nodes]
        };
        let mut count = 0usize;
        seen[count] = s_id;
        count += 1;
        if t_id != s_id {
            seen[count] = t_id;
            count += 1;
        }
        let mut head = 0usize;
        while head < count && count < min_nodes {
            let u = seen[head];
            head += 1;
            for e in self.get_edges(u) {
                if seen[..count].contains(&e.target_id) {
                    continue;
                }
                let Some(desc_bytes) = e.description(self) else {
                    continue;
                };
                let is_rev = e.is_reverse();
                lookups.way.decode_into(way_lookup_buf, is_rev, desc_bytes);
                let mut passable = evaluator.evaluate_way(way_lookup_buf).costfactor < 9999.0;
                if !passable {
                    lookups.way.decode_into(way_lookup_buf, !is_rev, desc_bytes);
                    passable = evaluator.evaluate_way(way_lookup_buf).costfactor < 9999.0;
                }
                if passable {
                    seen[count] = e.target_id;
                    count += 1;
                    if count >= min_nodes {
                        return true;
                    }
                }
            }
        }
        count >= min_nodes
    }

    /// Snaps a geographic coordinate described by [`SnapRequest`] to the nearest accessible road edge.
    pub fn snap(
        &self,
        req: SnapRequest<'_>,
        evaluator: &mut ProfileEvaluator,
        lookups: &LookupData,
    ) -> Option<MatchedWaypoint> {
        let wp_lon = spatial::lon_to_ilon(req.lon_deg);
        let wp_lat = spatial::lat_to_ilat(req.lat_deg);

        let mut mwp = MatchedWaypoint::with_direction(
            req.name,
            Point2D::new(wp_lon, wp_lat),
            req.max_distance_m,
            req.direction_to_next,
        );
        let mut found = false;
        let is_from = req.name == "from";

        // Bounding box filter for quick rejection
        let scales = spatial::get_lon_lat_to_meter_scales(wp_lat);
        let max_dlon = (req.max_distance_m / scales[0]).ceil() as i32 + 500;
        let max_dlat = (req.max_distance_m / scales[1]).ceil() as i32 + 500;

        let mut min_lon = wp_lon - max_dlon;
        let mut max_lon = wp_lon + max_dlon;
        let mut min_lat = wp_lat - max_dlat;
        let mut max_lat = wp_lat + max_dlat;

        let mut way_lookup_buf = vec![0i32; lookups.way.names.len()];
        let mut poly: Vec<Point3D> = Vec::with_capacity(32);

        let mut candidate_nodes: Vec<u64> = Vec::new();
        if !self.spatial_grid.is_empty() && !self.spatial_grid_dirty {
            let min_cx = (min_lon - 20000).div_euclid(GRID_CELL_SIZE);
            let max_cx = (max_lon + 20000).div_euclid(GRID_CELL_SIZE);
            let min_cy = (min_lat - 20000).div_euclid(GRID_CELL_SIZE);
            let max_cy = (max_lat + 20000).div_euclid(GRID_CELL_SIZE);
            for cx in min_cx..=max_cx {
                for cy in min_cy..=max_cy {
                    if let Some(nodes) = self.spatial_grid.get(&(cx, cy)) {
                        candidate_nodes.extend_from_slice(nodes);
                    }
                }
            }
        }

        let node_iter: Box<dyn Iterator<Item = u64> + '_> = if !candidate_nodes.is_empty() {
            Box::new(candidate_nodes.into_iter())
        } else if self.is_resolved {
            Box::new(
                self.node_edge_offsets
                    .keys()
                    .copied()
                    .chain(self.edges.keys().copied()),
            )
        } else {
            Box::new(self.edges.keys().copied())
        };

        for s_id in node_iter {
            let s_pos = super::node::unpack_node_id(s_id);
            let s_ilon = s_pos.lon;
            let s_ilat = s_pos.lat;

            // Check if source node is reasonably near the bounding box
            if s_ilon < min_lon - 50000 || s_ilon > max_lon + 50000 {
                continue;
            }
            if s_ilat < min_lat - 50000 || s_ilat > max_lat + 50000 {
                continue;
            }

            let Some(source_node) = self.nodes.get(&s_id) else {
                continue;
            };

            let edge_vec = self.get_edges(s_id);
            if edge_vec.is_empty() {
                continue;
            }

            for edge in edge_vec {
                let t_pos = edge.target_pos();
                let edge_min_lon = s_ilon.min(t_pos.lon);
                let edge_max_lon = s_ilon.max(t_pos.lon);
                let edge_min_lat = s_ilat.min(t_pos.lat);
                let edge_max_lat = s_ilat.max(t_pos.lat);

                let margin = if edge.is_geometry_empty() { 0 } else { 10000 };
                if edge_max_lon + margin < min_lon
                    || edge_min_lon - margin > max_lon
                    || edge_max_lat + margin < min_lat
                    || edge_min_lat - margin > max_lat
                {
                    continue;
                }

                let Some(desc_bytes) = edge.description(self) else {
                    continue;
                };

                let t_elev = if edge.target_selev != i16::MIN {
                    edge.target_selev
                } else {
                    self.nodes
                        .get(&edge.target_id)
                        .map(|n| n.selev)
                        .unwrap_or(source_node.selev)
                };

                edge.fill_polyline(
                    self,
                    &mut poly,
                    source_node.ilon,
                    source_node.ilat,
                    source_node.selev,
                    t_elev,
                );

                let mut edge_valid: Option<bool> = None;
                for i in 0..poly.len() - 1 {
                    let p1 = &poly[i];
                    let p2 = &poly[i + 1];

                    // Segment bounding box check
                    let seg_min_lon = p1.lon.min(p2.lon);
                    let seg_max_lon = p1.lon.max(p2.lon);
                    let seg_min_lat = p1.lat.min(p2.lat);
                    let seg_max_lat = p1.lat.max(p2.lat);

                    if seg_max_lon < min_lon
                        || seg_min_lon > max_lon
                        || seg_max_lat < min_lat
                        || seg_min_lat > max_lat
                    {
                        continue;
                    }

                    let mut cand_mwp = MatchedWaypoint {
                        name: String::new(),
                        waypoint: mwp.waypoint,
                        crosspoint: mwp.crosspoint,
                        node1: mwp.node1,
                        node2: mwp.node2,
                        radius: mwp.radius,
                        direction_to_next: mwp.direction_to_next,
                        direction_diff: mwp.direction_diff,
                    };

                    if !WaypointMatcher::check_segment(
                        &mut cand_mwp,
                        p1.to_2d(),
                        p2.to_2d(),
                        Point2D::new(source_node.ilon, source_node.ilat),
                        t_pos,
                    ) {
                        continue;
                    }

                    let valid = *edge_valid.get_or_insert_with(|| {
                        lookups
                            .way
                            .decode_into(&mut way_lookup_buf, edge.is_reverse(), desc_bytes);
                        if is_from && !evaluator.profile.check_start_way_decoded(&way_lookup_buf) {
                            return false;
                        }
                        let way_cost = evaluator.evaluate_way(&way_lookup_buf);
                        if way_cost.costfactor >= 9999.0 {
                            return false;
                        }
                        self.is_connected_passable_edge(
                            s_id,
                            edge.target_id,
                            6,
                            evaluator,
                            lookups,
                            &mut way_lookup_buf,
                        )
                    });
                    if !valid {
                        break;
                    }

                    mwp.radius = cand_mwp.radius;
                    mwp.crosspoint = cand_mwp.crosspoint;
                    mwp.node1 = cand_mwp.node1;
                    mwp.node2 = cand_mwp.node2;
                    mwp.direction_diff = cand_mwp.direction_diff;
                    found = true;

                    let cur_dlon = (mwp.radius / scales[0]).ceil() as i32 + 50;
                    let cur_dlat = (mwp.radius / scales[1]).ceil() as i32 + 50;
                    min_lon = wp_lon - cur_dlon;
                    max_lon = wp_lon + cur_dlon;
                    min_lat = wp_lat - cur_dlat;
                    max_lat = wp_lat + cur_dlat;
                }
            }
        }

        if found {
            Some(mwp)
        } else {
            None
        }
    }

    /// Resolves target node elevation and node description presence for all edges.
    ///
    /// Precomputes dead-end subtrees via iterative topological leaf peeling matching
    /// Java class `btools.mapaccess.OsmNodesMap`:
    /// Nodes with 0 or 1 outgoing target are peeled as leaves. Each leaf records its
    /// parent node in `dead_end_parents`. When a parent node loses all but one remaining
    /// target, it is in turn peeled into the queue. During routing search, edges leading
    /// into dead-end subtrees are fast-skipped unless the target waypoint lies within that subtree.
    pub fn resolve_edge_target_elevations(&mut self) {
        let num_active = self.edges.len();
        let total_edge_count: usize = self.edges.values().map(Vec::len).sum();

        // Order nodes spatially (Morton Z-order) so neighboring road segments sit together
        // in `flat_edges`, `edge_flags`, and `open_slots`.
        let mut ordered_nodes: Vec<(u64, u64)> = self
            .edges
            .keys()
            .map(|&s_id| {
                let p = unpack_node_id(s_id);
                (morton_2d(p.lon as u32, p.lat as u32), s_id)
            })
            .collect();
        #[cfg(feature = "rayon")]
        ordered_nodes.par_sort_unstable_by_key(|&(k, _)| k);
        #[cfg(not(feature = "rayon"))]
        ordered_nodes.sort_unstable_by_key(|&(k, _)| k);

        let mut active_ids: Vec<u64> = Vec::with_capacity(num_active);
        let mut id_to_rank: FastHashMap<u64, u32> =
            FastHashMap::with_capacity_and_hasher(num_active, Default::default());
        let mut dense_offsets: Vec<(u32, u16)> = Vec::with_capacity(num_active);
        let mut flat_edges: Vec<GraphEdge> = Vec::with_capacity(total_edge_count);

        for (rank, &(_, s_id)) in ordered_nodes.iter().enumerate() {
            active_ids.push(s_id);
            id_to_rank.insert(s_id, rank as u32);
            let edges = self.edges.get_mut(&s_id).unwrap();
            let start = flat_edges.len() as u32;
            let count = edges.len() as u16;
            dense_offsets.push((start, count));
            flat_edges.append(edges);
        }

        let edge_target_rank: Vec<u32> = flat_edges
            .iter()
            .map(|e| id_to_rank.get(&e.target_id).copied().unwrap_or(u32::MAX))
            .collect();

        self.finalize_dense_csr(
            active_ids,
            dense_offsets,
            flat_edges,
            edge_target_rank,
            false,
        );
        self.edges.clear();
        self.edges.shrink_to_fit();
    }

    /// Bulk-loads decoded MicroCache cells directly into Morton-ordered CSR `flat_edges` via a
    /// two-pass fill, avoiding per-node `Vec<GraphEdge>` heap allocations in `self.edges`.
    fn load_micro_caches_bulk(&mut self, caches: &[DecodedMicroCache]) {
        let (mut est_primary, mut est_links, mut est_geom) = (0usize, 0usize, 0usize);
        for c in caches {
            est_primary += c.nodes.len();
            for n in &c.nodes {
                est_links += n.links.len();
                for l in &n.links {
                    est_geom += l.geometry.len().min(u16::MAX as usize);
                }
            }
        }
        let est_total_nodes = est_primary + est_primary / 8;
        self.nodes.reserve(est_total_nodes);
        self.geometry_pool.reserve(est_geom);

        let mut node_to_idx: FastHashMap<u64, u32> =
            FastHashMap::with_capacity_and_hasher(est_total_nodes, Default::default());
        let mut node_ids: Vec<u64> = Vec::with_capacity(est_total_nodes);
        let mut raw_deg: Vec<u32> = Vec::with_capacity(est_total_nodes);
        let mut node_indices: Vec<u32> = Vec::with_capacity(est_primary);
        let mut link_targets: Vec<u32> = Vec::with_capacity(est_links);
        let intern_node = |id: u64,
                           map: &mut FastHashMap<u64, u32>,
                           ids: &mut Vec<u64>,
                           deg: &mut Vec<u32>|
         -> u32 {
            *map.entry(id).or_insert_with(|| {
                let idx = ids.len() as u32;
                ids.push(id);
                deg.push(0);
                idx
            })
        };

        // Pass 1: insert nodes, intern node descriptions and turn restrictions, and count degrees.
        for cache in caches {
            for node in &cache.nodes {
                let s_id = make_node_id(node.ilon, node.ilat);
                let s_has_tr = !node.turn_restrictions.is_empty();
                if s_has_tr {
                    self.turn_restrictions
                        .insert(s_id, node.turn_restrictions.clone());
                }
                let s_node_desc_id = self.get_or_intern_node_description(
                    node.node_tags.as_ref().map(|t| t.data.as_slice()),
                );
                self.nodes.insert(
                    s_id,
                    OsmNode {
                        ilon: node.ilon,
                        ilat: node.ilat,
                        node_desc_id: s_node_desc_id,
                        selev: node.selev,
                        has_tr: s_has_tr,
                    },
                );
                if node.links.is_empty() {
                    continue;
                }
                let s_idx = intern_node(s_id, &mut node_to_idx, &mut node_ids, &mut raw_deg);
                node_indices.push(s_idx);
                raw_deg[s_idx as usize] += node.links.len() as u32;

                for link in &node.links {
                    let t_id = make_node_id(link.target_lon, link.target_lat);
                    self.nodes
                        .entry(t_id)
                        .or_insert_with(|| OsmNode::new(link.target_lon, link.target_lat));
                    let t_idx = intern_node(t_id, &mut node_to_idx, &mut node_ids, &mut raw_deg);
                    link_targets.push(t_idx);
                    raw_deg[t_idx as usize] += 1;
                }
            }
        }
        drop(node_to_idx);

        // Order active nodes by Morton Z-order and compute raw CSR slice offsets.
        let num_active = node_ids.len();
        let mut ordered: Vec<(u64, u32)> = (0..num_active)
            .map(|i| {
                let p = unpack_node_id(node_ids[i]);
                (morton_2d(p.lon as u32, p.lat as u32), i as u32)
            })
            .collect();
        #[cfg(feature = "rayon")]
        ordered.par_sort_unstable_by_key(|&(k, _)| k);
        #[cfg(not(feature = "rayon"))]
        ordered.sort_unstable_by_key(|&(k, _)| k);

        let mut morton_rank: Vec<u32> = vec![0; num_active];
        let mut active_ids: Vec<u64> = Vec::with_capacity(num_active);
        let mut csr_start: Vec<u32> = Vec::with_capacity(num_active);
        let mut cursor = 0u32;
        for (rank, &(_, orig_idx)) in ordered.iter().enumerate() {
            morton_rank[orig_idx as usize] = rank as u32;
            active_ids.push(node_ids[orig_idx as usize]);
            csr_start.push(cursor);
            cursor += raw_deg[orig_idx as usize];
        }
        drop((ordered, node_ids, raw_deg));

        let total_raw = cursor as usize;
        let mut csr_end = csr_start.clone();
        let mut flat_edges =
            vec![GraphEdge::new(0, NO_DESC, false, false, i16::MIN, NO_DESC, 0, 0); total_raw];
        let mut edge_target_rank = vec![0u32; total_raw];

        // Pass 2: fill CSR slices directly in Morton order with in-place duplicate merging.
        let (mut node_cursor, mut link_cursor) = (0usize, 0usize);
        for cache in caches {
            for node in &cache.nodes {
                if node.links.is_empty() {
                    continue;
                }
                let s_rank = morton_rank[node_indices[node_cursor] as usize];
                node_cursor += 1;
                let s_id = active_ids[s_rank as usize];

                for link in &node.links {
                    let t_rank = morton_rank[link_targets[link_cursor] as usize];
                    link_cursor += 1;
                    let t_id = active_ids[t_rank as usize];
                    let desc_id = self.get_or_intern_description(
                        link.way_tags.as_ref().map(|t| t.data.as_slice()),
                    );
                    let (geom_start, geom_len) = if link.geometry.is_empty() {
                        (0, 0)
                    } else {
                        let start = self.geometry_pool.len() as u32;
                        let len = link.geometry.len().min(u16::MAX as usize);
                        self.geometry_pool.extend_from_slice(&link.geometry[..len]);
                        (start, len as u16)
                    };

                    for (src_r, dst_r, dst_id, is_rev) in [
                        (s_rank, t_rank, t_id, link.is_reverse),
                        (t_rank, s_rank, s_id, !link.is_reverse),
                    ] {
                        let edge = GraphEdge::new(
                            dst_id,
                            desc_id,
                            is_rev,
                            false,
                            i16::MIN,
                            NO_DESC,
                            geom_start,
                            geom_len,
                        );
                        let start = csr_start[src_r as usize] as usize;
                        let end = csr_end[src_r as usize] as usize;
                        if let Some(ex) = flat_edges[start..end]
                            .iter_mut()
                            .find(|ex| edges_match(ex, &edge))
                        {
                            merge_edge(ex, edge);
                        } else {
                            flat_edges[end] = edge;
                            edge_target_rank[end] = dst_r;
                            csr_end[src_r as usize] = (end + 1) as u32;
                        }
                    }
                }
            }
        }
        drop((node_indices, link_targets, morton_rank));

        // Compact duplicate-merge gaps in one linear pass.
        let mut dense_offsets: Vec<(u32, u16)> = Vec::with_capacity(num_active);
        let mut write_pos = 0usize;
        for rank in 0..num_active {
            let (s, e) = (csr_start[rank] as usize, csr_end[rank] as usize);
            let count = e - s;
            if write_pos != s && count > 0 {
                flat_edges.copy_within(s..e, write_pos);
                edge_target_rank.copy_within(s..e, write_pos);
            }
            dense_offsets.push((write_pos as u32, count as u16));
            write_pos += count;
        }
        flat_edges.truncate(write_pos);
        edge_target_rank.truncate(write_pos);
        drop((csr_start, csr_end));

        self.finalize_dense_csr(
            active_ids,
            dense_offsets,
            flat_edges,
            edge_target_rank,
            true,
        );
    }

    /// Runs dense XOR-neighbor dead-end peeling, parallel edge attribute & counterlink resolution,
    /// and spatial-grid indexing on compacted CSR arrays.
    fn finalize_dense_csr(
        &mut self,
        active_ids: Vec<u64>,
        dense_offsets: Vec<(u32, u16)>,
        mut flat_edges: Vec<GraphEdge>,
        edge_target_rank: Vec<u32>,
        is_symmetric: bool,
    ) {
        const NOT_DEAD: u32 = u32::MAX;
        const DEAD_ISOLATED: u32 = u32::MAX - 1;

        let num_active = active_ids.len();
        let total_edges = flat_edges.len();

        let mut unique_deg: Vec<u16> = vec![0; num_active];
        let mut xor_nbr: Vec<u32> = vec![0; num_active];
        let mut dead_parent: Vec<u32> = vec![NOT_DEAD; num_active];
        let mut started_ge2: Vec<u8> = vec![0; num_active];
        let mut queue: Vec<u32> = Vec::with_capacity(num_active / 4);
        let mut dead_end_parents: FastHashMap<u64, u64> =
            FastHashMap::with_capacity_and_hasher(num_active / 4, Default::default());

        // 1. Dense leaf peeling with zero per-node heap allocations for degree <= 16.
        let mut overflow: Vec<u64> = Vec::new();
        for rank in 0..num_active {
            let (s, c) = (
                dense_offsets[rank].0 as usize,
                dense_offsets[rank].1 as usize,
            );
            let mut stack_ids = [0u64; 16];
            let mut uniq_len = 0usize;
            let mut xor_r = 0u32;
            let (mut first_id, mut first_rank) = (0u64, NOT_DEAD);
            overflow.clear();
            for i in s..s + c {
                let tid = flat_edges[i].target_id;
                let is_dup = if c <= 16 {
                    stack_ids[..uniq_len].contains(&tid)
                } else {
                    overflow.contains(&tid)
                };
                if !is_dup {
                    let r = edge_target_rank[i];
                    if uniq_len == 0 {
                        first_id = tid;
                        first_rank = r;
                    }
                    if c <= 16 {
                        stack_ids[uniq_len] = tid;
                    } else {
                        overflow.push(tid);
                    }
                    uniq_len += 1;
                    xor_r ^= r;
                }
            }
            match uniq_len {
                0 => {
                    dead_parent[rank] = DEAD_ISOLATED;
                    queue.push(rank as u32);
                }
                1 if first_rank < DEAD_ISOLATED => {
                    dead_parent[rank] = first_rank;
                    queue.push(rank as u32);
                }
                1 => {
                    dead_end_parents.insert(active_ids[rank], first_id);
                }
                _ => {
                    unique_deg[rank] = uniq_len as u16;
                    xor_nbr[rank] = xor_r;
                    started_ge2[rank] = 1;
                }
            }
        }

        while let Some(leaf) = queue.pop() {
            let p = dead_parent[leaf as usize];
            if p >= DEAD_ISOLATED {
                continue;
            }
            let pu = p as usize;
            if started_ge2[pu] == 0 || unique_deg[pu] == 0 {
                continue;
            }
            if !is_symmetric {
                let (ps, pc) = dense_offsets[pu];
                if !edge_target_rank[ps as usize..ps as usize + pc as usize].contains(&leaf) {
                    continue;
                }
            }
            unique_deg[pu] -= 1;
            xor_nbr[pu] ^= leaf;
            if unique_deg[pu] == 1 {
                let gp = xor_nbr[pu];
                if gp < DEAD_ISOLATED {
                    dead_parent[pu] = gp;
                    queue.push(p);
                } else {
                    let (ps, pc) = dense_offsets[pu];
                    if let Some(i) = (ps as usize..ps as usize + pc as usize)
                        .find(|&i| edge_target_rank[i] == NOT_DEAD)
                    {
                        dead_end_parents.insert(active_ids[pu], flat_edges[i].target_id);
                    }
                }
            } else if unique_deg[pu] == 0 {
                dead_parent[pu] = DEAD_ISOLATED;
                queue.push(p);
            }
        }

        for (rank, &dp) in dead_parent.iter().enumerate() {
            if dp == DEAD_ISOLATED {
                dead_end_parents.insert(active_ids[rank], 0);
            } else if dp != NOT_DEAD {
                dead_end_parents.insert(active_ids[rank], active_ids[dp as usize]);
            }
        }

        // 2. Extract dense target node metadata once so edge finalization needs zero hash lookups.
        let node_meta: Vec<(i16, u32, bool, bool)> = active_ids
            .iter()
            .map(|id| {
                self.nodes
                    .get(id)
                    .map(|n| (n.selev, n.node_desc_id, n.has_tr, true))
                    .unwrap_or((i16::MIN, NO_DESC, false, false))
            })
            .collect();

        // 3. Resolve bidirectional counterlink indices across dense CSR slices.
        let chunk_nodes = (num_active / 64).max(1024);
        let chunks: Vec<(usize, usize)> = (0..num_active)
            .step_by(chunk_nodes)
            .map(|r0| (r0, (r0 + chunk_nodes).min(num_active)))
            .collect();
        let resolve_rev_chunk = |(r0, r1): (usize, usize)| -> Vec<u32> {
            let e0 = dense_offsets[r0].0 as usize;
            let e1 = if r1 < num_active {
                dense_offsets[r1].0 as usize
            } else {
                total_edges
            };
            let mut local = Vec::with_capacity(e1 - e0);
            for s_rank in r0..r1 {
                let source_id = active_ids[s_rank];
                let (s_start, s_count) = dense_offsets[s_rank];
                for i in (s_start as usize)..(s_start as usize + s_count as usize) {
                    let t_rank = edge_target_rank[i];
                    let mut matched_rev = u32::MAX;
                    if t_rank < DEAD_ISOLATED {
                        let desc_id = flat_edges[i].desc_id();
                        let is_rev = flat_edges[i].is_reverse();
                        let (t_start, t_count) = dense_offsets[t_rank as usize];
                        let t_end = t_start as usize + t_count as usize;
                        for (rev_idx, rev_edge) in flat_edges
                            .iter()
                            .enumerate()
                            .take(t_end)
                            .skip(t_start as usize)
                        {
                            if rev_edge.target_id == source_id {
                                if rev_edge.desc_id() == desc_id && rev_edge.is_reverse() != is_rev
                                {
                                    matched_rev = rev_idx as u32;
                                    break;
                                } else if matched_rev == u32::MAX {
                                    matched_rev = rev_idx as u32;
                                }
                            }
                        }
                    }
                    local.push(matched_rev);
                }
            }
            local
        };

        #[cfg(feature = "rayon")]
        let rev_parts: Vec<Vec<u32>> = chunks.par_iter().copied().map(resolve_rev_chunk).collect();
        #[cfg(not(feature = "rayon"))]
        let rev_parts: Vec<Vec<u32>> = chunks.iter().copied().map(resolve_rev_chunk).collect();

        // 4. Populate edge indices, target metadata, straight distances, dead-end flags, and counterlinks.
        let nodes_ref = &self.nodes;
        let mut tasks = Vec::with_capacity(chunks.len());
        let mut rest = flat_edges.as_mut_slice();
        for ((r0, r1), rev_chunk) in chunks.into_iter().zip(rev_parts) {
            let e0 = dense_offsets[r0].0 as usize;
            let (head, tail) = rest.split_at_mut(rev_chunk.len());
            tasks.push((r0, r1, e0, head, rev_chunk));
            rest = tail;
        }
        let apply_chunk =
            |(r0, r1, base_edge, slice, rev_chunk): (_, _, _, &mut [GraphEdge], Vec<u32>)| {
                for s_rank in r0..r1 {
                    let s_pos = unpack_node_id(active_ids[s_rank]);
                    let (start, count) = dense_offsets[s_rank];
                    let local_start = start as usize - base_edge;
                    for (offset, edge) in slice[local_start..local_start + count as usize]
                        .iter_mut()
                        .enumerate()
                    {
                        let global_i = start as usize + offset;
                        edge.edge_idx = global_i as u32;
                        edge.rev_edge_idx = rev_chunk[local_start + offset];
                        let t_rank = edge_target_rank[global_i];
                        if t_rank < DEAD_ISOLATED {
                            let (t_selev, t_ndesc, t_tr, t_in_nodes) = node_meta[t_rank as usize];
                            if edge.target_selev == i16::MIN && t_selev != i16::MIN {
                                edge.target_selev = t_selev;
                            }
                            edge.target_node_desc_id = t_ndesc;
                            edge.set_has_target_tr(t_tr);
                            let (ts, tc) = dense_offsets[t_rank as usize];
                            edge.target_edges_start = ts;
                            edge.target_edges_count = tc;
                            let dp = dead_parent[t_rank as usize];
                            edge.set_target_dead_end(if dp != NOT_DEAD {
                                dp == s_rank as u32
                            } else {
                                !t_in_nodes
                            });
                        } else {
                            if let Some(target_node) = nodes_ref.get(&edge.target_id) {
                                if edge.target_selev == i16::MIN && target_node.selev != i16::MIN {
                                    edge.target_selev = target_node.selev;
                                }
                                edge.target_node_desc_id = target_node.node_desc_id;
                                edge.set_has_target_tr(target_node.has_tr);
                                edge.set_target_dead_end(false);
                            } else {
                                edge.set_target_dead_end(true);
                            }
                            edge.target_edges_start = 0;
                            edge.target_edges_count = 0;
                        }
                        if edge.is_geometry_empty() {
                            edge.geom_or_dist =
                                spatial::distance(s_pos, edge.target_pos()).round().max(1.0) as u32;
                        }
                    }
                }
            };
        #[cfg(feature = "rayon")]
        tasks.into_par_iter().for_each(apply_chunk);
        #[cfg(not(feature = "rayon"))]
        tasks.into_iter().for_each(apply_chunk);

        // 5. Build `node_edge_offsets` and `spatial_grid`.
        let mut node_edge_offsets =
            FastHashMap::with_capacity_and_hasher(num_active, Default::default());
        self.spatial_grid.clear();
        for rank in 0..num_active {
            let s_id = active_ids[rank];
            node_edge_offsets.insert(s_id, dense_offsets[rank]);
            let pos = unpack_node_id(s_id);
            let cell = (
                pos.lon.div_euclid(GRID_CELL_SIZE),
                pos.lat.div_euclid(GRID_CELL_SIZE),
            );
            self.spatial_grid.entry(cell).or_default().push(s_id);
        }

        self.spatial_grid_dirty = false;
        self.total_edges = total_edges;
        self.flat_edges = flat_edges;
        self.node_edge_offsets = node_edge_offsets;
        self.dead_end_parents = dead_end_parents;
        self.is_resolved = true;
        self.edge_idx_is_flat = true;
    }

    /// Loads only the MicroCache sub-cells overlapping `bbox` into the graph.
    pub fn load_bounding_box(
        &mut self,
        tile_mgr: &mut crate::rd5::tile_manager::TileManager,
        bbox: BoundingBox,
    ) -> std::io::Result<usize> {
        let decoded = tile_mgr.decode_bounding_box(bbox, None)?;
        for (sq, elev_type) in decoded.elevation_types {
            self.elevation_types.insert(sq, elev_type);
        }
        let loaded = decoded.cells.len();
        if self.nodes.is_empty() && self.edges.is_empty() && self.flat_edges.is_empty() {
            self.load_micro_caches_bulk(&decoded.cells);
        } else {
            for cache in &decoded.cells {
                self.add_micro_cache_ref(cache);
            }
            self.resolve_edge_target_elevations();
        }
        Ok(loaded)
    }

    /// Returns the elevation type for given microdegree coordinates (1 = 1-arcsec, 3 = 3-arcsec).
    pub fn get_elevation_type(&self, ilon: i32, ilat: i32) -> u8 {
        let lon_deg = ilon / 1_000_000;
        let lat_deg = ilat / 1_000_000;
        self.elevation_types
            .get(&(lon_deg, lat_deg))
            .copied()
            .unwrap_or(3)
    }

    /// Returns the filtered ascend threshold matching BRouter:
    /// -5.0 m for 1-arcsec tiles (elevationType == 1), -10.0 m for 3-arcsec tiles.
    pub fn elevation_filter(&self, ilon: i32, ilat: i32) -> f64 {
        if self.get_elevation_type(ilon, ilat) == 1 {
            -5.0
        } else {
            -10.0
        }
    }
}
