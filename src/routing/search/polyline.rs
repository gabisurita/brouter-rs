//! Polyline and straight-edge section cost, elevation, and kinematic evaluation.

use std::mem::MaybeUninit;

use super::{EdgeContext, RoutingConfigs};
use crate::dsl::evaluator::WayCostResult;
use crate::graph::spatial::{self, calc_angle, distance, selev_to_elevation};
use crate::rd5::micro_cache::{DecodedGeometryPoint, DecodedTurnRestriction};
use crate::routing::nogo::{check_segment_against_nogos, InternalNogo, NogoCheckResult};
use crate::routing::path::{
    CrossingConfig, ElevationConfig, PathState, SectionInput, StdPathCalculator,
};
use crate::types::{Cost, Distance, Joules, Point2D, Point3D, Seconds};

/// Immutable per-edge inputs shared across segments during the hot A* search loop.
#[derive(Clone, Copy)]
pub(super) struct SearchEdgeCtx<'a> {
    pub s_pt: Point3D,
    pub t_pt: Point3D,
    pub way_cost: &'a WayCostResult,
    pub elev_cfg: &'a ElevationConfig,
    pub crossing_cfg: &'a CrossingConfig,
    pub crossing_class: Option<u8>,
    pub old_prio: i32,
    pub prev_point: Point2D,
    pub nogos: &'a [InternalNogo],
    pub curr_trs: &'a [DecodedTurnRestriction],
    pub is_bike_mode: bool,
    pub is_car_mode: bool,
}

struct CurvedAccum {
    p_prev: Point2D,
    cost: Cost,
    dist: Distance,
    nogo_cost: Cost,
}

#[inline(always)]
fn advance_elev(path_selev: &mut i16, target_elev: i16) -> (i16, i32) {
    let ele2 = if target_elev == i16::MIN {
        *path_selev
    } else {
        target_elev
    };
    let delta_h_micros = if *path_selev == i16::MIN {
        0
    } else {
        (ele2 - *path_selev) as i32 * 250_000
    };
    *path_selev = ele2;
    (ele2, delta_h_micros)
}

#[inline(always)]
fn needs_crossing_penalty(
    crossing: &CrossingConfig,
    crossing_class: Option<u8>,
    old_prio: i32,
    way_prio: i32,
) -> bool {
    crossing.consider_crossing
        && old_prio >= crossing.crossing_prio_h
        && way_prio <= crossing.crossing_prio_l
        && crossing_class.is_some()
}

#[inline(always)]
fn eval_crossing_penalty(crossing: &CrossingConfig, crossing_class: Option<u8>, angle: f64) -> i32 {
    if let Some(cls) = crossing_class {
        if (1..=6).contains(&cls) {
            let idx = (cls - 1) as usize;
            if angle < 0.0 {
                return crossing.cost_to_left[idx];
            } else if angle > 0.0 {
                return crossing.cost_to_right[idx];
            }
        }
    }
    0
}

impl SearchEdgeCtx<'_> {
    #[inline(always)]
    fn eval_segment(
        &self,
        pts: (Point2D, Point2D, Point3D),
        seg_dist: Distance,
        is_junction: bool,
        ehbd: &mut i32,
        ehbu: &mut i32,
        path_selev: &mut i16,
    ) -> Cost {
        let (p_prev, p1, p2) = pts;
        let (_, delta_h_micros) = advance_elev(path_selev, p2.elev);
        let need_crossing = is_junction
            && needs_crossing_penalty(
                self.crossing_cfg,
                self.crossing_class,
                self.old_prio,
                self.way_cost.priorityclassifier,
            );
        let (cos_angle, crossing_penalty) = if need_crossing {
            let (angle, cos_a) = calc_angle(p_prev, p1, p2.to_2d());
            (
                cos_a,
                eval_crossing_penalty(self.crossing_cfg, self.crossing_class, angle),
            )
        } else if self.way_cost.turncost > 0.0 {
            (spatial::calc_cos_angle(p_prev, p1, p2.to_2d()), 0)
        } else {
            (1.0, 0)
        };

        StdPathCalculator::process_section_search(
            ehbd,
            ehbu,
            self.way_cost,
            self.elev_cfg,
            seg_dist,
            delta_h_micros,
            cos_angle,
            crossing_penalty,
        )
    }

    #[inline(always)]
    #[allow(clippy::too_many_arguments)]
    fn step_curved(
        &self,
        a: Point2D,
        b: Point3D,
        is_junction: bool,
        ehbd: &mut i32,
        ehbu: &mut i32,
        path_selev: &mut i16,
        accum: &mut CurvedAccum,
    ) -> bool {
        if !self.nogos.is_empty() {
            match check_segment_against_nogos(a, b.to_2d(), self.nogos) {
                NogoCheckResult::Blocked => return false,
                NogoCheckResult::Pass { added_cost } => {
                    accum.nogo_cost = accum.nogo_cost.saturating_add(added_cost);
                }
            }
        }
        let seg_dist = distance(a, b.to_2d()).round().max(1.0);
        let sec_cost = self.eval_segment(
            (accum.p_prev, a, b),
            seg_dist,
            is_junction,
            ehbd,
            ehbu,
            path_selev,
        );
        accum.cost = accum.cost.saturating_add(sec_cost).min(u32::MAX - 1);
        accum.dist += seg_dist;
        accum.p_prev = a;
        true
    }

    #[inline(always)]
    fn eval_curved_intermediates(
        &self,
        mut intermediates: impl Iterator<Item = Point3D>,
        ehbd: &mut i32,
        ehbu: &mut i32,
        path_selev: &mut i16,
    ) -> Option<(Cost, Distance, Cost, Point2D)> {
        let mut p1 = intermediates.next()?;
        if !self.curr_trs.is_empty()
            && DecodedTurnRestriction::is_turn_forbidden(
                self.curr_trs,
                self.prev_point,
                p1.to_2d(),
                self.is_bike_mode,
                self.is_car_mode,
            )
        {
            return None;
        }

        let mut accum = CurvedAccum {
            p_prev: self.prev_point,
            cost: 0,
            dist: 0.0,
            nogo_cost: 0,
        };
        if !self.step_curved(
            self.s_pt.to_2d(),
            p1,
            true,
            ehbd,
            ehbu,
            path_selev,
            &mut accum,
        ) {
            return None;
        }

        for p2 in intermediates {
            if !self.step_curved(p1.to_2d(), p2, false, ehbd, ehbu, path_selev, &mut accum) {
                return None;
            }
            p1 = p2;
        }

        if !self.step_curved(
            p1.to_2d(),
            self.t_pt,
            false,
            ehbd,
            ehbu,
            path_selev,
            &mut accum,
        ) {
            return None;
        }

        Some((accum.cost, accum.dist, accum.nogo_cost, p1.to_2d()))
    }

    /// Fast non-detail, non-car straight-edge evaluation for the hot A* search loop.
    #[inline(always)]
    pub(super) fn process_straight(
        &self,
        seg_dist: Distance,
        ehbd: &mut i32,
        ehbu: &mut i32,
        path_selev: &mut i16,
    ) -> Cost {
        self.eval_segment(
            (self.prev_point, self.s_pt.to_2d(), self.t_pt),
            seg_dist,
            true,
            ehbd,
            ehbu,
            path_selev,
        )
    }

    /// Streams a curved edge directly from `geometry_pool` without copying into `poly_buf`
    /// (using an uninitialized stack buffer iterated in reverse for reverse edges with `<= 32` points).
    ///
    /// Returns `None` if blocked by a turn restriction or hard no-go area; otherwise returns
    /// `Some((edge_cost, edge_dist, nogo_cost, penultimate_pt))`.
    #[inline]
    pub(super) fn process_curved(
        &self,
        geom: &[DecodedGeometryPoint],
        is_reverse: bool,
        ehbd: &mut i32,
        ehbu: &mut i32,
        path_selev: &mut i16,
        scratch_poly: &mut Vec<Point3D>,
    ) -> Option<(Cost, Distance, Cost, Point2D)> {
        debug_assert!(!geom.is_empty());

        if !is_reverse {
            let mut cur = self.s_pt;
            let iter = geom.iter().map(move |gp| {
                cur.lon += gp.dlon;
                cur.lat += gp.dlat;
                cur.elev = cur.elev.wrapping_add(gp.delev as i16);
                cur
            });
            return self.eval_curved_intermediates(iter, ehbd, ehbu, path_selev);
        }

        // Reverse curved edge: deltas are encoded from target toward source, so accumulate once
        // into an uninitialized stack buffer (or `scratch_poly` for > 32 points) and iterate in reverse.
        const STACK_CAP: usize = 32;
        let len = geom.len();
        let mut stack_buf: [MaybeUninit<Point3D>; STACK_CAP] =
            [const { MaybeUninit::uninit() }; STACK_CAP];
        let mut cur = self.t_pt;
        let rev_pts: &[Point3D] = if len <= STACK_CAP {
            for (slot, gp) in stack_buf[..len].iter_mut().zip(geom.iter()) {
                cur.lon += gp.dlon;
                cur.lat += gp.dlat;
                cur.elev = cur.elev.wrapping_add(gp.delev as i16);
                slot.write(cur);
            }
            // SAFETY: all `len` elements in `stack_buf[..len]` were initialized in the loop above.
            unsafe { std::slice::from_raw_parts(stack_buf.as_ptr().cast::<Point3D>(), len) }
        } else {
            scratch_poly.clear();
            scratch_poly.reserve(len);
            for gp in geom {
                cur.lon += gp.dlon;
                cur.lat += gp.dlat;
                cur.elev = cur.elev.wrapping_add(gp.delev as i16);
                scratch_poly.push(cur);
            }
            scratch_poly.as_slice()
        };

        self.eval_curved_intermediates(rev_pts.iter().rev().copied(), ehbd, ehbu, path_selev)
    }
}

/// Evaluates cost, distance, time, and kinematics along any polyline (used for start/target
/// sliced edges, car kinematic profiles, and detail mode).
pub(super) fn process_polyline(
    poly: &[Point3D],
    path_state: &mut PathState,
    path_selev: &mut i16,
    way_cost: &WayCostResult,
    configs: &RoutingConfigs,
    edge_ctx: &EdgeContext,
) -> (Cost, Distance, Seconds, Joules, Point2D) {
    let mut edge_cost: Cost = 0;
    let mut edge_dist = 0.0;
    let mut edge_time = 0.0;
    let mut edge_energy = 0.0;

    if edge_ctx.is_start && !poly.is_empty() {
        *path_selev = poly[0].elev;
    }

    let mut p_prev = edge_ctx.prev_point;

    for i in 0..poly.len().saturating_sub(1) {
        let p1 = poly[i];
        let p2 = poly[i + 1];

        let seg_dist = distance(p1.to_2d(), p2.to_2d()).round().max(1.0);
        let (ele2, delta_h_micros) = advance_elev(path_selev, p2.elev);

        let is_junction = i == 0;
        let is_startpoint = is_junction && edge_ctx.is_start;
        let need_crossing = is_junction
            && !edge_ctx.is_start
            && needs_crossing_penalty(
                configs.crossing,
                edge_ctx.crossing_class,
                edge_ctx.old_prio,
                way_cost.priorityclassifier,
            );
        let (angle, cos_angle) = if !is_startpoint {
            if configs.car_kinematic.is_some() || need_crossing {
                calc_angle(p_prev, p1.to_2d(), p2.to_2d())
            } else if way_cost.turncost > 0.0 {
                (0.0, spatial::calc_cos_angle(p_prev, p1.to_2d(), p2.to_2d()))
            } else {
                (0.0, 1.0)
            }
        } else {
            (0.0, 1.0)
        };

        let crossing_penalty = if need_crossing {
            eval_crossing_penalty(configs.crossing, edge_ctx.crossing_class, angle)
        } else {
            0
        };

        let sec = if let Some(car_model) = configs.car_kinematic {
            let delta_h = delta_h_micros as f64 * 1e-6;
            let elev_m = if ele2 == i16::MIN {
                100.0
            } else {
                selev_to_elevation(ele2)
            };
            let Some(sec) = StdPathCalculator::process_car_section(
                path_state,
                way_cost,
                car_model,
                seg_dist,
                delta_h,
                elev_m,
                angle,
                cos_angle,
                is_startpoint,
                i,
                edge_ctx.old_prio,
                edge_ctx.pre_paths,
            ) else {
                return (u32::MAX, edge_dist, 0.0, 0.0, p1.to_2d());
            };
            sec
        } else {
            let input = SectionInput {
                dist: seg_dist,
                delta_h_micros,
                cos_angle,
                crossing_penalty,
                is_detail: edge_ctx.is_detail,
            };
            StdPathCalculator::process_section(
                path_state,
                way_cost,
                configs.elev,
                configs.kinematic,
                &input,
            )
        };

        edge_cost = edge_cost
            .saturating_add(sec.section_cost_int)
            .min(u32::MAX - 1);
        edge_dist += seg_dist;
        edge_time += sec.time_seconds;
        edge_energy += sec.energy_joules;

        p_prev = p1.to_2d();
    }

    let penultimate_pt = if poly.len() >= 2 {
        poly[poly.len() - 2].to_2d()
    } else {
        edge_ctx.prev_point
    };

    (edge_cost, edge_dist, edge_time, edge_energy, penultimate_pt)
}
