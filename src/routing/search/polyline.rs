//! Polyline and straight-edge section cost, elevation, and kinematic evaluation.

use super::{EdgeContext, RoutingConfigs};
use crate::graph::spatial::{self, calc_angle, distance, selev_to_elevation};
use crate::routing::path::{PathState, SectionInput, StdPathCalculator};
use crate::types::{Cost, Distance, Joules, Point2D, Point3D, Seconds};

/// Evaluates cost, distance, time, and kinematics along a straight 2-point edge without polyline allocation.
#[inline]
#[allow(clippy::too_many_arguments)]
pub(super) fn process_straight_edge(
    s_pt: Point3D,
    t_pt: Point3D,
    seg_dist: Distance,
    path_state: &mut PathState,
    path_selev: &mut i16,
    way_cost: &crate::dsl::evaluator::WayCostResult,
    configs: &RoutingConfigs,
    edge_ctx: &EdgeContext,
) -> (Cost, Distance, Seconds, Joules, Point2D) {
    let mut ele2 = t_pt.elev;
    if ele2 == i16::MIN {
        ele2 = *path_selev;
    }
    let delta_h_micros = if *path_selev == i16::MIN {
        0
    } else {
        (ele2 - *path_selev) as i32 * 250_000
    };
    *path_selev = ele2;

    let need_crossing =
        !edge_ctx.is_start && configs.crossing.consider_crossing && edge_ctx.old_prio > 0;
    let (angle, cos_angle) = if !edge_ctx.is_start {
        if configs.car_kinematic.is_some() || need_crossing {
            calc_angle(edge_ctx.prev_point, s_pt.to_2d(), t_pt.to_2d())
        } else if way_cost.turncost > 0.0 {
            (
                0.0,
                spatial::calc_cos_angle(edge_ctx.prev_point, s_pt.to_2d(), t_pt.to_2d()),
            )
        } else {
            (0.0, 1.0)
        }
    } else {
        (0.0, 1.0)
    };

    let crossing_penalty = if need_crossing {
        if edge_ctx.old_prio >= configs.crossing.crossing_prio_h
            && way_cost.priorityclassifier <= configs.crossing.crossing_prio_l
        {
            if let Some(cls) = edge_ctx.crossing_class {
                if (1..=6).contains(&cls) {
                    let idx = (cls - 1) as usize;
                    if angle < 0.0 {
                        configs.crossing.cost_to_left[idx]
                    } else if angle > 0.0 {
                        configs.crossing.cost_to_right[idx]
                    } else {
                        0
                    }
                } else {
                    0
                }
            } else {
                0
            }
        } else {
            0
        }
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
            edge_ctx.is_start,
            0,
            edge_ctx.old_prio,
            edge_ctx.pre_paths,
        ) else {
            return (u32::MAX, seg_dist, 0.0, 0.0, s_pt.to_2d());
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

    (
        sec.section_cost_int,
        seg_dist,
        sec.time_seconds,
        sec.energy_joules,
        s_pt.to_2d(),
    )
}

/// Evaluates cost, distance, time, and kinematics along a polyline.
pub(super) fn process_polyline(
    poly: &[Point3D],
    path_state: &mut PathState,
    path_selev: &mut i16,
    way_cost: &crate::dsl::evaluator::WayCostResult,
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

    for i in 0..poly.len() - 1 {
        let p1 = &poly[i];
        let p2 = &poly[i + 1];

        let seg_dist = distance(p1.to_2d(), p2.to_2d()).round().max(1.0);
        if seg_dist <= 0.0 {
            continue;
        }

        let mut ele2 = p2.elev;
        if ele2 == i16::MIN {
            ele2 = *path_selev;
        }
        let delta_h_micros = if *path_selev == i16::MIN {
            0
        } else {
            (ele2 - *path_selev) as i32 * 250_000
        };
        *path_selev = ele2;

        let is_junction = i == 0;
        let is_startpoint = is_junction && edge_ctx.is_start;
        let need_crossing = is_junction
            && !edge_ctx.is_start
            && configs.crossing.consider_crossing
            && edge_ctx.old_prio > 0;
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
            if edge_ctx.old_prio >= configs.crossing.crossing_prio_h
                && way_cost.priorityclassifier <= configs.crossing.crossing_prio_l
            {
                if let Some(cls) = edge_ctx.crossing_class {
                    if (1..=6).contains(&cls) {
                        let idx = (cls - 1) as usize;
                        if angle < 0.0 {
                            configs.crossing.cost_to_left[idx]
                        } else if angle > 0.0 {
                            configs.crossing.cost_to_right[idx]
                        } else {
                            0
                        }
                    } else {
                        0
                    }
                } else {
                    0
                }
            } else {
                0
            }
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
