//! Pass 2 track re-evaluation, turn message generation, and voice-hint finalization.

use super::{get_node_cost, get_way_cost, AStarRouter};
use crate::dsl::evaluator::ProfileEvaluator;
use crate::dsl::lookups::LookupData;
use crate::dsl::parser::Profile;
use crate::error::BrouterError;
use crate::graph::routing_graph::RoutingGraph;
use crate::graph::spatial::{
    self, calc_angle, distance, ilat_to_lat, ilon_to_lon, selev_to_elevation,
};
use crate::routing::cost::{CarKinematicModel, KinematicConfig, ModeFlags};
use crate::routing::path::{
    ElevationConfig, KinematicPrePath, PathState, SectionInput, StdPathCalculator,
};
use crate::routing::state::{FastHashMap, TrackStep};
use crate::routing::track::{post_elevation_check, RoutePoint, RouteResult};
use crate::routing::voice::{TransportMode, VoiceHint, VoiceHintProcessor, WayMessage};
use crate::types::{Point2D, Point3D};

impl AStarRouter {
    #[allow(clippy::too_many_arguments)]
    pub(super) fn retrack_path(
        &self,
        graph: &RoutingGraph,
        lookups: &LookupData,
        profile: &Profile,
        costs: &crate::graph::routing_graph::ProfileCostTable,
        steps: &[TrackStep],
        final_cost: u32,
        kinematic_cfg: &KinematicConfig,
        car_kinematic: Option<&CarKinematicModel>,
        turn_instruction_mode: i32,
    ) -> Result<RawLeg, BrouterError> {
        let cached_way_costs = &costs.way_costs;
        let mut route_points: Vec<RoutePoint> = Vec::new();
        let mut route_messages: Vec<Option<WayMessage>> = Vec::new();
        let mut detours_by_track_idx: FastHashMap<usize, Vec<WayMessage>> = FastHashMap::default();
        let mut raw_selevs: Vec<i16> = Vec::new();
        let mut cum_dist = 0.0;
        let mut cum_time = 0.0f32;
        let mut cum_energy = 0.0f32;

        let mut carried_selev = i16::MIN;
        let mut prev_pt_pos: Option<Point2D> = None;
        let mut last_pt_pos: Option<Point2D> = None;

        let elev_cfg = ElevationConfig::from_profile(profile);
        let mut elev_state = PathState::default();
        let mut detail_state = PathState::default();
        let mut last_classifier = 0u8;
        let mut last_prio = 0i32;
        let mut pre_paths_buf: Vec<KinematicPrePath> = Vec::new();
        let mut tmp_poly: Vec<Point3D> = Vec::new();
        let mut way_buf = vec![0i32; lookups.way.names.len()];
        let mut node_buf = vec![0i32; lookups.node.names.len()];
        let node_foreign_var_indices = profile.node_block.foreign_var_indices();
        let node_foreign_var_count = node_foreign_var_indices.len();
        let node_foreign_var_0 = node_foreign_var_indices.into_iter().next();
        let mut retrack_eval = if car_kinematic.is_some() || node_foreign_var_count > 0 {
            Some(ProfileEvaluator::new(profile, &lookups.way, &lookups.node))
        } else {
            None
        };

        for (s_i, step) in steps.iter().enumerate() {
            let mut step_way_cost = None;
            let mut step_edge_idx = u32::MAX;
            let mut endpoint_origin_ele2: Option<i16> = None;
            let mut way_kv_str = String::new();
            let edges = graph.get_edges(step.from_node_id);
            let local_match = ((step.edge_idx as usize) < edges.len()
                && (step.node_id == 0 || edges[step.edge_idx as usize].target_id == step.node_id))
                .then(|| &edges[step.edge_idx as usize]);
            let step_edge = if step.global_edge_idx != u32::MAX {
                edges
                    .iter()
                    .find(|e| {
                        e.edge_idx == step.global_edge_idx
                            && (step.node_id == 0 || e.target_id == step.node_id)
                    })
                    .or(local_match)
                    .or_else(|| {
                        edges
                            .iter()
                            .find(|e| step.node_id != 0 && e.target_id == step.node_id)
                    })
            } else {
                local_match.or_else(|| {
                    edges
                        .iter()
                        .find(|e| step.node_id != 0 && e.target_id == step.node_id)
                })
            };

            let mut step_has_way_tags = false;
            if let Some(e) = step_edge {
                step_edge_idx = e.edge_idx;
                step_way_cost = get_way_cost(cached_way_costs, e.desc_id, e.is_reverse);
                if s_i == steps.len() - 1 {
                    if let (Some(sliced), Some(from_node)) = (
                        step.sliced_points.as_ref(),
                        graph.nodes.get(&step.from_node_id),
                    ) {
                        if let Some(last_pt) = sliced.last() {
                            let t_elev = if e.target_selev != i16::MIN {
                                e.target_selev
                            } else {
                                graph
                                    .nodes
                                    .get(&e.target_id)
                                    .map(|n| n.selev)
                                    .unwrap_or(i16::MIN)
                            };
                            e.fill_polyline(
                                graph,
                                &mut tmp_poly,
                                from_node.ilon,
                                from_node.ilat,
                                from_node.selev,
                                t_elev,
                            );
                            if tmp_poly.len() >= 2 {
                                let (best_idx, _, _) =
                                    crate::routing::slicing::find_crosspoint_projection(
                                        &tmp_poly,
                                        last_pt.to_2d(),
                                    );
                                if best_idx + 1 < tmp_poly.len() {
                                    endpoint_origin_ele2 = Some(tmp_poly[best_idx + 1].elev);
                                }
                            }
                        }
                    }
                }
                if let Some(desc_bytes) = e.description(graph) {
                    lookups
                        .way
                        .decode_into(&mut way_buf, e.is_reverse, desc_bytes);
                    way_kv_str = lookups.way.format_key_values(&way_buf);
                    step_has_way_tags = true;
                }
            }

            let step_init_cost = if let Some(wc) = step_way_cost {
                let new_cls = wc.initialclassifier;
                let ic = if new_cls != 0 && last_classifier != 0 && new_cls != last_classifier {
                    if wc.initialcost < 1_000_000.0 {
                        wc.initialcost as i32
                    } else {
                        0
                    }
                } else {
                    0
                };
                last_classifier = new_cls;
                ic
            } else {
                0
            };

            let poly = if let Some(ref sliced) = step.sliced_points {
                sliced.clone()
            } else {
                let from_node = graph.nodes.get(&step.from_node_id).ok_or_else(|| {
                    BrouterError::RouteNotFound(format!(
                        "From node {} not found in graph during retrack",
                        step.from_node_id
                    ))
                })?;
                let to_node = graph.nodes.get(&step.node_id).ok_or_else(|| {
                    BrouterError::RouteNotFound(format!(
                        "Target node {} not found in graph during retrack",
                        step.node_id
                    ))
                })?;
                if edges.is_empty() {
                    return Err(BrouterError::RouteNotFound(format!(
                        "Outgoing edges for node {} not found during retrack",
                        step.from_node_id
                    )));
                }
                let edge = step_edge.ok_or_else(|| {
                    BrouterError::RouteNotFound(format!(
                        "Edge from {} to {} not found during retrack",
                        step.from_node_id, step.node_id
                    ))
                })?;
                edge.polyline(
                    graph,
                    from_node.ilon,
                    from_node.ilat,
                    from_node.selev,
                    to_node.selev,
                )
            };

            let junction_track_idx = route_points.len().saturating_sub(1);
            pre_paths_buf.clear();
            if (car_kinematic.is_some() || turn_instruction_mode > 0)
                && s_i > 0
                && step.from_node_id != 0
            {
                if let (Some(prev_pos), Some(from_node)) =
                    (prev_pt_pos, graph.nodes.get(&step.from_node_id))
                {
                    let prev_from_id = steps[s_i - 1].from_node_id;
                    let p1 = Point2D::new(from_node.ilon, from_node.ilat);
                    let mut junction_detours = Vec::new();
                    for e in graph.get_edges(step.from_node_id) {
                        if prev_from_id != 0 && e.target_id == prev_from_id {
                            continue;
                        }
                        if let Some(wc) = get_way_cost(cached_way_costs, e.desc_id, e.is_reverse) {
                            let p2 = if e.is_geometry_empty() {
                                Point2D::new(e.target_lon, e.target_lat)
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
                                    Point2D::new(e.target_lon, e.target_lat)
                                }
                            };
                            let (ang, _) = calc_angle(prev_pos, p1, p2);
                            if car_kinematic.is_some() {
                                pre_paths_buf.push(KinematicPrePath {
                                    angle: ang,
                                    priorityclassifier: wc.priorityclassifier,
                                    classifiermask: wc.classifiermask,
                                });
                            }
                            if turn_instruction_mode > 0
                                && e.edge_idx != step_edge_idx
                                && (wc.priorityclassifier > 0
                                    || wc.costfactor < 9999.0
                                    || (wc.classifiermask & 1) != 0)
                            {
                                let alt_dist = distance(p1, p2).round().max(1.0) as i32;
                                junction_detours.push(WayMessage {
                                    linkdist: alt_dist,
                                    costfactor: wc.costfactor,
                                    priorityclassifier: wc.priorityclassifier,
                                    classifiermask: wc.classifiermask,
                                    turnangle: ang as f32,
                                    ..Default::default()
                                });
                            }
                        }
                    }
                    if !junction_detours.is_empty() {
                        detours_by_track_idx.insert(junction_track_idx, junction_detours);
                    }
                }
            }

            let node_access = if car_kinematic.is_some() {
                false
            } else {
                step_way_cost.is_some_and(|wc| wc.nodeaccessgranted)
            };
            let (target_node_kv, step_node_res) = if step.node_id != 0 {
                if let Some(target_node) = graph.nodes.get(&step.node_id) {
                    if let Some(node_desc) = graph
                        .node_descriptions
                        .get(target_node.node_desc_id as usize)
                    {
                        lookups
                            .node
                            .decode_into(&mut node_buf, node_access, node_desc);
                        let kv = lookups.node.format_key_values(&node_buf);
                        let nr = if node_foreign_var_count == 0
                            || (node_foreign_var_count == 1
                                && step_way_cost.is_some_and(|wc| {
                                    wc.foreign_var_0 == 0.0 || wc.foreign_var_0 == 1.0
                                })) {
                            get_node_cost(
                                &costs.node_costs,
                                target_node.node_desc_id,
                                node_access,
                                step_way_cost.is_some_and(|wc| wc.foreign_var_0 != 0.0),
                            )
                            .copied()
                        } else if let Some(ref mut eval) = retrack_eval {
                            if node_foreign_var_count == 1 {
                                if let (Some(fv_idx), Some(wc)) =
                                    (node_foreign_var_0, step_way_cost)
                                {
                                    eval.way_vars[fv_idx] = wc.foreign_var_0;
                                }
                            } else if step_has_way_tags {
                                eval.evaluate_way(&way_buf);
                            }
                            Some(eval.evaluate_node(&node_buf))
                        } else {
                            None
                        };
                        (kv, nr)
                    } else {
                        (String::new(), None)
                    }
                } else {
                    (String::new(), None)
                }
            } else {
                (String::new(), None)
            };
            let step_node_cost = step_node_res
                .filter(|nc| nc.initialcost > 0.0 && nc.initialcost < 1_000_000.0)
                .map_or(0, |nc| nc.initialcost as i32);

            let mut pending_init_cost = step_init_cost;
            let mut nsection = 0usize;
            for (p_i, pt) in poly.iter().enumerate() {
                if p_i == 0 && s_i > 0 {
                    continue; // skip duplicate edge junction
                }
                let lon = ilon_to_lon(pt.lon);
                let lat = ilat_to_lat(pt.lat);
                let mut ele2 = pt.elev;
                if ele2 == i16::MIN {
                    ele2 = carried_selev;
                }

                let mut seg_dist_int = 0i32;
                let mut turn_angle_deg = 0.0f32;
                let mut turn_cost_int = 0i32;
                let mut elev_cost_int = 0i32;

                if let Some(last_pos) = last_pt_pos {
                    let seg_d = distance(last_pos, pt.to_2d()).round().max(1.0);
                    seg_dist_int = seg_d as i32;
                    cum_dist += seg_d;

                    let dh = if carried_selev == i16::MIN {
                        0.0
                    } else {
                        (ele2 - carried_selev) as f64 / 4.0
                    };

                    let is_startpoint = s_i == 0 && nsection == 0;
                    let (angle, cos_angle) = if !is_startpoint {
                        if let Some(prev_pos) = prev_pt_pos {
                            calc_angle(prev_pos, last_pos, pt.to_2d())
                        } else {
                            (0.0, 1.0)
                        }
                    } else {
                        (0.0, 1.0)
                    };
                    turn_angle_deg = angle as f32;
                    if let Some(wc) = step_way_cost {
                        if !is_startpoint && wc.turncost > 0.0 {
                            turn_cost_int = ((1.0 - cos_angle) * (wc.turncost as f64) + 0.2) as i32;
                        }
                        if car_kinematic.is_none() {
                            let delta_h_micros = if carried_selev == i16::MIN || ele2 == i16::MIN {
                                0
                            } else {
                                (ele2 - carried_selev) as i32 * 250_000
                            };
                            let sec = StdPathCalculator::process_section(
                                &mut elev_state,
                                wc,
                                &elev_cfg,
                                kinematic_cfg,
                                &SectionInput {
                                    dist: seg_d,
                                    delta_h_micros,
                                    cos_angle,
                                    crossing_penalty: 0,
                                    is_detail: true,
                                },
                            );
                            elev_cost_int = sec.elevation_cost as i32;
                        }
                    }

                    if let (Some(car_model), Some(way_cost)) = (car_kinematic, step_way_cost) {
                        let elev_m = if ele2 == i16::MIN {
                            100.0
                        } else {
                            selev_to_elevation(ele2)
                        };
                        if let Some(sec) = StdPathCalculator::process_car_section(
                            &mut detail_state,
                            way_cost,
                            car_model,
                            seg_d,
                            dh,
                            elev_m,
                            angle,
                            cos_angle,
                            is_startpoint,
                            nsection,
                            last_prio,
                            &pre_paths_buf,
                        ) {
                            cum_time += sec.time_seconds;
                            cum_energy += sec.energy_joules;
                        }
                    } else {
                        let incline = StdPathCalculator::calc_incline(
                            &mut detail_state.elevation_buffer,
                            dh,
                            seg_d,
                        );
                        let (speed, energy) = kinematic_cfg.compute_speed_and_energy(
                            seg_d,
                            incline,
                            step.maxspeed as f64 / 3.6,
                        );
                        let dt = (seg_d / speed) as f32;
                        cum_time += dt;
                        if energy > 0.0 {
                            cum_energy = (cum_energy as f64 + energy) as f32;
                        }
                    }
                    prev_pt_pos = Some(last_pos);
                    nsection += 1;
                }
                let is_first_point = last_pt_pos.is_none();
                last_pt_pos = Some(pt.to_2d());
                carried_selev = ele2;
                let recorded_selev = if s_i == steps.len() - 1 && p_i == poly.len() - 1 {
                    endpoint_origin_ele2.unwrap_or(pt.elev)
                } else {
                    pt.elev
                };
                raw_selevs.push(recorded_selev);

                if is_first_point {
                    route_messages.push(None);
                } else {
                    let is_step_end = p_i == poly.len() - 1;
                    route_messages.push(Some(WayMessage {
                        linkdist: seg_dist_int,
                        linkelevationcost: elev_cost_int,
                        linkturncost: turn_cost_int,
                        linknodecost: if is_step_end { step_node_cost } else { 0 },
                        linkinitcost: std::mem::take(&mut pending_init_cost),
                        costfactor: step_way_cost.map_or(1.0, |wc| wc.costfactor),
                        priorityclassifier: step_way_cost.map_or(0, |wc| wc.priorityclassifier),
                        classifiermask: step_way_cost.map_or(0, |wc| wc.classifiermask),
                        turnangle: turn_angle_deg,
                        way_key_values: way_kv_str.clone(),
                        node_key_values: if is_step_end {
                            target_node_kv.clone()
                        } else {
                            String::new()
                        },
                        lon: pt.lon,
                        lat: pt.lat,
                        ele: recorded_selev,
                        time: cum_time,
                        energy: cum_energy,
                    }));
                }

                route_points.push(RoutePoint {
                    lon,
                    lat,
                    elevation_m: selev_to_elevation(recorded_selev),
                    distance_from_start_m: cum_dist,
                    time_from_start_s: cum_time,
                    energy_j: cum_energy,
                    cost: step.cost,
                });
            }
            if let Some(wc) = step_way_cost {
                last_prio = wc.priorityclassifier;
            }
            if let (Some(car_model), Some(node_res)) = (car_kinematic, step_node_res) {
                car_model.cut_ekin(&mut detail_state.ekin, (node_res.maxspeed as f64) / 3.6);
            }
        }

        Ok(RawLeg {
            result: RouteResult {
                total_distance_m: cum_dist,
                total_time_s: cum_time,
                total_energy_j: cum_energy,
                total_cost: final_cost,
                filtered_ascend_m: 0.0,
                plain_ascend_m: 0.0,
                points: route_points,
                messages: route_messages,
                voice_hints: Vec::new(),
                turn_instruction_mode,
            },
            raw_selevs,
            detours_by_track_idx,
            is_beeline: false,
        })
    }
}

pub(super) struct RawLeg {
    pub(super) result: RouteResult,
    pub(super) raw_selevs: Vec<i16>,
    pub(super) detours_by_track_idx: FastHashMap<usize, Vec<WayMessage>>,
    pub(super) is_beeline: bool,
}

pub(super) fn make_beeline_hint(leg: &RouteResult, index_in_track: usize) -> Option<VoiceHint> {
    let pt0 = leg.points.first()?;
    let msg = leg
        .messages
        .get(1)
        .and_then(|m| m.clone())
        .unwrap_or_default();
    Some(VoiceHint {
        ilon: spatial::lon_to_ilon(pt0.lon),
        ilat: spatial::lat_to_ilat(pt0.lat),
        selev: 0,
        cmd: VoiceHint::BL,
        old_way: msg.clone(),
        good_way: msg,
        distance_to_next: leg.total_distance_m,
        index_in_track,
        angle: 0.0,
        ..Default::default()
    })
}

pub(super) fn finalize_raw_leg(
    raw: RawLeg,
    graph: &RoutingGraph,
    profile: &Profile,
    timode: i32,
    beeline_hints: Vec<VoiceHint>,
    run_recalc_track: bool,
    kinematic_cfg: Option<&KinematicConfig>,
) -> RouteResult {
    let mut result = raw.result;
    let mut raw_selevs = raw.raw_selevs;
    let mut detours_by_track_idx = raw.detours_by_track_idx;
    let pts_2d: Vec<Point2D> = result
        .points
        .iter()
        .map(|pt| Point2D::new(spatial::lon_to_ilon(pt.lon), spatial::lat_to_ilat(pt.lat)))
        .collect();

    post_elevation_check(&pts_2d, &mut raw_selevs);
    for (idx, (pt, &selev)) in result.points.iter_mut().zip(raw_selevs.iter()).enumerate() {
        pt.elevation_m = selev_to_elevation(selev);
        if let Some(Some(msg)) = result.messages.get_mut(idx) {
            msg.ele = selev;
        }
    }

    let mut voice_hints = if timode > 0 && result.points.len() >= 2 {
        let last_idx = result.points.len() - 1;
        let last_msg = result.messages[last_idx].clone().unwrap_or_default();
        let mut inputs = Vec::with_capacity(result.points.len());
        inputs.push(VoiceHint {
            ilon: pts_2d[last_idx].lon,
            ilat: pts_2d[last_idx].lat,
            selev: raw_selevs[last_idx],
            good_way: last_msg.clone(),
            old_way: last_msg,
            index_in_track: last_idx,
            cmd: VoiceHint::END,
            ..Default::default()
        });
        for idx in (0..last_idx).rev() {
            let good_way = result.messages[idx + 1].clone().unwrap_or_default();
            let old_way = result.messages[idx]
                .clone()
                .unwrap_or_else(|| good_way.clone());
            let bad_ways = detours_by_track_idx.remove(&idx).unwrap_or_default();
            inputs.push(VoiceHint {
                ilon: pts_2d[idx].lon,
                ilat: pts_2d[idx].lat,
                selev: raw_selevs[idx],
                index_in_track: idx,
                good_way,
                old_way,
                bad_ways,
                ..Default::default()
            });
        }

        let modes = ModeFlags::from_profile(profile);
        let transport_mode = TransportMode::from_flags(modes.car, modes.bike);
        let catching_range = profile.get_global_var("turnInstructionCatchingRange", 40.0) as f64;
        let explicit_roundabouts = profile.get_global_var(
            "turnInstructionRoundabouts",
            if modes.foot { 0.0 } else { 1.0 },
        ) != 0.0;

        let vproc = VoiceHintProcessor::new(explicit_roundabouts, transport_mode);
        let raw_hints = vproc.process(inputs);
        vproc.post_process(raw_hints, catching_range, transport_mode.min_distance())
    } else {
        Vec::new()
    };

    if !beeline_hints.is_empty() && timode > 0 {
        for bh in beeline_hints {
            voice_hints.retain(|vh| vh.index_in_track != bh.index_in_track);
            voice_hints.push(bh);
        }
        voice_hints.sort_by_key(|vh| vh.index_in_track);
    }

    result.voice_hints = voice_hints;
    result.turn_instruction_mode = timode;

    if run_recalc_track {
        if let Some(cfg) = kinematic_cfg {
            result.recalc_track(graph, cfg);
        } else {
            result.recalc_track_elevation(graph);
        }
    } else {
        result.recalc_track_elevation(graph);
    }

    result
}
