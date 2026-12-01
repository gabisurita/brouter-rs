//! Round-trip loop waypoint generation matching `RoutingEngine.doRoundTrip`
//! and `RoutingEngine.buildPointsFromCircle`.

use super::{AStarRouter, GraphRef, RoutingOptions};
use crate::dsl::lookups::LookupData;
use crate::dsl::parser::Profile;
use crate::error::BrouterError;
use crate::graph::spatial::{self, ilat_to_lat, ilon_to_lon, lat_to_ilat, lon_to_ilon};
use crate::routing::track::RouteResult;

/// Configuration for round-trip loop generation (`RoutingEngine.doRoundTrip`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RoundTripOptions {
    /// Target loop search radius in meters (`roundTripDistance`, default `1500.0`).
    pub distance_m: f64,
    /// Number of angular steps around the circle (`roundTripPoints`, default `5`).
    pub points: usize,
    /// Optional initial compass bearing in degrees (`0°` = North, `90°` = East).
    /// When `None`, falls back to `RoutingOptions::start_direction` or `0.0`.
    pub start_direction_deg: Option<f64>,
    /// When `true`, routes out to a single turnaround point at `distance_m` and returns along
    /// the same corridor (`allowSamewayback`).
    pub allow_samewayback: bool,
}

impl Default for RoundTripOptions {
    fn default() -> Self {
        Self {
            distance_m: 1_500.0,
            points: 5,
            start_direction_deg: None,
            allow_samewayback: false,
        }
    }
}

/// Builds the closed loop of `(lon, lat)` waypoints starting and ending at `start`,
/// matching Java BRouter's `RoutingEngine.doRoundTrip` and `buildPointsFromCircle`.
pub fn build_round_trip_waypoints(
    start: (f64, f64),
    options: RoundTripOptions,
) -> Result<Vec<(f64, f64)>, BrouterError> {
    if !start.0.is_finite() || !start.1.is_finite() {
        return Err(BrouterError::InvalidInput(
            "Invalid round-trip start coordinates".to_string(),
        ));
    }
    if !options.distance_m.is_finite() || options.distance_m <= 0.0 {
        return Err(BrouterError::InvalidInput(
            "Round-trip distance must be a positive finite number".to_string(),
        ));
    }
    let direction = options.start_direction_deg.unwrap_or(0.0);
    if !direction.is_finite() {
        return Err(BrouterError::InvalidInput(
            "Round-trip start direction must be finite".to_string(),
        ));
    }

    let start_ilon = lon_to_ilon(start.0);
    let start_ilat = lat_to_ilat(start.1);

    if options.allow_samewayback {
        let turnaround =
            spatial::destination(start_ilon, start_ilat, options.distance_m, direction);
        return Ok(vec![
            start,
            (ilon_to_lon(turnaround.lon), ilat_to_lat(turnaround.lat)),
            start,
        ]);
    }

    let points = options.points.max(2);
    let mut waypoints = Vec::with_capacity(points + 1);
    waypoints.push(start);
    for i in 1..points {
        let an_angle = 90.0 - (180.0 * i as f64 / points as f64);
        let pos = spatial::destination(
            start_ilon,
            start_ilat,
            options.distance_m,
            direction - an_angle,
        );
        waypoints.push((ilon_to_lon(pos.lon), ilat_to_lat(pos.lat)));
    }
    waypoints.push(start);
    Ok(waypoints)
}

impl AStarRouter {
    /// Generates and routes a round-trip loop starting and ending at `start`.
    pub fn route_round_trip<'a, G: Into<GraphRef<'a>>>(
        &self,
        graph: G,
        lookups: &'a LookupData,
        profile: &'a Profile,
        start: (f64, f64),
        mut round_trip: RoundTripOptions,
        options: RoutingOptions<'a>,
    ) -> Result<RouteResult, BrouterError> {
        if round_trip.start_direction_deg.is_none() {
            round_trip.start_direction_deg = options.start_direction;
        }
        let waypoints = build_round_trip_waypoints(start, round_trip)?;
        let mut gref = graph.into();
        self.route_with_graph_ref(&mut gref, lookups, profile, &waypoints, &options)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::graph::spatial::distance;
    use crate::types::Point2D;

    #[test]
    fn test_destination_and_round_trip_waypoints() {
        let start = (-0.143613, 51.462414);
        let s_pt = Point2D::new(lon_to_ilon(start.0), lat_to_ilat(start.1));

        let north = spatial::destination(s_pt.lon, s_pt.lat, 1_500.0, 0.0);
        assert!(north.lat > s_pt.lat);
        assert!((north.lon - s_pt.lon).abs() <= 1);
        assert!((distance(s_pt, north) - 1_500.0).abs() < 2.0);

        let east = spatial::destination(s_pt.lon, s_pt.lat, 1_500.0, 90.0);
        assert!(east.lon > s_pt.lon);
        assert!((east.lat - s_pt.lat).abs() <= 1);
        assert!((distance(s_pt, east) - 1_500.0).abs() < 2.0);

        let loop_wps = build_round_trip_waypoints(
            start,
            RoundTripOptions {
                distance_m: 1_500.0,
                points: 5,
                start_direction_deg: Some(0.0),
                allow_samewayback: false,
            },
        )
        .unwrap();
        assert_eq!(loop_wps.len(), 6);
        assert_eq!(loop_wps.first().copied(), Some(start));
        assert_eq!(loop_wps.last().copied(), Some(start));
        for &(lon, lat) in &loop_wps[1..5] {
            let p = Point2D::new(lon_to_ilon(lon), lat_to_ilat(lat));
            assert!((distance(s_pt, p) - 1_500.0).abs() < 5.0);
        }

        let sameway = build_round_trip_waypoints(
            start,
            RoundTripOptions {
                distance_m: 2_000.0,
                points: 5,
                start_direction_deg: Some(90.0),
                allow_samewayback: true,
            },
        )
        .unwrap();
        assert_eq!(sameway.len(), 3);
        assert_eq!(sameway[0], start);
        assert_eq!(sameway[2], start);

        assert!(build_round_trip_waypoints(
            start,
            RoundTripOptions {
                distance_m: -10.0,
                ..Default::default()
            }
        )
        .is_err());
    }
}
