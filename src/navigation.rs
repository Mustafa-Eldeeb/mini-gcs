// Pure navigation / direction math (no egui, no MAVLink I/O).
// Conventions match MAVLink and the map:
//   heading  — ATTITUDE.yaw, degrees, nose direction (may be -180..180)
//   track    — compass bearing of ground velocity: 0 = North, 90 = East
//   bearing  — initial great-circle bearing from vehicle to a target point
// Screen drawing converts compass degrees with heading_offset() in the UI.

// Horizontal speed below this (m/s) is treated as stationary: no ground track.
pub const STATIONARY_SPEED_MPS: f32 = 0.25;
// Distance below this (m) to a waypoint: bearing is meaningless / noisy.
pub const ARRIVED_DISTANCE_M: f64 = 2.0;

// Normalize any angle to [0, 360).
pub fn normalize_deg_360(deg: f64) -> f64 {
    let r = deg.rem_euclid(360.0);
    if r < 0.0 {
        r + 360.0
    } else if r >= 360.0 {
        0.0
    } else {
        r
    }
}

// Ground track from NED velocity (m/s). None when horizontal speed is
// below STATIONARY_SPEED_MPS (direction is unreliable).
pub fn ground_track_deg(vn_mps: f32, ve_mps: f32) -> Option<f64> {
    let speed = (vn_mps * vn_mps + ve_mps * ve_mps).sqrt();
    if !speed.is_finite() || speed < STATIONARY_SPEED_MPS {
        return None;
    }
    Some(normalize_deg_360(ve_mps.atan2(vn_mps).to_degrees() as f64))
}

// Horizontal ground speed (m/s) from NED components; 0 if non-finite.
pub fn horizontal_speed_mps(vn_mps: f32, ve_mps: f32) -> f32 {
    let s = (vn_mps * vn_mps + ve_mps * ve_mps).sqrt();
    if s.is_finite() { s } else { 0.0 }
}

// Initial bearing (compass degrees) from (from_lat, from_lon) to (to_lat, to_lon).
// None if any coordinate is non-finite.
pub fn initial_bearing_deg(from_lat: f64, from_lon: f64, to_lat: f64, to_lon: f64) -> Option<f64> {
    if ![from_lat, from_lon, to_lat, to_lon]
        .iter()
        .all(|v| v.is_finite())
    {
        return None;
    }
    let lat1 = from_lat.to_radians();
    let lat2 = to_lat.to_radians();
    let d_lon = (to_lon - from_lon).to_radians();
    let y = d_lon.sin() * lat2.cos();
    let x = lat1.cos() * lat2.sin() - lat1.sin() * lat2.cos() * d_lon.cos();
    Some(normalize_deg_360(y.atan2(x).to_degrees()))
}

// Bearing to a target, or None when the target is missing / too close.
pub fn bearing_to_target_or_none(
    from_lat: f64,
    from_lon: f64,
    to: Option<(f64, f64)>,
    distance_m: f64,
) -> Option<f64> {
    let (to_lat, to_lon) = to?;
    if !to.is_some_and(|(a, b)| a.is_finite() && b.is_finite()) {
        return None;
    }
    if distance_m < ARRIVED_DISTANCE_M {
        return None;
    }
    initial_bearing_deg(from_lat, from_lon, to_lat, to_lon)
}

// Mission progress as (current_display, total) given MISSION_CURRENT.seq
// (0-based wire index) and the number of uploaded items. None without a seq.
pub fn mission_progress(seq: u16, total_items: usize) -> Option<(usize, usize)> {
    if total_items == 0 {
        return None;
    }
    let cur = (seq as usize).min(total_items - 1) + 1; // 1-based for display
    Some((cur, total_items))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn normalize_wraps_into_0_360() {
        assert!((normalize_deg_360(0.0) - 0.0).abs() < 1e-9);
        assert!((normalize_deg_360(360.0) - 0.0).abs() < 1e-9);
        assert!((normalize_deg_360(-90.0) - 270.0).abs() < 1e-9);
        assert!((normalize_deg_360(450.0) - 90.0).abs() < 1e-9);
        assert!((normalize_deg_360(-0.0) - 0.0).abs() < 1e-9);
        assert!((normalize_deg_360(725.0) - 5.0).abs() < 1e-9);
    }

    #[test]
    fn ground_track_from_ned_velocity() {
        // Pure north
        let t = ground_track_deg(5.0, 0.0).expect("track");
        assert!((t - 0.0).abs() < 1e-6);
        // Pure east
        let t = ground_track_deg(0.0, 5.0).expect("track");
        assert!((t - 90.0).abs() < 1e-6);
        // Pure south
        let t = ground_track_deg(-5.0, 0.0).expect("track");
        assert!((t - 180.0).abs() < 1e-6);
        // Pure west
        let t = ground_track_deg(0.0, -5.0).expect("track");
        assert!((t - 270.0).abs() < 1e-6);
        // Snapshot case: Vn=+3.77, Ve=-3.41 → northwest quadrant
        let t = ground_track_deg(3.77, -3.41).expect("track");
        assert!(t > 300.0 && t < 360.0, "expected ~318°, got {t}");
        // Diagonal NE
        let t = ground_track_deg(1.0, 1.0).expect("track");
        assert!((t - 45.0).abs() < 1e-6);
    }

    #[test]
    fn ground_track_stationary_is_none() {
        assert!(ground_track_deg(0.0, 0.0).is_none());
        assert!(ground_track_deg(0.1, 0.1).is_none()); // ~0.14 m/s < 0.25
        assert!(ground_track_deg(-0.0, 0.0).is_none());
        // Just above threshold still reports
        assert!(ground_track_deg(0.25, 0.0).is_some());
        // Non-finite → None
        assert!(ground_track_deg(f32::NAN, 0.0).is_none());
    }

    #[test]
    fn horizontal_speed_magnitude() {
        assert!((horizontal_speed_mps(3.0, 4.0) - 5.0).abs() < 1e-5);
        assert_eq!(horizontal_speed_mps(0.0, 0.0), 0.0);
    }

    #[test]
    fn initial_bearing_cardinal_points() {
        // From origin-ish near equator: north target
        let b = initial_bearing_deg(0.0, 0.0, 1.0, 0.0).expect("bearing");
        assert!((b - 0.0).abs() < 1.0, "north got {b}");
        // East target
        let b = initial_bearing_deg(0.0, 0.0, 0.0, 1.0).expect("bearing");
        assert!((b - 90.0).abs() < 1.0, "east got {b}");
        // South
        let b = initial_bearing_deg(0.0, 0.0, -1.0, 0.0).expect("bearing");
        assert!((b - 180.0).abs() < 1.0, "south got {b}");
        // West
        let b = initial_bearing_deg(0.0, 0.0, 0.0, -1.0).expect("bearing");
        assert!((b - 270.0).abs() < 1.0, "west got {b}");
        // Snapshot-like: from 47.400867,8.543026 toward a NW point
        let b = initial_bearing_deg(47.400867, 8.543026, 47.402000, 8.541000).expect("bearing");
        assert!(b > 300.0 && b < 360.0, "expected NW, got {b}");
    }

    #[test]
    fn initial_bearing_rejects_non_finite() {
        assert!(initial_bearing_deg(f64::NAN, 0.0, 1.0, 1.0).is_none());
        assert!(initial_bearing_deg(0.0, 0.0, 0.0, f64::INFINITY).is_none());
    }

    #[test]
    fn bearing_to_target_handles_missing_and_close() {
        // Missing target
        assert!(
            bearing_to_target_or_none(47.0, 8.0, None, 100.0).is_none(),
            "missing wp"
        );
        // Very close → None (arrived)
        assert!(
            bearing_to_target_or_none(47.0, 8.0, Some((47.0, 8.0)), 0.5).is_none(),
            "too close"
        );
        // Valid far target
        let b = bearing_to_target_or_none(47.0, 8.0, Some((48.0, 8.0)), 5000.0).expect("bearing");
        assert!((b - 0.0).abs() < 1.0);
        // Non-finite target coords
        assert!(bearing_to_target_or_none(47.0, 8.0, Some((f64::NAN, 8.0)), 100.0).is_none());
    }

    #[test]
    fn mission_progress_maps_seq_to_display() {
        assert_eq!(mission_progress(0, 5), Some((1, 5)));
        assert_eq!(mission_progress(2, 5), Some((3, 5)));
        assert_eq!(mission_progress(4, 5), Some((5, 5)));
        // seq beyond total clamps to last item
        assert_eq!(mission_progress(9, 5), Some((5, 5)));
        // No items → None
        assert_eq!(mission_progress(0, 0), None);
    }
}
