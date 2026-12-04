use mavlink::dialects::common::{
    MISSION_COUNT_DATA, MISSION_ITEM_INT_DATA, MavCmd, MavFrame, MavMessage, MavMissionResult,
};

// How long the UI waits for mission protocol messages before timing out
pub const MISSION_TIMEOUT_MS: u64 = 5_000;
// Default waypoint altitude (metres above home) when the operator does not set one
pub const DEFAULT_MISSION_ALT_M: f32 = 50.0;
// Pixel radius for right-click "remove nearest waypoint"
pub const WP_REMOVE_RADIUS_PX: f32 = 18.0;

// A single planned waypoint (WGS84 degrees + altitude metres relative to home).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Waypoint {
    pub lat: f64,
    pub lon: f64,
    pub alt_m: f32,
}

// Outcome of a mission upload, as shown in the UI (raw MAV_MISSION_* preserved).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MissionResult {
    Accepted,
    // DENIED / NO_SPACE / INVALID*: not accepted right now or bad items
    Denied,
    // ERROR / UNSUPPORTED / anything else non-accepted
    Failed,
    // No MISSION_ACK within MISSION_TIMEOUT_MS
    TimedOut,
}

// Maps MAV_MISSION_RESULT (raw u8 from MISSION_ACK.mavtype) to a UI outcome.
pub fn mission_result_from_ack(result: u8) -> MissionResult {
    use MavMissionResult::*;
    match result {
        r if r == MAV_MISSION_ACCEPTED as u8 => MissionResult::Accepted,
        r if r == MAV_MISSION_DENIED as u8
            || r == MAV_MISSION_NO_SPACE as u8
            || r == MAV_MISSION_INVALID as u8
            || r == MAV_MISSION_INVALID_PARAM1 as u8
            || r == MAV_MISSION_INVALID_PARAM2 as u8
            || r == MAV_MISSION_INVALID_PARAM3 as u8
            || r == MAV_MISSION_INVALID_PARAM4 as u8
            || r == MAV_MISSION_INVALID_PARAM5_X as u8
            || r == MAV_MISSION_INVALID_PARAM6_Y as u8
            || r == MAV_MISSION_INVALID_PARAM7 as u8
            || r == MAV_MISSION_INVALID_SEQUENCE as u8
            || r == MAV_MISSION_OPERATION_CANCELLED as u8 =>
        {
            MissionResult::Denied
        }
        _ => MissionResult::Failed,
    }
}

// MISSION_COUNT that starts a write transaction (count = 0 clears the mission).
pub fn mission_count_message(count: u16, target_system: u8) -> MavMessage {
    MavMessage::MISSION_COUNT(MISSION_COUNT_DATA {
        count,
        target_system,
        target_component: 0, // 0 = all components (same convention as arm)
    })
}

// MISSION_ITEM_INT for one waypoint. lat/lon scaled to 1e7 as the wire format requires.
// `current` marks the first item of a fresh upload.
pub fn mission_item_int_message(
    wp: Waypoint,
    seq: u16,
    target_system: u8,
    current: bool,
) -> MavMessage {
    MavMessage::MISSION_ITEM_INT(MISSION_ITEM_INT_DATA {
        param1: 0.0, // hold time (s)
        param2: 0.0, // accept radius (m)
        param3: 0.0, // pass radius (m)
        param4: 0.0, // yaw (deg)
        x: (wp.lat * 1e7).round() as i32,
        y: (wp.lon * 1e7).round() as i32,
        z: wp.alt_m,
        seq,
        command: MavCmd::MAV_CMD_NAV_WAYPOINT,
        target_system,
        target_component: 0,
        frame: MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT,
        current: u8::from(current),
        autocontinue: 1,
    })
}

// Item the vehicle is asking for during upload. Returns None when seq is out of range.
pub fn mission_item_for_request(
    seq: u16,
    waypoints: &[Waypoint],
    target_system: u8,
) -> Option<MavMessage> {
    let wp = waypoints.get(seq as usize)?;
    Some(mission_item_int_message(*wp, seq, target_system, seq == 0))
}

// True when `sent_at` is old enough that we should give up waiting for mission traffic.
pub fn mission_timed_out(sent_at: std::time::Instant, now: std::time::Instant) -> bool {
    now.duration_since(sent_at) >= std::time::Duration::from_millis(MISSION_TIMEOUT_MS)
}

// Finds the waypoint nearest to a screen position; None when none is within radius.
// Points are in the same pixel space (walkers Projector output).
pub fn nearest_waypoint_screen(
    screen: (f32, f32),
    projected: &[(f32, f32)],
    radius_px: f32,
) -> Option<usize> {
    let mut best: Option<(usize, f32)> = None;
    for (i, p) in projected.iter().enumerate() {
        let dx = p.0 - screen.0;
        let dy = p.1 - screen.1;
        let d = (dx * dx + dy * dy).sqrt();
        if d <= radius_px && best.is_none_or(|(_, bd)| d < bd) {
            best = Some((i, d));
        }
    }
    best.map(|(i, _)| i)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_wp() -> Waypoint {
        Waypoint {
            lat: 47.397742,
            lon: 8.545594,
            alt_m: DEFAULT_MISSION_ALT_M,
        }
    }

    #[test]
    fn mission_count_sets_targets_and_count() {
        let MavMessage::MISSION_COUNT(msg) = mission_count_message(3, 1) else {
            panic!("expected MISSION_COUNT");
        };
        assert_eq!(msg.count, 3);
        assert_eq!(msg.target_system, 1);
        assert_eq!(msg.target_component, 0);

        let MavMessage::MISSION_COUNT(clear) = mission_count_message(0, 1) else {
            panic!("expected MISSION_COUNT");
        };
        assert_eq!(clear.count, 0);
    }

    #[test]
    fn mission_item_int_scales_lat_lon_and_sets_frame() {
        let MavMessage::MISSION_ITEM_INT(msg) = mission_item_int_message(sample_wp(), 2, 1, false)
        else {
            panic!("expected MISSION_ITEM_INT");
        };
        assert_eq!(msg.seq, 2);
        assert_eq!(msg.command, MavCmd::MAV_CMD_NAV_WAYPOINT);
        assert_eq!(msg.frame, MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT);
        assert_eq!(msg.target_system, 1);
        assert_eq!(msg.current, 0);
        assert_eq!(msg.autocontinue, 1);
        assert_eq!(msg.x, 473_977_420);
        assert_eq!(msg.y, 85_455_940);
        assert!((msg.z - 50.0).abs() < f32::EPSILON);
    }

    #[test]
    fn first_item_is_current_others_are_not() {
        let wps = vec![sample_wp(), sample_wp()];
        let MavMessage::MISSION_ITEM_INT(first) =
            mission_item_for_request(0, &wps, 1).expect("seq 0")
        else {
            panic!("expected MISSION_ITEM_INT");
        };
        let MavMessage::MISSION_ITEM_INT(second) =
            mission_item_for_request(1, &wps, 1).expect("seq 1")
        else {
            panic!("expected MISSION_ITEM_INT");
        };
        assert_eq!(first.current, 1);
        assert_eq!(second.current, 0);
        // Out-of-range seq is rejected
        assert!(mission_item_for_request(2, &wps, 1).is_none());
    }

    #[test]
    fn mission_ack_results_map_like_arm_results() {
        assert_eq!(
            mission_result_from_ack(MavMissionResult::MAV_MISSION_ACCEPTED as u8),
            MissionResult::Accepted
        );
        assert_eq!(
            mission_result_from_ack(MavMissionResult::MAV_MISSION_DENIED as u8),
            MissionResult::Denied
        );
        assert_eq!(
            mission_result_from_ack(MavMissionResult::MAV_MISSION_NO_SPACE as u8),
            MissionResult::Denied
        );
        assert_eq!(
            mission_result_from_ack(MavMissionResult::MAV_MISSION_INVALID_SEQUENCE as u8),
            MissionResult::Denied
        );
        assert_eq!(
            mission_result_from_ack(MavMissionResult::MAV_MISSION_ERROR as u8),
            MissionResult::Failed
        );
        assert_eq!(
            mission_result_from_ack(MavMissionResult::MAV_MISSION_UNSUPPORTED as u8),
            MissionResult::Failed
        );
    }

    #[test]
    fn mission_timeout_is_five_seconds() {
        let sent = std::time::Instant::now();
        assert!(!mission_timed_out(sent, sent));
        assert!(!mission_timed_out(
            sent,
            sent + std::time::Duration::from_millis(4_999)
        ));
        assert!(mission_timed_out(
            sent,
            sent + std::time::Duration::from_millis(5_000)
        ));
    }

    #[test]
    fn nearest_waypoint_respects_radius_and_picks_closest() {
        let projected = [(10.0, 10.0), (100.0, 100.0), (50.0, 50.0)];
        assert_eq!(
            nearest_waypoint_screen((12.0, 11.0), &projected, 18.0),
            Some(0)
        );
        assert_eq!(
            nearest_waypoint_screen((52.0, 48.0), &projected, 18.0),
            Some(2)
        );
        assert_eq!(
            nearest_waypoint_screen((200.0, 200.0), &projected, 18.0),
            None
        );
    }
}
