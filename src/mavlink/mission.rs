use mavlink::dialects::common::{
    COMMAND_LONG_DATA, MISSION_COUNT_DATA, MISSION_ITEM_INT_DATA, MavCmd, MavFrame, MavMessage,
    MavMissionResult, MavResult,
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

// Operator options that change the uploaded mission item list.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct PlanOptions {
    // Prepend MAV_CMD_NAV_TAKEOFF at the first waypoint location
    pub takeoff: bool,
    // Append MAV_CMD_NAV_RETURN_TO_LAUNCH
    pub rtl: bool,
}

// One wire item produced from the plan (waypoint list + options).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum PlannedItem {
    Takeoff(Waypoint),
    Waypoint(Waypoint),
    Rtl,
}

// Expands operator waypoints into the exact sequence uploaded to the vehicle.
pub fn plan_items(waypoints: &[Waypoint], opts: PlanOptions) -> Vec<PlannedItem> {
    let mut items = Vec::with_capacity(waypoints.len() + 2);
    if opts.takeoff
        && let Some(&wp) = waypoints.first()
    {
        items.push(PlannedItem::Takeoff(wp));
    }
    for &wp in waypoints {
        items.push(PlannedItem::Waypoint(wp));
    }
    if opts.rtl && !waypoints.is_empty() {
        items.push(PlannedItem::Rtl);
    }
    items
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

// MISSION_ITEM_INT for one planned item. lat/lon scaled to 1e7 as the wire format requires.
// `current` marks the first item of a fresh upload.
//
// param4 (yaw) is NaN for navigation items: MAVLink defines NaN as "use the
// system default yaw mode". PX4 then follows MPC_YAW_MODE (default: face the
// next waypoint). Sending 0.0 would lock heading to north and make the
// multicopter fly sideways toward the waypoint (observed: Yaw stuck at 0°
// while ground track was ~252°).
pub fn mission_item_int_for(
    item: &PlannedItem,
    seq: u16,
    target_system: u8,
    current: bool,
) -> MavMessage {
    let (command, frame, x, y, z, param3) = match item {
        PlannedItem::Takeoff(wp) => (
            MavCmd::MAV_CMD_NAV_TAKEOFF,
            MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT,
            (wp.lat * 1e7).round() as i32,
            (wp.lon * 1e7).round() as i32,
            wp.alt_m,
            0.0, // roll / pitch unused
        ),
        PlannedItem::Waypoint(wp) => (
            MavCmd::MAV_CMD_NAV_WAYPOINT,
            MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT,
            (wp.lat * 1e7).round() as i32,
            (wp.lon * 1e7).round() as i32,
            wp.alt_m,
            0.0, // pass radius
        ),
        // PX4 rejects RTL under GLOBAL_RELATIVE_ALT with x=0 (INVALID_PARAM5_X);
        // MAV_FRAME_MISSION marks coords unused.
        PlannedItem::Rtl => (
            MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH,
            MavFrame::MAV_FRAME_MISSION,
            0,
            0,
            0.0,
            0.0,
        ),
    };
    MavMessage::MISSION_ITEM_INT(MISSION_ITEM_INT_DATA {
        param1: 0.0, // hold time / pitch (unused)
        param2: 0.0, // accept radius
        param3,
        // Yaw: NaN = default heading mode (face next WP on PX4). Never 0.0.
        param4: f32::NAN,
        x,
        y,
        z,
        seq,
        command,
        target_system,
        target_component: 0,
        frame,
        current: u8::from(current),
        autocontinue: 1,
    })
}

// Item the vehicle is asking for during upload. Returns None when seq is out of range.
pub fn mission_item_for_request(
    seq: u16,
    items: &[PlannedItem],
    target_system: u8,
) -> Option<MavMessage> {
    let item = items.get(seq as usize)?;
    Some(mission_item_int_for(item, seq, target_system, seq == 0))
}

// MAV_CMD_MISSION_START as COMMAND_LONG: param1 = first item seq, param2 = 0 (no reset).
pub fn mission_start_message(target_system: u8, first_seq: u16) -> MavMessage {
    MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
        param1: first_seq as f32,
        param2: 0.0,
        param3: 0.0,
        param4: 0.0,
        param5: 0.0,
        param6: 0.0,
        param7: 0.0,
        command: MavCmd::MAV_CMD_MISSION_START,
        target_system,
        target_component: 0,
        confirmation: 0,
    })
}

// Maps a COMMAND_ACK for MAV_CMD_MISSION_START. None when the ACK is for another command.
pub fn mission_start_result_from_ack(command: u16, result: u8) -> Option<MissionResult> {
    if command != MavCmd::MAV_CMD_MISSION_START as u16 {
        return None;
    }
    Some(match result {
        r if r == MavResult::MAV_RESULT_ACCEPTED as u8 => MissionResult::Accepted,
        r if r == MavResult::MAV_RESULT_DENIED as u8
            || r == MavResult::MAV_RESULT_TEMPORARILY_REJECTED as u8 =>
        {
            MissionResult::Denied
        }
        _ => MissionResult::Failed,
    })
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
        let items = plan_items(&[sample_wp()], PlanOptions::default());
        let MavMessage::MISSION_ITEM_INT(msg) = mission_item_int_for(&items[0], 2, 1, false) else {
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
        // Yaw must be NaN (default heading mode), never 0.0 (north lock).
        assert!(
            msg.param4.is_nan(),
            "waypoint yaw param4 must be NaN, got {}",
            msg.param4
        );
    }

    #[test]
    fn all_navigation_items_send_nan_yaw() {
        // Regression: param4=0.0 locked heading north and the multicopter
        // flew sideways (yaw 0° while track ~252°). NaN = face next WP.
        let wps = vec![sample_wp()];
        let items = plan_items(
            &wps,
            PlanOptions {
                takeoff: true,
                rtl: true,
            },
        );
        for (i, item) in items.iter().enumerate() {
            let MavMessage::MISSION_ITEM_INT(msg) = mission_item_int_for(item, i as u16, 1, i == 0)
            else {
                panic!("expected MISSION_ITEM_INT for item {i}");
            };
            assert!(
                msg.param4.is_nan(),
                "item {i} ({:?}) yaw must be NaN, got {}",
                item,
                msg.param4
            );
        }
    }

    #[test]
    fn first_item_is_current_others_are_not() {
        let items = plan_items(&[sample_wp(), sample_wp()], PlanOptions::default());
        let MavMessage::MISSION_ITEM_INT(first) =
            mission_item_for_request(0, &items, 1).expect("seq 0")
        else {
            panic!("expected MISSION_ITEM_INT");
        };
        let MavMessage::MISSION_ITEM_INT(second) =
            mission_item_for_request(1, &items, 1).expect("seq 1")
        else {
            panic!("expected MISSION_ITEM_INT");
        };
        assert_eq!(first.current, 1);
        assert_eq!(second.current, 0);
        // Out-of-range seq is rejected
        assert!(mission_item_for_request(2, &items, 1).is_none());
    }

    #[test]
    fn plan_items_prepends_takeoff_and_appends_rtl() {
        let wps = vec![sample_wp(), sample_wp()];
        let items = plan_items(
            &wps,
            PlanOptions {
                takeoff: true,
                rtl: true,
            },
        );
        assert_eq!(items.len(), 4);
        assert!(matches!(items[0], PlannedItem::Takeoff(_)));
        assert!(matches!(items[1], PlannedItem::Waypoint(_)));
        assert!(matches!(items[2], PlannedItem::Waypoint(_)));
        assert!(matches!(items[3], PlannedItem::Rtl));

        // Empty plan never invents takeoff/RTL
        assert!(
            plan_items(
                &[],
                PlanOptions {
                    takeoff: true,
                    rtl: true
                }
            )
            .is_empty()
        );

        // Options off → plain waypoints only
        assert_eq!(plan_items(&wps, PlanOptions::default()).len(), 2);
    }

    #[test]
    fn takeoff_and_rtl_encode_expected_commands() {
        let wps = vec![sample_wp()];
        let items = plan_items(
            &wps,
            PlanOptions {
                takeoff: true,
                rtl: true,
            },
        );
        let MavMessage::MISSION_ITEM_INT(to) = mission_item_int_for(&items[0], 0, 1, true) else {
            panic!("expected MISSION_ITEM_INT takeoff");
        };
        assert_eq!(to.command, MavCmd::MAV_CMD_NAV_TAKEOFF);
        assert_eq!(to.x, 473_977_420);
        assert_eq!(to.y, 85_455_940);
        assert!((to.z - 50.0).abs() < f32::EPSILON);

        let MavMessage::MISSION_ITEM_INT(rtl) = mission_item_int_for(&items[2], 2, 1, false) else {
            panic!("expected MISSION_ITEM_INT rtl");
        };
        assert_eq!(rtl.command, MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH);
        // PX4 rejects RTL under GLOBAL_RELATIVE_ALT with x=0 (INVALID_PARAM5_X);
        // MAV_FRAME_MISSION marks coords unused.
        assert_eq!(rtl.frame, MavFrame::MAV_FRAME_MISSION);
        assert_eq!(rtl.x, 0);
        assert_eq!(rtl.y, 0);
        assert_eq!(rtl.z, 0.0);
    }

    #[test]
    fn mission_start_is_command_long_with_first_seq() {
        let MavMessage::COMMAND_LONG(msg) = mission_start_message(1, 0) else {
            panic!("expected COMMAND_LONG");
        };
        assert_eq!(msg.command, MavCmd::MAV_CMD_MISSION_START);
        assert_eq!(msg.param1, 0.0);
        assert_eq!(msg.param2, 0.0);
        assert_eq!(msg.target_system, 1);
        assert_eq!(msg.target_component, 0);

        let start = MavCmd::MAV_CMD_MISSION_START as u16;
        assert_eq!(
            mission_start_result_from_ack(start, MavResult::MAV_RESULT_ACCEPTED as u8),
            Some(MissionResult::Accepted)
        );
        assert_eq!(
            mission_start_result_from_ack(start, MavResult::MAV_RESULT_DENIED as u8),
            Some(MissionResult::Denied)
        );
        assert_eq!(
            mission_start_result_from_ack(start, MavResult::MAV_RESULT_FAILED as u8),
            Some(MissionResult::Failed)
        );
        // Different command → not ours
        assert_eq!(mission_start_result_from_ack(16, 0), None);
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
