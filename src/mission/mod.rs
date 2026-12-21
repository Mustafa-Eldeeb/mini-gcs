//! Mission planning domain: the operator's plan, its expansion into wire
//! items and the mission-upload outcome vocabulary.
//!
//! MAVLink encoding lives in [`crate::protocol::mission`].

use std::time::{Duration, Instant};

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

// True when `sent_at` is old enough that we should give up waiting for
// mission traffic (`timeout` comes from the runtime's mission timeout).
pub fn mission_timed_out(sent_at: Instant, now: Instant, timeout: Duration) -> bool {
    now.duration_since(sent_at) >= timeout
}

// Mission upload flow: idle → MISSION_COUNT sent → answering MISSION_REQUEST* → ACK / timeout.
// `key` records which vehicle the transfer belongs to, so an ACK or request
// from another vehicle can never advance this one.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub enum MissionPhase {
    #[default]
    Idle,
    // MISSION_COUNT sent; waiting for first MISSION_REQUEST*
    CountSent {
        key: crate::ids::VehicleKey,
        sent_at: Instant,
    },
    // Vehicle is pulling items; `sent` = number of MISSION_ITEM_INT answered so far
    Transferring {
        key: crate::ids::VehicleKey,
        sent_at: Instant,
        sent: u16,
    },
    Result {
        result: MissionResult,
        at: Instant,
    },
    // Upload clicked with zero waypoints — surface why nothing was sent
    NoPlan,
}

// MAV_CMD_MISSION_START flow (after a successful upload)
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub enum StartPhase {
    #[default]
    Idle,
    Waiting {
        key: crate::ids::VehicleKey,
        sent_at: Instant,
    },
    Result {
        result: MissionResult,
        at: Instant,
    },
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
    fn mission_timeout_is_five_seconds() {
        let sent = std::time::Instant::now();
        let timeout = std::time::Duration::from_millis(MISSION_TIMEOUT_MS);
        assert!(!mission_timed_out(sent, sent, timeout));
        assert!(!mission_timed_out(
            sent,
            sent + std::time::Duration::from_millis(4_999),
            timeout
        ));
        assert!(mission_timed_out(
            sent,
            sent + std::time::Duration::from_millis(5_000),
            timeout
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
