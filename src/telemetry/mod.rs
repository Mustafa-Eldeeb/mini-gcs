use mavlink::dialects::common::MavMessage;
use serde::{Deserialize, Deserializer, Serialize};
use std::collections::VecDeque;
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};
use std::time::{Duration, Instant};

pub const LINK_TIMEOUT: Duration = Duration::from_secs(2);
// Attitude / position older than this is shown as stale (streams run at ~50 Hz)
pub const TELEMETRY_STALE: Duration = Duration::from_secs(3);
pub const HISTORY_SECS: f64 = 60.0;
// GCS system id used when parsing (loop-back of our own frames is rejected)
pub const GCS_SYSTEM_ID: u8 = 255;
// MAV_MODE_FLAG_SAFETY_ARMED — bit 7 of HEARTBEAT.base_mode (observed: 29 vs 157 on PX4)
pub const SAFETY_ARMED: u8 = 128;

// True when the MAV_MODE_FLAG_SAFETY_ARMED bit is set in base_mode.
// Observed live on PX4 SITL: disarmed base_mode=29, armed base_mode=157 (29|128).
pub fn armed_from_base_mode(base_mode: u8) -> bool {
    base_mode & SAFETY_ARMED != 0
}

// PX4 flight mode decoded from HEARTBEAT.custom_mode.
// Layout observed live (PX4 SITL): main mode = bits 16..19, AUTO sub mode = bits 24..27.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum FlightMode {
    Manual,
    AltCtl,
    PosCtl,
    Acro,
    Offboard,
    Stabilized,
    AutoReady,
    AutoTakeoff,
    AutoLoiter,
    AutoMission,
    AutoRtl,
    AutoLand,
    // Unrecognised main/sub combination; carries the raw custom_mode for display
    Unknown(u32),
}

// Decodes PX4 custom_mode into a flight mode. Main mode in bits 16-19,
// AUTO sub-mode in bits 24-27 (values observed via MAV_CMD_DO_SET_MODE on SITL).
pub fn flight_mode_from_custom_mode(custom_mode: u32) -> FlightMode {
    let main = (custom_mode >> 16) & 0xF;
    let sub = (custom_mode >> 24) & 0xF;
    match main {
        1 => FlightMode::Manual,
        2 => FlightMode::AltCtl,
        3 => FlightMode::PosCtl,
        4 => match sub {
            1 => FlightMode::AutoReady,
            2 => FlightMode::AutoTakeoff,
            3 => FlightMode::AutoLoiter,
            4 => FlightMode::AutoMission,
            5 => FlightMode::AutoRtl,
            6 => FlightMode::AutoLand,
            _ => FlightMode::Unknown(custom_mode),
        },
        5 => FlightMode::Acro,
        6 => FlightMode::Offboard,
        7 => FlightMode::Stabilized,
        _ => FlightMode::Unknown(custom_mode),
    }
}

// Operator-facing label; unknown modes always show the raw custom_mode value.
pub fn flight_mode_label(mode: &FlightMode) -> String {
    match mode {
        FlightMode::Manual => "MANUAL".into(),
        FlightMode::AltCtl => "ALTCTL".into(),
        FlightMode::PosCtl => "POSCTL".into(),
        FlightMode::Acro => "ACRO".into(),
        FlightMode::Offboard => "OFFBOARD".into(),
        FlightMode::Stabilized => "STABILIZED".into(),
        FlightMode::AutoReady => "AUTO READY".into(),
        FlightMode::AutoTakeoff => "AUTO TAKEOFF".into(),
        FlightMode::AutoLoiter => "AUTO LOITER".into(),
        FlightMode::AutoMission => "AUTO MISSION".into(),
        FlightMode::AutoRtl => "AUTO RTL".into(),
        FlightMode::AutoLand => "AUTO LAND".into(),
        FlightMode::Unknown(raw) => format!("Unknown (raw: {raw})"),
    }
}

// Adds a [time, value] sample and drops samples older than the history window
pub fn push_sample(history: &mut VecDeque<[f64; 2]>, time: f64, value: f64) {
    history.push_back([time, value]);
    while history.front().is_some_and(|p| time - p[0] > HISTORY_SECS) {
        history.pop_front();
    }
}

// A position is usable only when it is finite, inside the WGS84 degree ranges and
// not the (0, 0) placeholder that autopilots emit before the first GPS fix.
pub fn valid_gps(lat: f64, lon: f64) -> bool {
    lat.is_finite()
        && lon.is_finite()
        && (-90.0..=90.0).contains(&lat)
        && (-180.0..=180.0).contains(&lon)
        && !(lat == 0.0 && lon == 0.0)
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub enum TelemetryEvent {
    // base_mode / custom_mode from HEARTBEAT; None = unknown (legacy unit-form logs)
    Heartbeat {
        #[serde(default)]
        base_mode: Option<u8>,
        #[serde(default)]
        custom_mode: Option<u32>,
    },
    Attitude {
        roll_deg: f32,
        pitch_deg: f32,
        yaw_deg: f32,
    },
    Position {
        lat: f64,
        lon: f64,
        alt_m: f64,
    },
    // COMMAND_ACK as raw ids so the event stays serde-friendly without mavlink derives
    CommandAck {
        command: u16,
        result: u8,
    },
    // Reports the state of the transport itself (socket / recv errors)
    Transport(TransportEvent),
    // A transmit error (Some) or its recovery (None)
    TxError(Option<String>),
}

// Shadow used only for Deserialize so legacy logs with unit `"Heartbeat"` still load.
#[derive(Deserialize)]
#[serde(untagged)]
enum TelemetryEventDe {
    LegacyUnit(LegacyUnitEvent),
    Full(FullEvent),
}

#[derive(Deserialize)]
enum LegacyUnitEvent {
    Heartbeat,
}

#[derive(Deserialize)]
enum FullEvent {
    Heartbeat {
        #[serde(default)]
        base_mode: Option<u8>,
        #[serde(default)]
        custom_mode: Option<u32>,
    },
    Attitude {
        roll_deg: f32,
        pitch_deg: f32,
        yaw_deg: f32,
    },
    Position {
        lat: f64,
        lon: f64,
        alt_m: f64,
    },
    CommandAck {
        command: u16,
        result: u8,
    },
    Transport(TransportEvent),
    TxError(Option<String>),
}

impl From<FullEvent> for TelemetryEvent {
    fn from(e: FullEvent) -> Self {
        match e {
            FullEvent::Heartbeat {
                base_mode,
                custom_mode,
            } => TelemetryEvent::Heartbeat {
                base_mode,
                custom_mode,
            },
            FullEvent::Attitude {
                roll_deg,
                pitch_deg,
                yaw_deg,
            } => TelemetryEvent::Attitude {
                roll_deg,
                pitch_deg,
                yaw_deg,
            },
            FullEvent::Position { lat, lon, alt_m } => TelemetryEvent::Position { lat, lon, alt_m },
            FullEvent::CommandAck { command, result } => {
                TelemetryEvent::CommandAck { command, result }
            }
            FullEvent::Transport(t) => TelemetryEvent::Transport(t),
            FullEvent::TxError(e) => TelemetryEvent::TxError(e),
        }
    }
}

impl<'de> Deserialize<'de> for TelemetryEvent {
    fn deserialize<D>(deserializer: D) -> Result<Self, D::Error>
    where
        D: Deserializer<'de>,
    {
        match TelemetryEventDe::deserialize(deserializer)? {
            TelemetryEventDe::LegacyUnit(LegacyUnitEvent::Heartbeat) => {
                Ok(TelemetryEvent::Heartbeat {
                    base_mode: None,
                    custom_mode: None,
                })
            }
            TelemetryEventDe::Full(e) => Ok(e.into()),
        }
    }
}

// What the receiver thread knows about the connection underneath the telemetry
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum TransportEvent {
    // A connection attempt is in progress
    Connecting,
    // The transport is up. This is NOT proof that an autopilot is reachable:
    // a UDP socket binds successfully even with nothing on the network.
    Up,
    // Backing off before the next connection attempt
    Reconnecting,
    // A connect or recv error; the receiver keeps retrying after reporting it
    Failed(String),
}

// Transport state as remembered by the UI
#[derive(Debug, Clone, PartialEq)]
pub enum TransportState {
    Connecting,
    Up,
    Reconnecting,
    Failed,
}

// An event together with the time the receiver thread saw it, so the UI can
// compute ages from real arrival times instead of when the queue was drained.
pub struct Event {
    pub received_at: Instant,
    pub kind: TelemetryEvent,
}

impl Event {
    pub fn now(kind: TelemetryEvent) -> Self {
        Self {
            received_at: Instant::now(),
            kind,
        }
    }
}

// Counters shared between the receiver thread and the UI
#[derive(Default)]
pub struct Stats {
    // Every MAVLink message that arrived, including the ones we do not use
    pub received: AtomicU64,
    // Events dropped because the channel to the UI was full
    pub dropped: AtomicU64,
    // Per-kind drops so a flood of one message type is visible on its own
    pub dropped_heartbeat: AtomicU64,
    pub dropped_attitude: AtomicU64,
    pub dropped_position: AtomicU64,
    pub dropped_other: AtomicU64,
}

impl Stats {
    pub fn count_drop(&self, kind: &TelemetryEvent) {
        self.dropped.fetch_add(1, Ordering::Relaxed);
        match kind {
            TelemetryEvent::Heartbeat { .. } => {
                self.dropped_heartbeat.fetch_add(1, Ordering::Relaxed);
            }
            TelemetryEvent::Attitude { .. } => {
                self.dropped_attitude.fetch_add(1, Ordering::Relaxed);
            }
            TelemetryEvent::Position { .. } => {
                self.dropped_position.fetch_add(1, Ordering::Relaxed);
            }
            _ => {
                self.dropped_other.fetch_add(1, Ordering::Relaxed);
            }
        }
    }
}

// Vehicle system id learned from inbound heartbeats (0 = not seen yet).
// Shared between the receiver thread and the UI for command targeting.
#[derive(Default)]
pub struct VehicleId {
    pub sysid: AtomicU32,
}

impl VehicleId {
    pub fn store_from_heartbeat(&self, sysid: u32) {
        // Keep the first real vehicle id; ignore looped-back GCS frames and 0
        if sysid != 0 && sysid != GCS_SYSTEM_ID as u32 && self.sysid.load(Ordering::Relaxed) == 0 {
            self.sysid.store(sysid, Ordering::Relaxed);
        }
    }

    pub fn load(&self) -> Option<u32> {
        match self.sysid.load(Ordering::Relaxed) {
            0 => None,
            id => Some(id),
        }
    }
}

// Converts one MAVLink message into a telemetry event. `sysid` is the
// sender's system id from the frame header; our own GCS id is rejected so a
// looped-back or forwarded copy of our heartbeat cannot fake a vehicle.
pub fn parse(sysid: u32, msg: MavMessage) -> Option<TelemetryEvent> {
    if sysid == GCS_SYSTEM_ID as u32 {
        return None;
    }
    match msg {
        MavMessage::HEARTBEAT(h) => Some(TelemetryEvent::Heartbeat {
            base_mode: Some(h.base_mode.bits()),
            custom_mode: Some(h.custom_mode),
        }),
        MavMessage::ATTITUDE(a) => Some(TelemetryEvent::Attitude {
            roll_deg: a.roll.to_degrees(),
            pitch_deg: a.pitch.to_degrees(),
            yaw_deg: a.yaw.to_degrees(),
        }),
        MavMessage::GLOBAL_POSITION_INT(p) => Some(TelemetryEvent::Position {
            lat: p.lat as f64 / 1e7,
            lon: p.lon as f64 / 1e7,
            alt_m: p.alt as f64 / 1000.0,
        }),
        MavMessage::COMMAND_ACK(a) => Some(TelemetryEvent::CommandAck {
            command: a.command as u16,
            result: a.result as u8,
        }),
        _ => None,
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum LinkState {
    Waiting,
    Connected,
    Lost,
    Reconnecting,
    ConnectionError,
}

// Combines heartbeat freshness with the transport state. A failed or
// reconnecting transport outranks any previously seen heartbeat.
pub fn link_state(
    last_heartbeat: Option<Instant>,
    transport: &TransportState,
    now: Instant,
) -> LinkState {
    match transport {
        TransportState::Failed => LinkState::ConnectionError,
        TransportState::Reconnecting => LinkState::Reconnecting,
        TransportState::Connecting => LinkState::Waiting,
        TransportState::Up => match last_heartbeat {
            None => LinkState::Waiting,
            Some(t) if now.duration_since(t) <= LINK_TIMEOUT => LinkState::Connected,
            Some(_) => LinkState::Lost,
        },
    }
}

// Bounded exponential backoff: 250 ms, 500 ms, 1 s, 2 s, then capped at 4 s
pub fn backoff_delay(attempt: u32) -> Duration {
    let shift = attempt.min(4);
    Duration::from_millis(250_u64 << shift)
}

#[derive(Default)]
pub struct Telemetry {
    pub roll_deg: f32,
    pub pitch_deg: f32,
    pub yaw_deg: f32,
    pub lat: f64,
    pub lon: f64,
    pub alt_m: f64,
    // True once at least one valid GPS position fix has been received
    pub has_fix: bool,
    // Arrival times used to flag stale attitude / position in the UI
    pub last_attitude: Option<Instant>,
    pub last_position: Option<Instant>,
}

// Age label for a telemetry field: empty when fresh or never seen
pub fn stale_marker(last: Option<Instant>, now: Instant) -> &'static str {
    match last {
        Some(t) if now.duration_since(t) > TELEMETRY_STALE => " (stale)",
        _ => "",
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mavlink::dialects::common::ATTITUDE_DATA;

    #[test]
    fn attitude_is_converted_to_degrees() {
        let msg = MavMessage::ATTITUDE(ATTITUDE_DATA {
            roll: std::f32::consts::PI,
            ..Default::default()
        });
        let Some(TelemetryEvent::Attitude { roll_deg, .. }) = parse(1, msg) else {
            panic!("expected attitude");
        };
        assert!((roll_deg - 180.0).abs() < 0.001);
    }

    #[test]
    fn parse_rejects_our_own_gcs_sysid() {
        // A looped-back copy of our GCS heartbeat must not count as a vehicle
        assert_eq!(
            parse(
                GCS_SYSTEM_ID as u32,
                MavMessage::HEARTBEAT(Default::default())
            ),
            None
        );
        assert!(parse(1, MavMessage::HEARTBEAT(Default::default())).is_some());
    }

    #[test]
    fn heartbeat_carries_raw_base_mode() {
        // Observed live on PX4 SITL: disarmed base_mode=29, armed base_mode=157
        let disarmed = MavMessage::HEARTBEAT(mavlink::dialects::common::HEARTBEAT_DATA {
            base_mode: mavlink::dialects::common::MavModeFlag::from_bits_truncate(29),
            custom_mode: 50_593_792, // 0x03040000 AUTO LOITER (idle default)
            ..Default::default()
        });
        assert_eq!(
            parse(1, disarmed),
            Some(TelemetryEvent::Heartbeat {
                base_mode: Some(29),
                custom_mode: Some(50_593_792),
            })
        );
        let armed = MavMessage::HEARTBEAT(mavlink::dialects::common::HEARTBEAT_DATA {
            base_mode: mavlink::dialects::common::MavModeFlag::from_bits_truncate(157),
            custom_mode: 50_593_792,
            ..Default::default()
        });
        assert_eq!(
            parse(1, armed),
            Some(TelemetryEvent::Heartbeat {
                base_mode: Some(157),
                custom_mode: Some(50_593_792),
            })
        );
    }

    #[test]
    fn armed_flag_is_bit_7_of_base_mode() {
        // PX4 SITL observed values (raw base_mode)
        assert!(!armed_from_base_mode(29)); // disarmed: STABILIZE|GUIDED|AUTO|CUSTOM
        assert!(armed_from_base_mode(157)); // armed: 128|29
        assert!(armed_from_base_mode(SAFETY_ARMED));
        assert!(!armed_from_base_mode(0));
        assert!(!armed_from_base_mode(127));
        assert!(armed_from_base_mode(128));
    }

    #[test]
    fn flight_mode_decodes_observed_px4_custom_modes() {
        // Values observed live via MAV_CMD_DO_SET_MODE on PX4 SITL
        assert_eq!(
            flight_mode_from_custom_mode(50_593_792), // 0x03040000 idle default
            FlightMode::AutoLoiter
        );
        assert_eq!(
            flight_mode_from_custom_mode(65_536), // 0x00010000
            FlightMode::Manual
        );
        assert_eq!(
            flight_mode_from_custom_mode(131_072), // 0x00020000
            FlightMode::AltCtl
        );
        assert_eq!(
            flight_mode_from_custom_mode(196_608), // 0x00030000
            FlightMode::PosCtl
        );
        assert_eq!(
            flight_mode_from_custom_mode(327_680), // 0x00050000
            FlightMode::Acro
        );
        assert_eq!(
            flight_mode_from_custom_mode(393_216), // 0x00060000
            FlightMode::Offboard
        );
        assert_eq!(
            flight_mode_from_custom_mode(458_752), // 0x00070000
            FlightMode::Stabilized
        );
        assert_eq!(
            flight_mode_from_custom_mode(33_816_576), // 0x02040000
            FlightMode::AutoTakeoff
        );
        assert_eq!(
            flight_mode_from_custom_mode(67_371_008), // 0x04040000
            FlightMode::AutoMission
        );
        assert_eq!(
            flight_mode_from_custom_mode(84_148_224), // 0x05040000
            FlightMode::AutoRtl
        );
        // Unknown main mode keeps the raw value
        assert_eq!(
            flight_mode_from_custom_mode(0x0009_0000),
            FlightMode::Unknown(0x0009_0000)
        );
        assert_eq!(
            flight_mode_label(&FlightMode::Unknown(12345)),
            "Unknown (raw: 12345)"
        );
        assert_eq!(flight_mode_label(&FlightMode::AutoLoiter), "AUTO LOITER");
    }

    #[test]
    fn legacy_unit_heartbeat_log_line_still_loads() {
        // Old JSONL: {"t_ms":0,"kind":"Heartbeat"} must parse with fields unknown
        let legacy = r#"{"t_ms":806,"kind":"Heartbeat"}"#;
        let record: crate::logging::LogRecord = serde_json::from_str(legacy).expect("legacy");
        assert_eq!(
            record.kind,
            TelemetryEvent::Heartbeat {
                base_mode: None,
                custom_mode: None,
            }
        );

        // Mid-form logs (base_mode only) load via #[serde(default)] on custom_mode
        let mid = r#"{"t_ms":10,"kind":{"Heartbeat":{"base_mode":157}}}"#;
        let record: crate::logging::LogRecord = serde_json::from_str(mid).expect("mid");
        assert_eq!(
            record.kind,
            TelemetryEvent::Heartbeat {
                base_mode: Some(157),
                custom_mode: None,
            }
        );

        // Full form carries both observed raw values
        let modern = r#"{"t_ms":10,"kind":{"Heartbeat":{"base_mode":29,"custom_mode":50593792}}}"#;
        let record: crate::logging::LogRecord = serde_json::from_str(modern).expect("modern");
        assert_eq!(
            record.kind,
            TelemetryEvent::Heartbeat {
                base_mode: Some(29),
                custom_mode: Some(50_593_792),
            }
        );
    }

    #[test]
    fn global_position_int_is_scaled_to_degrees_and_metres() {
        let msg =
            MavMessage::GLOBAL_POSITION_INT(mavlink::dialects::common::GLOBAL_POSITION_INT_DATA {
                lat: 473_977_420, // 47.397742 °
                lon: 85_455_940,  // 8.545594 °
                alt: 488_000,     // 488.0 m AMSL
                ..Default::default()
            });
        let Some(TelemetryEvent::Position { lat, lon, alt_m }) = parse(1, msg) else {
            panic!("expected position");
        };
        assert!((lat - 47.397742).abs() < 1e-6);
        assert!((lon - 8.545594).abs() < 1e-6);
        assert!((alt_m - 488.0).abs() < 1e-6);
    }

    #[test]
    fn global_position_int_zero_placeholder_still_parses_but_ui_rejects() {
        // parse itself only scales; GPS validation is applied later in the UI
        let msg =
            MavMessage::GLOBAL_POSITION_INT(mavlink::dialects::common::GLOBAL_POSITION_INT_DATA {
                lat: 0,
                lon: 0,
                alt: 0,
                ..Default::default()
            });
        let Some(TelemetryEvent::Position { lat, lon, .. }) = parse(1, msg) else {
            panic!("expected position");
        };
        assert!(!valid_gps(lat, lon));
    }

    #[test]
    fn command_ack_is_forwarded_as_raw_ids() {
        let msg = MavMessage::COMMAND_ACK(mavlink::dialects::common::COMMAND_ACK_DATA {
            command: mavlink::dialects::common::MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
            result: mavlink::dialects::common::MavResult::MAV_RESULT_ACCEPTED,
        });
        assert_eq!(
            parse(1, msg),
            Some(TelemetryEvent::CommandAck {
                command: 400,
                result: 0
            })
        );
        // Our own looped-back ACK must be ignored
        let msg = MavMessage::COMMAND_ACK(mavlink::dialects::common::COMMAND_ACK_DATA {
            command: mavlink::dialects::common::MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
            result: mavlink::dialects::common::MavResult::MAV_RESULT_ACCEPTED,
        });
        assert_eq!(parse(GCS_SYSTEM_ID as u32, msg), None);
    }

    #[test]
    fn vehicle_id_ignores_gcs_and_zero() {
        let v = VehicleId::default();
        assert_eq!(v.load(), None);
        v.store_from_heartbeat(0);
        assert_eq!(v.load(), None);
        v.store_from_heartbeat(GCS_SYSTEM_ID as u32);
        assert_eq!(v.load(), None);
        v.store_from_heartbeat(1);
        assert_eq!(v.load(), Some(1));
        // First real id stays stable
        v.store_from_heartbeat(2);
        assert_eq!(v.load(), Some(1));
    }

    #[test]
    fn stale_marker_flags_old_samples_only() {
        let now = Instant::now();
        assert_eq!(stale_marker(None, now), "");
        assert_eq!(stale_marker(Some(now), now), "");
        assert_eq!(stale_marker(Some(now - TELEMETRY_STALE), now), "");
        assert_eq!(
            stale_marker(Some(now - TELEMETRY_STALE - Duration::from_millis(1)), now),
            " (stale)"
        );
    }

    #[test]
    fn link_state_follows_heartbeat_age() {
        let start = Instant::now();
        let up = TransportState::Up;
        assert_eq!(link_state(None, &up, start), LinkState::Waiting);
        assert_eq!(
            link_state(Some(start), &up, start + LINK_TIMEOUT),
            LinkState::Connected
        );
        assert_eq!(
            link_state(Some(start), &up, start + Duration::from_secs(3)),
            LinkState::Lost
        );
    }

    #[test]
    fn transport_state_overrides_heartbeat() {
        let now = Instant::now();
        let fresh = Some(now);
        assert_eq!(
            link_state(fresh, &TransportState::Failed, now),
            LinkState::ConnectionError
        );
        assert_eq!(
            link_state(fresh, &TransportState::Reconnecting, now),
            LinkState::Reconnecting
        );
        assert_eq!(
            link_state(fresh, &TransportState::Connecting, now),
            LinkState::Waiting
        );
        // Socket up but no heartbeat yet is not a connection
        assert_eq!(
            link_state(None, &TransportState::Up, now),
            LinkState::Waiting
        );
    }

    #[test]
    fn heartbeat_age_uses_arrival_timestamp() {
        // An event stamped 3 s ago must read as Lost even when it is drained now
        let arrival = Instant::now() - Duration::from_secs(3);
        assert_eq!(
            link_state(Some(arrival), &TransportState::Up, Instant::now()),
            LinkState::Lost
        );
        let fresh_arrival = Instant::now();
        assert_eq!(
            link_state(Some(fresh_arrival), &TransportState::Up, Instant::now()),
            LinkState::Connected
        );
    }

    #[test]
    fn backoff_delay_grows_and_stays_bounded() {
        assert_eq!(backoff_delay(0), Duration::from_millis(250));
        assert_eq!(backoff_delay(1), Duration::from_millis(500));
        assert_eq!(backoff_delay(2), Duration::from_millis(1000));
        assert!(backoff_delay(10) <= Duration::from_secs(4));
        assert!(backoff_delay(10) > backoff_delay(0));
    }

    #[test]
    fn old_samples_are_dropped() {
        let mut history = VecDeque::new();
        push_sample(&mut history, 0.0, 1.0);
        push_sample(&mut history, 30.0, 2.0);
        push_sample(&mut history, 61.0, 3.0);
        assert_eq!(history, [[30.0, 2.0], [61.0, 3.0]]);
    }

    #[test]
    fn gps_validation_accepts_real_coordinates() {
        assert!(valid_gps(47.397742, 8.545594));
        assert!(valid_gps(-33.8688, -151.2093));
        assert!(valid_gps(0.0, 12.5));
        assert!(valid_gps(12.5, 0.0));
    }

    #[test]
    fn gps_validation_rejects_placeholder_and_out_of_range() {
        // (0, 0) is the pre-fix placeholder and must not centre the map
        assert!(!valid_gps(0.0, 0.0));
        assert!(!valid_gps(91.0, 0.0));
        assert!(!valid_gps(-91.0, 0.0));
        assert!(!valid_gps(0.0, 181.0));
        assert!(!valid_gps(0.0, -181.0));
        assert!(!valid_gps(f64::NAN, 0.0));
        assert!(!valid_gps(45.0, f64::INFINITY));
    }
}
