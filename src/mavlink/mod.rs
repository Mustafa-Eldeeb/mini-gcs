mod command;
mod mission;

pub use command::{ArmResult, ack_timed_out, arm_disarm_message, arm_result_from_ack};
pub use mission::{
    DEFAULT_MISSION_ALT_M, MissionResult, PlanOptions, WP_REMOVE_RADIUS_PX, Waypoint,
    mission_count_message, mission_item_for_request, mission_result_from_ack,
    mission_start_message, mission_start_result_from_ack, mission_timed_out,
    nearest_waypoint_screen, plan_items,
};

use crate::logging::LogWriter;
use crate::telemetry::{
    Event, GCS_SYSTEM_ID, Stats, TelemetryEvent, TransportEvent, VehicleId, backoff_delay, parse,
};
use mavlink::MavConnection;
use mavlink::dialects::common::{
    HEARTBEAT_DATA, MavAutopilot, MavMessage, MavModeFlag, MavState, MavType,
};
use std::sync::atomic::Ordering;
use std::sync::{Arc, Mutex, mpsc};
use std::thread;
use std::time::Duration;

// GCS component id: standard MAVLink ground station (MAV_COMP_ID_MISSIONPLANNER)
pub const GCS_COMPONENT_ID: u8 = 190;
pub const GCS_HEARTBEAT_PERIOD: Duration = Duration::from_secs(1);
// How many events may wait between the receiver thread and the UI before we start dropping
pub const CHANNEL_CAPACITY: usize = 256;
// Consecutive recv errors after which the socket is torn down and reconnected
pub const MAX_RECV_ERRORS_BEFORE_RECONNECT: u32 = 5;

// Sends without ever blocking: if the UI is behind and the channel is full, the event is
// dropped and counted per kind. Returns false when the UI side is gone and the thread should stop.
pub fn forward(tx: &mpsc::SyncSender<Event>, event: Event, stats: &Stats) -> bool {
    match tx.try_send(event) {
        Ok(()) => true,
        Err(mpsc::TrySendError::Full(event)) => {
            stats.count_drop(&event.kind);
            true
        }
        Err(mpsc::TrySendError::Disconnected(_)) => false,
    }
}

// The live connection shared between the receiver and the sender thread. The
// receiver installs a new connection on every (re)connect and clears it before
// retrying, so the sender never writes to a torn-down transport.
#[derive(Default)]
pub struct SharedConn {
    conn: Mutex<Option<Arc<mavlink::Connection<MavMessage>>>>,
}

impl SharedConn {
    pub fn install(&self, conn: Arc<mavlink::Connection<MavMessage>>) {
        *self.conn.lock().unwrap_or_else(|e| e.into_inner()) = Some(conn);
    }

    pub fn clear(&self) {
        *self.conn.lock().unwrap_or_else(|e| e.into_inner()) = None;
    }

    pub fn get(&self) -> Option<Arc<mavlink::Connection<MavMessage>>> {
        self.conn.lock().unwrap_or_else(|e| e.into_inner()).clone()
    }
}

// The heartbeat a ground control station broadcasts, per the MAVLink heartbeat
// protocol: MAV_TYPE_GCS with MAV_AUTOPILOT_INVALID marks a non-autopilot component.
fn gcs_heartbeat() -> MavMessage {
    MavMessage::HEARTBEAT(HEARTBEAT_DATA {
        custom_mode: 0,
        mavtype: MavType::MAV_TYPE_GCS,
        autopilot: MavAutopilot::MAV_AUTOPILOT_INVALID,
        base_mode: MavModeFlag::DEFAULT,
        system_status: MavState::MAV_STATE_STANDBY,
        mavlink_version: HEARTBEAT_DATA::DEFAULT.mavlink_version,
    })
}

// Transmit abstraction on the shared link. Future vehicle commands can go
// through `send` as well; everything stays off the UI thread.
pub struct MavlinkSender {
    shared: Arc<SharedConn>,
    events: mpsc::SyncSender<Event>,
    stats: Arc<Stats>,
}

// Thin transport helper: send any message on the current connection (UI commands)
pub fn send_message(shared: &SharedConn, msg: &MavMessage) -> Result<(), String> {
    let Some(conn) = shared.get() else {
        return Err("no connection".to_string());
    };
    let header = mavlink::MavHeader {
        system_id: GCS_SYSTEM_ID as u32,
        component_id: GCS_COMPONENT_ID,
        sequence: 0, // overwritten by the connection's sequence counter
    };
    conn.send(&header, msg)
        .map(|_| ())
        .map_err(|e| format!("{e:?}"))
}

impl MavlinkSender {
    fn send(&self, msg: &MavMessage) -> Result<usize, String> {
        let Some(conn) = self.shared.get() else {
            // No connection installed yet; the sender simply waits
            return Ok(0);
        };
        let header = mavlink::MavHeader {
            system_id: GCS_SYSTEM_ID as u32,
            component_id: GCS_COMPONENT_ID,
            sequence: 0, // overwritten by the connection's sequence counter
        };
        conn.send(&header, msg).map_err(|e| format!("{e:?}"))
    }

    // Report a TX error once, then report recovery once when sending works again
    fn report(&self, error: Option<&str>, had_error: &mut bool) -> bool {
        match (error, *had_error) {
            (Some(_), false) | (None, true) => {
                let event = Event::now(TelemetryEvent::TxError(error.map(str::to_string)));
                *had_error = error.is_some();
                forward(&self.events, event, &self.stats)
            }
            _ => true,
        }
    }
}

// Periodic GCS heartbeat transmission on its own thread
pub fn spawn_sender(shared: Arc<SharedConn>, events: mpsc::SyncSender<Event>, stats: Arc<Stats>) {
    thread::spawn(move || {
        let sender = MavlinkSender {
            shared,
            events,
            stats,
        };
        let mut had_error = false;
        loop {
            match sender.send(&gcs_heartbeat()) {
                Ok(_) => {
                    if !sender.report(None, &mut had_error) {
                        return;
                    }
                }
                Err(e) => {
                    if !sender.report(Some(&e), &mut had_error) {
                        return;
                    }
                }
            }
            thread::sleep(GCS_HEARTBEAT_PERIOD);
        }
    });
}

pub fn spawn_receiver(
    tx: mpsc::SyncSender<Event>,
    stats: Arc<Stats>,
    shared: Arc<SharedConn>,
    vehicle: Arc<VehicleId>,
    endpoint: String,
    mut log: Option<LogWriter>,
) {
    // Log every receiver-side event before handing it to the UI channel, so a
    // full channel (dropped in forward) never loses the record from the file.
    macro_rules! emit {
        ($kind:expr) => {{
            let kind = $kind;
            if let Some(writer) = log.as_mut() {
                writer.write(&kind);
            }
            forward(&tx, Event::now(kind), &stats)
        }};
    }
    thread::spawn(move || {
        let mut attempt: u32 = 0;
        loop {
            let phase = if attempt == 0 {
                TransportEvent::Connecting
            } else {
                TransportEvent::Reconnecting
            };
            if !emit!(TelemetryEvent::Transport(phase)) {
                return;
            }
            match mavlink::connect::<MavMessage>(&endpoint) {
                Err(e) => {
                    // Report through the same channel as telemetry, then back off and retry
                    let event = TelemetryEvent::Transport(TransportEvent::Failed(format!("{e:?}")));
                    if !emit!(event) {
                        return;
                    }
                    thread::sleep(backoff_delay(attempt));
                    attempt = attempt.saturating_add(1);
                }
                Ok(conn) => {
                    attempt = 0;
                    let conn = Arc::new(conn);
                    // Publish the connection so the sender thread can transmit on it
                    shared.install(Arc::clone(&conn));
                    if !emit!(TelemetryEvent::Transport(TransportEvent::Up)) {
                        return;
                    }
                    let mut recv_errors: u32 = 0;
                    loop {
                        match conn.recv() {
                            Ok((header, msg)) => {
                                recv_errors = 0;
                                stats.received.fetch_add(1, Ordering::Relaxed);
                                let sysid = header.system_id;
                                let Some(kind) = parse(sysid, msg) else {
                                    continue;
                                };
                                if matches!(kind, TelemetryEvent::Heartbeat { .. }) {
                                    vehicle.store_from_heartbeat(sysid);
                                }
                                if !emit!(kind) {
                                    return;
                                }
                            }
                            Err(e) => {
                                // Surface the error in the UI instead of only printing it
                                let event = TelemetryEvent::Transport(TransportEvent::Failed(
                                    format!("recv error: {e:?}"),
                                ));
                                if !emit!(event) {
                                    return;
                                }
                                recv_errors += 1;
                                if recv_errors >= MAX_RECV_ERRORS_BEFORE_RECONNECT {
                                    // Tear the connection down and go through the
                                    // connect loop again (emits Reconnecting next)
                                    shared.clear();
                                    break;
                                }
                                thread::sleep(backoff_delay(recv_errors));
                            }
                        }
                    }
                }
            }
        }
    });
}

// Parsed command line: endpoint and optional --replay file
#[derive(Debug, Clone, PartialEq)]
pub struct CliArgs {
    pub endpoint: String,
    pub replay: Option<String>,
}

// CLI: optional endpoint positional arg, optional --replay <file>.
// Flags (tokens starting with '-') are never treated as endpoints.
pub fn parse_cli(args: impl IntoIterator<Item = String>) -> CliArgs {
    let mut endpoint: Option<String> = None;
    let mut replay: Option<String> = None;
    let mut iter = args.into_iter().skip(1);
    while let Some(arg) = iter.next() {
        if arg == "--replay" {
            replay = iter.next().filter(|v| !v.is_empty());
        } else if let Some(file) = arg.strip_prefix("--replay=") {
            if !file.is_empty() {
                replay = Some(file.to_string());
            }
        } else if !arg.is_empty() && !arg.starts_with('-') && endpoint.is_none() {
            endpoint = Some(arg);
        }
    }
    CliArgs {
        endpoint: endpoint.unwrap_or_else(|| "udpin:0.0.0.0:14550".to_string()),
        replay,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Cursor;
    use std::net::UdpSocket;
    use std::time::Instant;

    // Kept as a thin wrapper so endpoint-focused tests read naturally
    fn endpoint_from_args(args: impl IntoIterator<Item = String>) -> String {
        parse_cli(args).endpoint
    }

    #[test]
    fn per_kind_drop_counters_track_each_event_type() {
        let (tx, _rx) = mpsc::sync_channel(1);
        let stats = Stats::default();
        assert!(forward(
            &tx,
            Event::now(TelemetryEvent::Heartbeat {
                base_mode: None,
                custom_mode: None,
            }),
            &stats
        ));
        assert!(forward(
            &tx,
            Event::now(TelemetryEvent::Attitude {
                roll_deg: 0.0,
                pitch_deg: 0.0,
                yaw_deg: 0.0
            }),
            &stats
        ));
        assert!(forward(
            &tx,
            Event::now(TelemetryEvent::Position {
                lat: 1.0,
                lon: 2.0,
                alt_m: 3.0,
                vx_mps: None,
                vy_mps: None,
                vz_mps: None,
            }),
            &stats
        ));
        assert_eq!(stats.dropped.load(Ordering::Relaxed), 2);
        assert_eq!(stats.dropped_attitude.load(Ordering::Relaxed), 1);
        assert_eq!(stats.dropped_position.load(Ordering::Relaxed), 1);
        assert_eq!(stats.dropped_heartbeat.load(Ordering::Relaxed), 0);
    }

    #[test]
    fn full_channel_drops_instead_of_blocking() {
        let (tx, _rx) = mpsc::sync_channel(1);
        let stats = Stats::default();
        assert!(forward(
            &tx,
            Event::now(TelemetryEvent::Heartbeat {
                base_mode: None,
                custom_mode: None,
            }),
            &stats
        ));
        // The channel holds one event and nobody reads it, so this one must be dropped
        assert!(forward(
            &tx,
            Event::now(TelemetryEvent::Heartbeat {
                base_mode: None,
                custom_mode: None,
            }),
            &stats
        ));
        assert_eq!(stats.dropped.load(Ordering::Relaxed), 1);
    }

    #[test]
    fn closed_channel_stops_the_receiver() {
        let (tx, rx) = mpsc::sync_channel(1);
        drop(rx);
        assert!(!forward(
            &tx,
            Event::now(TelemetryEvent::Heartbeat {
                base_mode: None,
                custom_mode: None,
            }),
            &Stats::default()
        ));
    }

    #[test]
    fn endpoint_defaults_and_cli_override() {
        assert_eq!(endpoint_from_args(["gcs".into()]), "udpin:0.0.0.0:14550");
        assert_eq!(
            endpoint_from_args(["gcs".into(), "udpout:127.0.0.1:18570".into()]),
            "udpout:127.0.0.1:18570"
        );
        // Flag-like tokens are not endpoints
        assert_eq!(
            endpoint_from_args(["gcs".into(), "--help".into()]),
            "udpin:0.0.0.0:14550"
        );
        assert_eq!(
            endpoint_from_args(["gcs".into(), "".into()]),
            "udpin:0.0.0.0:14550"
        );
    }

    #[test]
    fn parse_cli_handles_replay_and_endpoint() {
        assert_eq!(
            parse_cli(["gcs".into()]),
            CliArgs {
                endpoint: "udpin:0.0.0.0:14550".into(),
                replay: None
            }
        );
        assert_eq!(
            parse_cli(["gcs".into(), "udpout:1.2.3.4:1".into()]),
            CliArgs {
                endpoint: "udpout:1.2.3.4:1".into(),
                replay: None
            }
        );
        assert_eq!(
            parse_cli([
                "gcs".into(),
                "--replay".into(),
                "samples/flight-sample.jsonl".into()
            ]),
            CliArgs {
                endpoint: "udpin:0.0.0.0:14550".into(),
                replay: Some("samples/flight-sample.jsonl".into())
            }
        );
        // Endpoint and replay together
        assert_eq!(
            parse_cli([
                "gcs".into(),
                "udpout:127.0.0.1:18570".into(),
                "--replay".into(),
                "a.jsonl".into()
            ]),
            CliArgs {
                endpoint: "udpout:127.0.0.1:18570".into(),
                replay: Some("a.jsonl".into())
            }
        );
        // --replay= form
        assert_eq!(
            parse_cli(["gcs".into(), "--replay=b.jsonl".into()]),
            CliArgs {
                endpoint: "udpin:0.0.0.0:14550".into(),
                replay: Some("b.jsonl".into())
            }
        );
        // --replay with missing file value
        assert_eq!(
            parse_cli(["gcs".into(), "--replay".into()]),
            CliArgs {
                endpoint: "udpin:0.0.0.0:14550".into(),
                replay: None
            }
        );
    }

    // End-to-end loopback: a fake vehicle (as a stand-in for PX4 SITL) must
    // receive our GCS heartbeat, and its heartbeat must reach the UI channel.
    #[test]
    fn gcs_heartbeat_round_trip_with_peer() {
        // Pick a free UDP port for the fake vehicle
        let probe = UdpSocket::bind("127.0.0.1:0").unwrap();
        let port = probe.local_addr().unwrap().port();
        drop(probe);

        let vehicle = UdpSocket::bind(("127.0.0.1", port)).unwrap();
        vehicle
            .set_read_timeout(Some(Duration::from_secs(10)))
            .unwrap();

        let (tx, rx) = mpsc::sync_channel(CHANNEL_CAPACITY);
        let stats = Arc::new(Stats::default());
        let shared = Arc::new(SharedConn::default());
        let vehicle_id = Arc::new(VehicleId::default());
        let endpoint = format!("udpout:127.0.0.1:{port}");
        spawn_receiver(
            tx.clone(),
            Arc::clone(&stats),
            Arc::clone(&shared),
            Arc::clone(&vehicle_id),
            endpoint,
            None,
        );
        spawn_sender(shared, tx, Arc::clone(&stats));

        // 1) The vehicle must receive a well-formed GCS heartbeat from us
        let mut buf = [0u8; 512];
        let mut gcs_addr = None;
        let mut saw_gcs_heartbeat = false;
        let deadline = Instant::now() + Duration::from_secs(10);
        while Instant::now() < deadline && !saw_gcs_heartbeat {
            let (n, from) = match vehicle.recv_from(&mut buf) {
                Ok(v) => v,
                Err(_) => break,
            };
            gcs_addr = Some(from);
            let mut reader = mavlink::MavlinkReader::new(Cursor::new(&buf[..n]));
            if let Ok((header, MavMessage::HEARTBEAT(hb))) = reader.read_any_message::<MavMessage>()
                && hb.mavtype == MavType::MAV_TYPE_GCS
                && hb.autopilot == MavAutopilot::MAV_AUTOPILOT_INVALID
                && header.system_id == GCS_SYSTEM_ID as u32
                && header.component_id == GCS_COMPONENT_ID
            {
                saw_gcs_heartbeat = true;
            }
        }
        assert!(
            saw_gcs_heartbeat,
            "fake vehicle never received a valid GCS heartbeat"
        );

        // 2) The vehicle's own heartbeat must arrive on the GCS event channel.
        //    It is sent from the vehicle's bound socket back to the GCS address
        //    learned from the GCS heartbeat.
        let gcs_addr = gcs_addr.expect("GCS source address known after heartbeat");
        let vehicle_heartbeat = MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            custom_mode: 0,
            mavtype: MavType::MAV_TYPE_QUADROTOR,
            autopilot: MavAutopilot::MAV_AUTOPILOT_PX4,
            base_mode: MavModeFlag::DEFAULT,
            system_status: MavState::MAV_STATE_STANDBY,
            mavlink_version: HEARTBEAT_DATA::DEFAULT.mavlink_version,
        });
        let mut frame = mavlink::MAVLinkV2MessageRaw::new();
        frame.serialize_message(
            mavlink::MavHeader {
                system_id: 1,
                component_id: 1,
                sequence: 0,
            },
            &vehicle_heartbeat,
        );
        vehicle.send_to(frame.raw_bytes(), gcs_addr).unwrap();

        let mut saw_vehicle_heartbeat = false;
        let deadline = Instant::now() + Duration::from_secs(10);
        while Instant::now() < deadline && !saw_vehicle_heartbeat {
            match rx.recv_timeout(Duration::from_millis(500)) {
                Ok(event) => {
                    if matches!(event.kind, TelemetryEvent::Heartbeat { .. }) {
                        saw_vehicle_heartbeat = true;
                    }
                }
                Err(_) => continue,
            }
        }
        assert!(
            saw_vehicle_heartbeat,
            "GCS never received the vehicle heartbeat"
        );
    }
}
