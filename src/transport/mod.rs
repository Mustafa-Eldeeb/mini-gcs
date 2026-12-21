use crate::ids::{EndpointId, Scope, VehicleKey};
use crate::logging::LogHandle;
use crate::protocol::gcs_heartbeat;
use crate::runtime::{Shutdown, forward};
use crate::telemetry::{
    Event, GCS_SYSTEM_ID, LatestStore, Stats, TelemetryEvent, TransportEvent, TransportState,
    backoff_delay, parse,
};
use mavlink::AsyncConnection;
use mavlink::AsyncMavConnection;
use mavlink::dialects::common::MavMessage;
use std::collections::HashMap;
use std::sync::atomic::Ordering;
use std::sync::{Arc, LazyLock, Mutex, mpsc};
use std::time::Duration;

// GCS component id: standard MAVLink ground station (MAV_COMP_ID_MISSIONPLANNER)
pub const GCS_COMPONENT_ID: u8 = 190;
pub const GCS_HEARTBEAT_PERIOD: Duration = Duration::from_secs(1);
// Consecutive recv errors after which the socket is torn down and reconnected
pub const MAX_RECV_ERRORS_BEFORE_RECONNECT: u32 = 5;

// A Parse error means the frame was already consumed by the decoder (CRC
// passed) but a field could not be modelled — e.g. MavCmd=0 has no enum
// variant. That is not a dead transport: skip the frame, keep the link.
// Io errors still mean the socket itself failed.
pub fn recv_error_is_transport_failure(e: &mavlink::error::MessageReadError) -> bool {
    !matches!(e, mavlink::error::MessageReadError::Parse(_))
}

// Shared Tokio runtime behind every transport task: async connect/recv/send
// and the heartbeat timer run here, so one runtime serves every endpoint
// instead of a thread per socket. Plain threads (UI, command service) reach
// it through `runtime_handle`.
static RUNTIME: LazyLock<tokio::runtime::Runtime> = LazyLock::new(|| {
    tokio::runtime::Builder::new_multi_thread()
        .enable_all()
        .build()
        .expect("tokio runtime")
});

pub fn runtime_handle() -> &'static tokio::runtime::Handle {
    RUNTIME.handle()
}

// The live connection shared between the receiver task and anything that
// sends (heartbeat task, command service). The receiver installs a new
// connection on every (re)connect and clears it before retrying, so senders
// never write to a torn-down transport.
#[derive(Default)]
pub struct SharedConn {
    conn: Mutex<Option<Arc<AsyncConnection<MavMessage>>>>,
}

impl SharedConn {
    pub fn install(&self, conn: Arc<AsyncConnection<MavMessage>>) {
        *self.conn.lock().unwrap_or_else(|e| e.into_inner()) = Some(conn);
    }

    pub fn clear(&self) {
        *self.conn.lock().unwrap_or_else(|e| e.into_inner()) = None;
    }

    pub fn get(&self) -> Option<Arc<AsyncConnection<MavMessage>>> {
        self.conn.lock().unwrap_or_else(|e| e.into_inner()).clone()
    }
}

// Link state of one endpoint as the UI remembers it: the socket state plus
// the last transport / transmit error (cleared when the link recovers).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct EndpointStatus {
    pub state: TransportState,
    pub error: Option<String>,
    pub tx_error: Option<String>,
}

// Transmit one message on the shared link (command service). Drives the async
// send from this plain thread: `Handle::block_on` panics only when called
// from inside a runtime task, and the service is not one.
pub fn send_message(shared: &SharedConn, msg: &MavMessage) -> Result<(), String> {
    let Some(conn) = shared.get() else {
        return Err("no connection".to_string());
    };
    let header = mavlink::MavHeader {
        system_id: GCS_SYSTEM_ID as u32,
        component_id: GCS_COMPONENT_ID,
        sequence: 0, // overwritten by the connection's sequence counter
    };
    runtime_handle()
        .block_on(conn.send(&header, msg))
        .map(|_| ())
        .map_err(|e| format!("{e:?}"))
}

// Heartbeat sender state, one per endpoint.
pub struct MavlinkSender {
    shared: Arc<SharedConn>,
    events: mpsc::SyncSender<Event>,
    stats: Arc<Stats>,
    latest: Arc<LatestStore>,
    endpoint: EndpointId,
}

impl MavlinkSender {
    async fn send(&self, msg: &MavMessage) -> Result<usize, String> {
        let Some(conn) = self.shared.get() else {
            // No connection installed yet; the sender simply waits
            return Ok(0);
        };
        let header = mavlink::MavHeader {
            system_id: GCS_SYSTEM_ID as u32,
            component_id: GCS_COMPONENT_ID,
            sequence: 0, // overwritten by the connection's sequence counter
        };
        conn.send(&header, msg).await.map_err(|e| format!("{e:?}"))
    }

    // Report a TX error once, then report recovery once when sending works again
    fn report(&self, error: Option<&str>, had_error: &mut bool) -> bool {
        match (error, *had_error) {
            (Some(_), false) | (None, true) => {
                let event = Event::now(
                    Scope::endpoint(self.endpoint),
                    TelemetryEvent::TxError(error.map(str::to_string)),
                );
                *had_error = error.is_some();
                forward(&self.events, event, &self.stats, &self.latest)
            }
            _ => true,
        }
    }
}

// Periodic GCS heartbeat transmission as a task on the shared runtime.
pub fn spawn_sender(
    shared: Arc<SharedConn>,
    events: mpsc::SyncSender<Event>,
    stats: Arc<Stats>,
    latest: Arc<LatestStore>,
    endpoint: EndpointId,
    shutdown: Arc<Shutdown>,
) {
    drop(RUNTIME.spawn(async move {
        let sender = MavlinkSender {
            shared,
            events,
            stats,
            latest,
            endpoint,
        };
        let mut had_error = false;
        let mut ticker = tokio::time::interval(GCS_HEARTBEAT_PERIOD);
        ticker.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
        loop {
            // The first tick fires immediately: a heartbeat goes out as soon
            // as a link exists, then every period (same as the old thread).
            ticker.tick().await;
            if shutdown.is_triggered() {
                return;
            }
            match sender.send(&gcs_heartbeat()).await {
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
        }
    }));
}

// Connect / receive loop for one endpoint as a task on the shared runtime.
// Every event is logged before it is queued (a full queue can drop it) and
// everything is keyed by (endpoint, sysid) so links stay isolated.
#[allow(clippy::too_many_arguments)] // one task per endpoint: link + log + lifecycle
pub fn spawn_receiver(
    tx: mpsc::SyncSender<Event>,
    stats: Arc<Stats>,
    shared: Arc<SharedConn>,
    endpoint_id: EndpointId,
    endpoint: String,
    log: Option<LogHandle>,
    latest: Arc<LatestStore>,
    shutdown: Arc<Shutdown>,
) {
    drop(RUNTIME.spawn(async move {
        // Log every receiver-side event before handing it to the UI channel,
        // so a full channel (dropped in forward) never loses the file record.
        macro_rules! emit {
            ($scope:expr, $kind:expr) => {{
                let kind = $kind;
                if let Some(handle) = log.as_ref() {
                    handle.write(&kind);
                }
                forward(&tx, Event::now($scope, kind), &stats, &latest)
            }};
        }
        // Link-level events belong to the endpoint, not to any single vehicle.
        let link_scope = Scope::endpoint(endpoint_id);
        let mut attempt: u32 = 0;
        loop {
            if shutdown.is_triggered() {
                shared.clear();
                return;
            }
            let phase = if attempt == 0 {
                TransportEvent::Connecting
            } else {
                TransportEvent::Reconnecting
            };
            if !emit!(link_scope, TelemetryEvent::Transport(phase)) {
                return;
            }
            match mavlink::connect_async::<MavMessage>(&endpoint).await {
                Err(e) => {
                    // Report through the same channel as telemetry, then back off and retry
                    let event = TelemetryEvent::Transport(TransportEvent::Failed(format!("{e:?}")));
                    if !emit!(link_scope, event) {
                        return;
                    }
                    tokio::time::sleep(backoff_delay(attempt)).await;
                    attempt = attempt.saturating_add(1);
                }
                Ok(conn) => {
                    attempt = 0;
                    let conn = Arc::new(conn);
                    // Publish the connection so the heartbeat task can transmit on it
                    shared.install(Arc::clone(&conn));
                    if !emit!(link_scope, TelemetryEvent::Transport(TransportEvent::Up)) {
                        return;
                    }
                    let mut recv_errors: u32 = 0;
                    let mut had_transport_error = false;
                    loop {
                        if shutdown.is_triggered() {
                            shared.clear();
                            return;
                        }
                        match conn.recv().await {
                            Ok((header, msg)) => {
                                // A later success clears a transient Io failure
                                // without waiting for a full reconnect cycle.
                                if had_transport_error {
                                    had_transport_error = false;
                                    if !emit!(
                                        link_scope,
                                        TelemetryEvent::Transport(TransportEvent::Up)
                                    ) {
                                        return;
                                    }
                                }
                                recv_errors = 0;
                                stats.received.fetch_add(1, Ordering::Relaxed);
                                let sysid = header.system_id;
                                let Some(kind) = parse(sysid, msg) else {
                                    continue;
                                };
                                // Route by (endpoint, sysid): two vehicles on
                                // different links may share a system id.
                                let scope = Scope::vehicle(VehicleKey {
                                    endpoint: endpoint_id,
                                    sysid: u8::try_from(sysid).unwrap_or(0),
                                });
                                if !emit!(scope, kind) {
                                    return;
                                }
                            }
                            Err(e) => {
                                if !recv_error_is_transport_failure(&e) {
                                    // Frame already consumed; do not latch
                                    // CONNECTION ERROR or count toward reconnect.
                                    continue;
                                }
                                // Surface the error in the UI instead of only printing it
                                let event = TelemetryEvent::Transport(TransportEvent::Failed(
                                    format!("recv error: {e:?}"),
                                ));
                                if !emit!(link_scope, event) {
                                    return;
                                }
                                had_transport_error = true;
                                recv_errors += 1;
                                if recv_errors >= MAX_RECV_ERRORS_BEFORE_RECONNECT {
                                    // Tear the connection down and go through the
                                    // connect loop again (emits Reconnecting next)
                                    shared.clear();
                                    break;
                                }
                                tokio::time::sleep(backoff_delay(recv_errors)).await;
                            }
                        }
                    }
                }
            }
        }
    }));
}

// Registry of live endpoints: one [`SharedConn`] per [`EndpointId`]. The
// command service sends through [`Links::send`], which routes by the
// vehicle's endpoint, so a second link needs no service changes.
#[derive(Clone, Default)]
pub struct Links {
    conns: Arc<Mutex<HashMap<EndpointId, Arc<SharedConn>>>>,
}

impl Links {
    // The connection slot for an endpoint, created on first use.
    pub fn entry(&self, id: EndpointId) -> Arc<SharedConn> {
        self.conns
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .entry(id)
            .or_default()
            .clone()
    }

    // Sends on the endpoint that owns `key`; unknown endpoint = no link yet.
    pub fn send(&self, key: VehicleKey, msg: &MavMessage) -> Result<(), String> {
        let shared = self
            .conns
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .get(&key.endpoint)
            .cloned();
        match shared {
            Some(shared) => send_message(&shared, msg),
            None => Err(format!("endpoint {} has no link", key.endpoint.0)),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::runtime::CHANNEL_CAPACITY;
    use mavlink::dialects::common::{HEARTBEAT_DATA, MavAutopilot, MavModeFlag, MavState, MavType};
    use std::io::Cursor;
    use std::net::UdpSocket;
    use std::time::Instant;

    #[test]
    fn parse_errors_are_not_transport_failures() {
        // Observed on PX4 SITL: MavCmd=0 has no enum variant, so the dialect
        // returns InvalidEnum after the frame is already consumed.
        let parse =
            mavlink::error::MessageReadError::Parse(mavlink::error::ParserError::InvalidEnum {
                enum_type: "MavCmd",
                value: 0,
            });
        assert!(!recv_error_is_transport_failure(&parse));
        let unknown =
            mavlink::error::MessageReadError::Parse(mavlink::error::ParserError::UnknownMessage {
                id: 999_999,
            });
        assert!(!recv_error_is_transport_failure(&unknown));
        let io = mavlink::error::MessageReadError::Io(std::io::Error::new(
            std::io::ErrorKind::BrokenPipe,
            "peer gone",
        ));
        assert!(recv_error_is_transport_failure(&io));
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
        let latest = Arc::new(LatestStore::default());
        let endpoint = format!("udpout:127.0.0.1:{port}");
        let shutdown = Arc::new(Shutdown::new());
        spawn_receiver(
            tx.clone(),
            Arc::clone(&stats),
            Arc::clone(&shared),
            EndpointId::MAIN,
            endpoint,
            None,
            Arc::clone(&latest),
            Arc::clone(&shutdown),
        );
        spawn_sender(
            shared,
            tx,
            Arc::clone(&stats),
            latest,
            EndpointId::MAIN,
            shutdown,
        );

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

    // A COMMAND_ACK whose command field is 0 fails enum decode (no MavCmd
    // variant). That must not latch CONNECTION ERROR: heartbeats after the
    // bad frame still have to arrive with no Transport::Failed in between.
    // Waits for the first GCS heartbeat on a fake vehicle's socket and
    // returns the GCS address to reply to.
    fn wait_gcs_heartbeat(vehicle: &UdpSocket) -> Option<std::net::SocketAddr> {
        let mut buf = [0u8; 512];
        let deadline = Instant::now() + Duration::from_secs(10);
        while Instant::now() < deadline {
            let Ok((n, from)) = vehicle.recv_from(&mut buf) else {
                continue;
            };
            let mut reader = mavlink::MavlinkReader::new(Cursor::new(&buf[..n]));
            if let Ok((_, MavMessage::HEARTBEAT(hb))) = reader.read_any_message::<MavMessage>()
                && hb.mavtype == MavType::MAV_TYPE_GCS
            {
                return Some(from);
            }
        }
        None
    }

    // One heartbeat frame from a fake vehicle with the given system id.
    fn vehicle_heartbeat_frame(sysid: u8) -> Vec<u8> {
        let mut frame = mavlink::MAVLinkV2MessageRaw::new();
        frame.serialize_message(
            mavlink::MavHeader {
                system_id: u32::from(sysid),
                component_id: 1,
                sequence: 0,
            },
            &MavMessage::HEARTBEAT(HEARTBEAT_DATA {
                custom_mode: 0,
                mavtype: MavType::MAV_TYPE_QUADROTOR,
                autopilot: MavAutopilot::MAV_AUTOPILOT_PX4,
                base_mode: MavModeFlag::DEFAULT,
                system_status: MavState::MAV_STATE_STANDBY,
                mavlink_version: HEARTBEAT_DATA::DEFAULT.mavlink_version,
            }),
        );
        frame.raw_bytes().to_vec()
    }

    // Two links, two fake vehicles: each heartbeat must be tagged with the
    // endpoint it arrived on, so sysid 1 on link A never mixes with link B.
    #[test]
    fn two_endpoints_keep_their_vehicles_isolated() {
        let probe_a = UdpSocket::bind("127.0.0.1:0").unwrap();
        let port_a = probe_a.local_addr().unwrap().port();
        drop(probe_a);
        let probe_b = UdpSocket::bind("127.0.0.1:0").unwrap();
        let port_b = probe_b.local_addr().unwrap().port();
        drop(probe_b);

        let vehicle_a = UdpSocket::bind(("127.0.0.1", port_a)).unwrap();
        vehicle_a
            .set_read_timeout(Some(Duration::from_secs(10)))
            .unwrap();
        let vehicle_b = UdpSocket::bind(("127.0.0.1", port_b)).unwrap();
        vehicle_b
            .set_read_timeout(Some(Duration::from_secs(10)))
            .unwrap();

        let (tx, rx) = mpsc::sync_channel(CHANNEL_CAPACITY);
        let stats = Arc::new(Stats::default());
        let latest = Arc::new(LatestStore::default());
        let shutdown = Arc::new(Shutdown::new());
        let shared_a = Arc::new(SharedConn::default());
        let shared_b = Arc::new(SharedConn::default());

        spawn_receiver(
            tx.clone(),
            Arc::clone(&stats),
            Arc::clone(&shared_a),
            EndpointId(0),
            format!("udpout:127.0.0.1:{port_a}"),
            None,
            Arc::clone(&latest),
            Arc::clone(&shutdown),
        );
        spawn_sender(
            shared_a,
            tx.clone(),
            Arc::clone(&stats),
            Arc::clone(&latest),
            EndpointId(0),
            Arc::clone(&shutdown),
        );
        spawn_receiver(
            tx.clone(),
            Arc::clone(&stats),
            Arc::clone(&shared_b),
            EndpointId(1),
            format!("udpout:127.0.0.1:{port_b}"),
            None,
            Arc::clone(&latest),
            Arc::clone(&shutdown),
        );
        spawn_sender(
            shared_b,
            tx,
            Arc::clone(&stats),
            Arc::clone(&latest),
            EndpointId(1),
            shutdown,
        );

        // Both fake vehicles learn their GCS address, then identify themselves
        // with the SAME sysid on link A only — link B uses sysid 2.
        let gcs_a = wait_gcs_heartbeat(&vehicle_a).expect("link A heartbeat");
        vehicle_a
            .send_to(&vehicle_heartbeat_frame(1), gcs_a)
            .unwrap();
        let gcs_b = wait_gcs_heartbeat(&vehicle_b).expect("link B heartbeat");
        vehicle_b
            .send_to(&vehicle_heartbeat_frame(2), gcs_b)
            .unwrap();

        let mut saw_a = false;
        let mut saw_b = false;
        let deadline = Instant::now() + Duration::from_secs(10);
        while Instant::now() < deadline && !(saw_a && saw_b) {
            match rx.recv_timeout(Duration::from_millis(500)) {
                Ok(event) => {
                    if matches!(event.kind, TelemetryEvent::Heartbeat { .. })
                        && let Scope::Vehicle(key) = event.scope
                    {
                        saw_a |= key.endpoint == EndpointId(0) && key.sysid == 1;
                        saw_b |= key.endpoint == EndpointId(1) && key.sysid == 2;
                    }
                }
                Err(_) => continue,
            }
        }
        assert!(saw_a, "heartbeat from link A never arrived");
        assert!(saw_b, "heartbeat from link B never arrived");
    }

    // Commands route by the vehicle's endpoint: unknown link first, then a
    // link with no installed connection.
    #[test]
    fn links_route_by_endpoint() {
        let links = Links::default();
        let msg = gcs_heartbeat();
        let key = VehicleKey {
            endpoint: EndpointId(3),
            sysid: 1,
        };
        assert!(links.send(key, &msg).is_err(), "no link registered yet");

        let _shared = links.entry(key.endpoint);
        assert_eq!(links.send(key, &msg), Err("no connection".to_string()));
    }

    #[test]
    fn mavcmd_zero_frame_does_not_fail_the_link() {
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
        let latest = Arc::new(LatestStore::default());
        let shutdown = Arc::new(Shutdown::new());
        spawn_receiver(
            tx.clone(),
            Arc::clone(&stats),
            Arc::clone(&shared),
            EndpointId::MAIN,
            format!("udpout:127.0.0.1:{port}"),
            None,
            Arc::clone(&latest),
            Arc::clone(&shutdown),
        );
        spawn_sender(
            shared,
            tx,
            Arc::clone(&stats),
            latest,
            EndpointId::MAIN,
            shutdown,
        );

        let mut buf = [0u8; 512];
        let mut gcs_addr = None;
        let deadline = Instant::now() + Duration::from_secs(10);
        while gcs_addr.is_none() && Instant::now() < deadline {
            match vehicle.recv_from(&mut buf) {
                Ok((n, from)) => {
                    let mut reader = mavlink::MavlinkReader::new(Cursor::new(&buf[..n]));
                    if let Ok((_, MavMessage::HEARTBEAT(hb))) =
                        reader.read_any_message::<MavMessage>()
                        && hb.mavtype == MavType::MAV_TYPE_GCS
                    {
                        gcs_addr = Some(from);
                    }
                }
                Err(_) => break,
            }
        }
        let gcs_addr = gcs_addr.expect("GCS source address known after heartbeat");

        let send_raw = |bytes: &[u8]| {
            vehicle.send_to(bytes, gcs_addr).unwrap();
        };

        // 1) healthy vehicle heartbeat
        let mut frame = mavlink::MAVLinkV2MessageRaw::new();
        frame.serialize_message(
            mavlink::MavHeader {
                system_id: 1,
                component_id: 1,
                sequence: 0,
            },
            &MavMessage::HEARTBEAT(HEARTBEAT_DATA {
                custom_mode: 0,
                mavtype: MavType::MAV_TYPE_QUADROTOR,
                autopilot: MavAutopilot::MAV_AUTOPILOT_PX4,
                base_mode: MavModeFlag::DEFAULT,
                system_status: MavState::MAV_STATE_STANDBY,
                mavlink_version: HEARTBEAT_DATA::DEFAULT.mavlink_version,
            }),
        );
        send_raw(frame.raw_bytes());

        // 2) COMMAND_ACK with command=0 (MavCmd has no 0 variant on the wire)
        let mut bad = mavlink::MAVLinkV2MessageRaw::new();
        bad.serialize_message(
            mavlink::MavHeader {
                system_id: 1,
                component_id: 1,
                sequence: 1,
            },
            &MavMessage::COMMAND_ACK(mavlink::dialects::common::COMMAND_ACK_DATA::default()),
        );
        let mut bad_bytes = bad.raw_bytes().to_vec();
        // MAVLink2: payload starts at offset 10; first field is command (u16 LE)
        assert!(bad_bytes.len() > 12, "frame too short to patch");
        let payload_len = bad_bytes[1] as usize;
        bad_bytes[10] = 0;
        bad_bytes[11] = 0;
        // Recompute CRC after the patch so the frame is accepted then fails enum decode
        let header_size = 9usize; // MAVLink2 min header
        let crc = mavlink::calculate_crc(&bad_bytes[1..1 + header_size + payload_len], 143);
        let crc_at = 1 + header_size + payload_len;
        bad_bytes[crc_at..crc_at + 2].copy_from_slice(&crc.to_le_bytes());
        send_raw(&bad_bytes);

        // 3) another healthy heartbeat after the bad frame
        frame.serialize_message(
            mavlink::MavHeader {
                system_id: 1,
                component_id: 1,
                sequence: 2,
            },
            &MavMessage::HEARTBEAT(HEARTBEAT_DATA {
                custom_mode: 0,
                mavtype: MavType::MAV_TYPE_QUADROTOR,
                autopilot: MavAutopilot::MAV_AUTOPILOT_PX4,
                base_mode: MavModeFlag::DEFAULT,
                system_status: MavState::MAV_STATE_STANDBY,
                mavlink_version: HEARTBEAT_DATA::DEFAULT.mavlink_version,
            }),
        );
        send_raw(frame.raw_bytes());

        let mut heartbeats = 0u32;
        let mut failed = 0u32;
        let deadline = Instant::now() + Duration::from_secs(5);
        while Instant::now() < deadline && heartbeats < 2 {
            match rx.recv_timeout(Duration::from_millis(500)) {
                Ok(event) => match event.kind {
                    TelemetryEvent::Heartbeat { .. } => heartbeats += 1,
                    TelemetryEvent::Transport(TransportEvent::Failed(_)) => failed += 1,
                    _ => {}
                },
                Err(_) => continue,
            }
        }
        assert_eq!(failed, 0, "parse error must not emit Transport::Failed");
        assert!(
            heartbeats >= 2,
            "expected heartbeats before and after bad frame, got {heartbeats}"
        );
    }
}
