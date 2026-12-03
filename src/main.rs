use eframe::egui;
use egui_plot::{Line, Plot, PlotPoints};
use mavlink::MavConnection;
use mavlink::dialects::common::{
    HEARTBEAT_DATA, MavAutopilot, MavMessage, MavModeFlag, MavState, MavType,
};
use std::collections::VecDeque;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex, mpsc};
use std::thread;
use std::time::{Duration, Instant};
use walkers::{HttpTiles, Map, MapMemory, lon_lat, sources::OpenStreetMap};

const LINK_TIMEOUT: Duration = Duration::from_secs(2);
// Attitude / position older than this is shown as stale (streams run at ~50 Hz)
const TELEMETRY_STALE: Duration = Duration::from_secs(3);
const HISTORY_SECS: f64 = 60.0;
// How many events may wait between the receiver thread and the UI before we start dropping
const CHANNEL_CAPACITY: usize = 256;
// GCS identity: standard MAVLink ground station system/component IDs (as QGC uses)
const GCS_SYSTEM_ID: u8 = 255;
const GCS_COMPONENT_ID: u8 = 190; // MAV_COMP_ID_MISSIONPLANNER
const GCS_HEARTBEAT_PERIOD: Duration = Duration::from_secs(1);

// Adds a [time, value] sample and drops samples older than the history window
fn push_sample(history: &mut VecDeque<[f64; 2]>, time: f64, value: f64) {
    history.push_back([time, value]);
    while history.front().is_some_and(|p| time - p[0] > HISTORY_SECS) {
        history.pop_front();
    }
}

// A position is usable only when it is finite, inside the WGS84 degree ranges and
// not the (0, 0) placeholder that autopilots emit before the first GPS fix.
fn valid_gps(lat: f64, lon: f64) -> bool {
    lat.is_finite()
        && lon.is_finite()
        && (-90.0..=90.0).contains(&lat)
        && (-180.0..=180.0).contains(&lon)
        && !(lat == 0.0 && lon == 0.0)
}

#[derive(Debug, Clone, PartialEq)]
enum TelemetryEvent {
    Heartbeat,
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
    // Reports the state of the transport itself (socket / recv errors)
    Transport(TransportEvent),
    // A transmit error (Some) or its recovery (None)
    TxError(Option<String>),
}

// What the receiver thread knows about the connection underneath the telemetry
#[derive(Debug, Clone, PartialEq)]
enum TransportEvent {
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
enum TransportState {
    Connecting,
    Up,
    Reconnecting,
    Failed,
}

// An event together with the time the receiver thread saw it, so the UI can
// compute ages from real arrival times instead of when the queue was drained.
struct Event {
    received_at: Instant,
    kind: TelemetryEvent,
}

impl Event {
    fn now(kind: TelemetryEvent) -> Self {
        Self {
            received_at: Instant::now(),
            kind,
        }
    }
}

// Counters shared between the receiver thread and the UI
#[derive(Default)]
struct Stats {
    // Every MAVLink message that arrived, including the ones we do not use
    received: AtomicU64,
    // Events dropped because the channel to the UI was full
    dropped: AtomicU64,
    // Per-kind drops so a flood of one message type is visible on its own
    dropped_heartbeat: AtomicU64,
    dropped_attitude: AtomicU64,
    dropped_position: AtomicU64,
    dropped_other: AtomicU64,
}

impl Stats {
    fn count_drop(&self, kind: &TelemetryEvent) {
        self.dropped.fetch_add(1, Ordering::Relaxed);
        match kind {
            TelemetryEvent::Heartbeat => {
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

// Converts one MAVLink message into a telemetry event. `sysid` is the
// sender's system id from the frame header; our own GCS id is rejected so a
// looped-back or forwarded copy of our heartbeat cannot fake a vehicle.
fn parse(sysid: u32, msg: MavMessage) -> Option<TelemetryEvent> {
    if sysid == GCS_SYSTEM_ID as u32 {
        return None;
    }
    match msg {
        MavMessage::HEARTBEAT(_) => Some(TelemetryEvent::Heartbeat),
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
        _ => None,
    }
}

#[derive(Debug, PartialEq)]
enum LinkState {
    Waiting,
    Connected,
    Lost,
    Reconnecting,
    ConnectionError,
}

// Combines heartbeat freshness with the transport state. A failed or
// reconnecting transport outranks any previously seen heartbeat.
fn link_state(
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
fn backoff_delay(attempt: u32) -> Duration {
    let shift = attempt.min(4);
    Duration::from_millis(250_u64 << shift)
}

// Consecutive recv errors after which the socket is torn down and reconnected
const MAX_RECV_ERRORS_BEFORE_RECONNECT: u32 = 5;

// Sends without ever blocking: if the UI is behind and the channel is full, the event is
// dropped and counted per kind. Returns false when the UI side is gone and the thread should stop.
fn forward(tx: &mpsc::SyncSender<Event>, event: Event, stats: &Stats) -> bool {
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
struct SharedConn {
    conn: Mutex<Option<Arc<mavlink::Connection<MavMessage>>>>,
}

impl SharedConn {
    fn install(&self, conn: Arc<mavlink::Connection<MavMessage>>) {
        *self.conn.lock().unwrap_or_else(|e| e.into_inner()) = Some(conn);
    }

    fn clear(&self) {
        *self.conn.lock().unwrap_or_else(|e| e.into_inner()) = None;
    }

    fn get(&self) -> Option<Arc<mavlink::Connection<MavMessage>>> {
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
struct MavlinkSender {
    shared: Arc<SharedConn>,
    events: mpsc::SyncSender<Event>,
    stats: Arc<Stats>,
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
fn spawn_sender(shared: Arc<SharedConn>, events: mpsc::SyncSender<Event>, stats: Arc<Stats>) {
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

fn spawn_receiver(
    tx: mpsc::SyncSender<Event>,
    stats: Arc<Stats>,
    shared: Arc<SharedConn>,
    endpoint: String,
) {
    thread::spawn(move || {
        let mut attempt: u32 = 0;
        loop {
            let phase = if attempt == 0 {
                TransportEvent::Connecting
            } else {
                TransportEvent::Reconnecting
            };
            if !forward(&tx, Event::now(TelemetryEvent::Transport(phase)), &stats) {
                return;
            }
            match mavlink::connect::<MavMessage>(&endpoint) {
                Err(e) => {
                    // Report through the same channel as telemetry, then back off and retry
                    let event = Event::now(TelemetryEvent::Transport(TransportEvent::Failed(
                        format!("{e:?}"),
                    )));
                    if !forward(&tx, event, &stats) {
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
                    if !forward(
                        &tx,
                        Event::now(TelemetryEvent::Transport(TransportEvent::Up)),
                        &stats,
                    ) {
                        return;
                    }
                    let mut recv_errors: u32 = 0;
                    loop {
                        match conn.recv() {
                            Ok((header, msg)) => {
                                recv_errors = 0;
                                stats.received.fetch_add(1, Ordering::Relaxed);
                                let Some(kind) = parse(header.system_id, msg) else {
                                    continue;
                                };
                                if !forward(&tx, Event::now(kind), &stats) {
                                    return;
                                }
                            }
                            Err(e) => {
                                // Surface the error in the UI instead of only printing it
                                let event = Event::now(TelemetryEvent::Transport(
                                    TransportEvent::Failed(format!("recv error: {e:?}")),
                                ));
                                if !forward(&tx, event, &stats) {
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

// Screen offset of a point `length` away at a compass heading (0 = north, screen y points down)
fn heading_offset(heading_deg: f32, length: f32) -> egui::Vec2 {
    let (sin, cos) = heading_deg.to_radians().sin_cos();
    egui::vec2(sin * length, -cos * length)
}

fn draw_vehicle(painter: &egui::Painter, center: egui::Pos2, heading_deg: f32) {
    let nose = center + heading_offset(heading_deg, 18.0);
    let left = center + heading_offset(heading_deg - 140.0, 14.0);
    let right = center + heading_offset(heading_deg + 140.0, 14.0);
    painter.add(egui::Shape::convex_polygon(
        vec![nose, right, left],
        egui::Color32::RED,
        egui::Stroke::new(2.0, egui::Color32::WHITE),
    ));
}

#[derive(Default)]
struct Telemetry {
    roll_deg: f32,
    pitch_deg: f32,
    yaw_deg: f32,
    lat: f64,
    lon: f64,
    alt_m: f64,
    // True once at least one valid GPS position fix has been received
    has_fix: bool,
    // Arrival times used to flag stale attitude / position in the UI
    last_attitude: Option<Instant>,
    last_position: Option<Instant>,
}

// Age label for a telemetry field: empty when fresh or never seen
fn stale_marker(last: Option<Instant>, now: Instant) -> &'static str {
    match last {
        Some(t) if now.duration_since(t) > TELEMETRY_STALE => " (stale)",
        _ => "",
    }
}

struct GcsApp {
    rx: mpsc::Receiver<Event>,
    stats: Arc<Stats>,
    telemetry: Telemetry,
    // Arrival time of the last heartbeat, as stamped by the receiver thread
    last_heartbeat: Option<Instant>,
    transport: TransportState,
    // Latest transport error message, kept for display until the link recovers
    transport_error: Option<String>,
    // Latest transmit error, if any
    tx_error: Option<String>,
    tiles: HttpTiles,
    map_memory: MapMemory,
    started: Instant,
    altitude: VecDeque<[f64; 2]>,
    rate_checked: Instant,
    rate_last_total: u64,
    msg_per_sec: f64,
}

impl GcsApp {
    fn new(rx: mpsc::Receiver<Event>, stats: Arc<Stats>, ctx: egui::Context) -> Self {
        Self {
            rx,
            stats,
            telemetry: Telemetry::default(),
            last_heartbeat: None,
            transport: TransportState::Connecting,
            transport_error: None,
            tx_error: None,
            tiles: HttpTiles::new(OpenStreetMap, ctx),
            map_memory: MapMemory::default(),
            started: Instant::now(),
            altitude: VecDeque::new(),
            rate_checked: Instant::now(),
            rate_last_total: 0,
            msg_per_sec: 0.0,
        }
    }

    // Pull everything that arrived since the last frame
    fn drain_events(&mut self) {
        while let Ok(event) = self.rx.try_recv() {
            match event.kind {
                // Use the receiver's arrival timestamp, not the drain time,
                // so a backed-up queue cannot fake a LINK LOST
                TelemetryEvent::Heartbeat => self.last_heartbeat = Some(event.received_at),
                TelemetryEvent::Attitude {
                    roll_deg,
                    pitch_deg,
                    yaw_deg,
                } => {
                    self.telemetry.roll_deg = roll_deg;
                    self.telemetry.pitch_deg = pitch_deg;
                    self.telemetry.yaw_deg = yaw_deg;
                    self.telemetry.last_attitude = Some(event.received_at);
                }
                TelemetryEvent::Position { lat, lon, alt_m } => {
                    if valid_gps(lat, lon) {
                        self.telemetry.lat = lat;
                        self.telemetry.lon = lon;
                        self.telemetry.alt_m = alt_m;
                        self.telemetry.last_position = Some(event.received_at);
                        // Follow the vehicle exactly once, on the first valid fix, so the
                        // user can pan freely afterwards until they press Recenter.
                        if !self.telemetry.has_fix {
                            self.telemetry.has_fix = true;
                            self.map_memory.follow_my_position();
                        }
                        let time = self.started.elapsed().as_secs_f64();
                        push_sample(&mut self.altitude, time, alt_m);
                    }
                }
                TelemetryEvent::Transport(transport) => match transport {
                    TransportEvent::Connecting => self.transport = TransportState::Connecting,
                    TransportEvent::Up => {
                        self.transport = TransportState::Up;
                        self.transport_error = None;
                    }
                    TransportEvent::Reconnecting => self.transport = TransportState::Reconnecting,
                    TransportEvent::Failed(msg) => {
                        self.transport = TransportState::Failed;
                        self.transport_error = Some(msg);
                    }
                },
                TelemetryEvent::TxError(error) => self.tx_error = error,
            }
        }
    }

    // Recompute messages per second about once a second. The check instant
    // advances by the measured elapsed time (not Instant::now) so the 1 s
    // cadence does not drift when the UI frame rate jitters.
    fn update_rate(&mut self) {
        let elapsed = self.rate_checked.elapsed();
        if elapsed >= Duration::from_secs(1) {
            let total = self.stats.received.load(Ordering::Relaxed);
            self.msg_per_sec = (total - self.rate_last_total) as f64 / elapsed.as_secs_f64();
            self.rate_last_total = total;
            self.rate_checked += elapsed;
        }
    }
}

impl eframe::App for GcsApp {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        self.drain_events();
        self.update_rate();

        egui::Panel::left("telemetry")
            .default_size(260.0)
            .show(ui, |ui| {
                ui.heading("Mini GCS");

                match link_state(self.last_heartbeat, &self.transport, Instant::now()) {
                    LinkState::Waiting => {
                        ui.colored_label(egui::Color32::GRAY, "Waiting for vehicle...")
                    }
                    LinkState::Connected => ui.colored_label(egui::Color32::GREEN, "Connected"),
                    LinkState::Lost => ui.colored_label(egui::Color32::RED, "LINK LOST"),
                    LinkState::Reconnecting => {
                        ui.colored_label(egui::Color32::YELLOW, "Reconnecting...")
                    }
                    LinkState::ConnectionError => {
                        ui.colored_label(egui::Color32::RED, "CONNECTION ERROR")
                    }
                };
                if let Some(err) = &self.transport_error {
                    ui.colored_label(egui::Color32::RED, format!("Error: {err}"));
                }
                if let Some(err) = &self.tx_error {
                    ui.colored_label(egui::Color32::RED, format!("TX error: {err}"));
                }
                ui.label(format!("Msgs/s: {:.0}", self.msg_per_sec));
                ui.label(format!(
                    "Dropped: {} (hb {} / att {} / pos {})",
                    self.stats.dropped.load(Ordering::Relaxed),
                    self.stats.dropped_heartbeat.load(Ordering::Relaxed),
                    self.stats.dropped_attitude.load(Ordering::Relaxed),
                    self.stats.dropped_position.load(Ordering::Relaxed),
                ));

                ui.separator();
                let now = Instant::now();
                let att_mark = stale_marker(self.telemetry.last_attitude, now);
                let pos_mark = stale_marker(self.telemetry.last_position, now);
                let t = &self.telemetry;
                ui.label(format!("Roll:  {:.1}°{att_mark}", t.roll_deg));
                ui.label(format!("Pitch: {:.1}°{att_mark}", t.pitch_deg));
                ui.label(format!("Yaw:   {:.1}°{att_mark}", t.yaw_deg));
                ui.separator();
                ui.label(format!("Lat: {:.6}{pos_mark}", t.lat));
                ui.label(format!("Lon: {:.6}{pos_mark}", t.lon));
                ui.label(format!("Alt (AMSL): {:.1} m{pos_mark}", t.alt_m));

                ui.separator();
                ui.label("Altitude AMSL (m), last 60 s");
                let points: Vec<[f64; 2]> = self.altitude.iter().copied().collect();
                Plot::new("altitude")
                    .height(180.0)
                    .x_axis_label("t (s)")
                    .y_axis_label("alt AMSL (m)")
                    .show(ui, |plot| {
                        plot.line(Line::new("altitude", PlotPoints::from(points)));
                    });
            });

        egui::CentralPanel::default().show(ui, |ui| {
            if !self.telemetry.has_fix {
                // No map until a real position arrives: never fall back to (0, 0)
                ui.centered_and_justified(|ui| {
                    ui.colored_label(egui::Color32::GRAY, "Waiting for GPS position fix...");
                });
                return;
            }
            ui.horizontal(|ui| {
                ui.hyperlink_to(
                    "© OpenStreetMap contributors",
                    "https://www.openstreetmap.org/copyright",
                );
                if ui.button("Recenter").clicked() {
                    self.map_memory.follow_my_position();
                }
            });
            let t = &self.telemetry;
            let position = lon_lat(t.lon, t.lat);
            let map = ui.add(Map::new(
                Some(&mut self.tiles),
                &mut self.map_memory,
                position,
            ));
            // Project the real vehicle coordinates onto the map viewport so the
            // marker stays at its geographical location even when the map is panned.
            let projector = walkers::Projector::new(map.rect, &self.map_memory, position);
            let screen_pos = projector.project(position);
            draw_vehicle(
                &ui.painter_at(map.rect),
                egui::Pos2::new(screen_pos.x, screen_pos.y),
                t.yaw_deg,
            );
        });

        // About 30 FPS: redraw every 33 ms
        ui.ctx().request_repaint_after(Duration::from_millis(33));
    }
}

// MAVLink endpoint from the first CLI argument, or the usual listen-any address
fn endpoint_from_args(args: impl IntoIterator<Item = String>) -> String {
    args.into_iter()
        .nth(1)
        .filter(|a| !a.is_empty() && !a.starts_with('-'))
        .unwrap_or_else(|| "udpin:0.0.0.0:14550".to_string())
}

fn main() -> eframe::Result<()> {
    let (tx, rx) = mpsc::sync_channel(CHANNEL_CAPACITY);
    let stats = Arc::new(Stats::default());
    let shared = Arc::new(SharedConn::default());
    let endpoint = endpoint_from_args(std::env::args());
    spawn_receiver(
        tx.clone(),
        Arc::clone(&stats),
        Arc::clone(&shared),
        endpoint,
    );
    spawn_sender(shared, tx, Arc::clone(&stats));

    eframe::run_native(
        "Mini GCS",
        eframe::NativeOptions::default(),
        Box::new(move |cc| Ok(Box::new(GcsApp::new(rx, stats, cc.egui_ctx.clone())))),
    )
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
    fn per_kind_drop_counters_track_each_event_type() {
        let (tx, _rx) = mpsc::sync_channel(1);
        let stats = Stats::default();
        assert!(forward(&tx, Event::now(TelemetryEvent::Heartbeat), &stats));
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
                alt_m: 3.0
            }),
            &stats
        ));
        assert_eq!(stats.dropped.load(Ordering::Relaxed), 2);
        assert_eq!(stats.dropped_attitude.load(Ordering::Relaxed), 1);
        assert_eq!(stats.dropped_position.load(Ordering::Relaxed), 1);
        assert_eq!(stats.dropped_heartbeat.load(Ordering::Relaxed), 0);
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
    fn heading_points_the_right_way_on_screen() {
        let north = heading_offset(0.0, 10.0);
        assert!(north.x.abs() < 0.001 && (north.y + 10.0).abs() < 0.001);
        let east = heading_offset(90.0, 10.0);
        assert!((east.x - 10.0).abs() < 0.001 && east.y.abs() < 0.001);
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

    #[test]
    fn full_channel_drops_instead_of_blocking() {
        let (tx, _rx) = mpsc::sync_channel(1);
        let stats = Stats::default();
        assert!(forward(&tx, Event::now(TelemetryEvent::Heartbeat), &stats));
        // The channel holds one event and nobody reads it, so this one must be dropped
        assert!(forward(&tx, Event::now(TelemetryEvent::Heartbeat), &stats));
        assert_eq!(stats.dropped.load(Ordering::Relaxed), 1);
    }

    #[test]
    fn closed_channel_stops_the_receiver() {
        let (tx, rx) = mpsc::sync_channel(1);
        drop(rx);
        assert!(!forward(
            &tx,
            Event::now(TelemetryEvent::Heartbeat),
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

    // End-to-end loopback: a fake vehicle (as a stand-in for PX4 SITL) must
    // receive our GCS heartbeat, and its heartbeat must reach the UI channel.
    #[test]
    fn gcs_heartbeat_round_trip_with_peer() {
        use std::io::Cursor;
        use std::net::UdpSocket;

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
        let endpoint = format!("udpout:127.0.0.1:{port}");
        spawn_receiver(
            tx.clone(),
            Arc::clone(&stats),
            Arc::clone(&shared),
            endpoint,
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
                    if event.kind == TelemetryEvent::Heartbeat {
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

    // --- PX4 SITL integration (ignored; needs docker container `px4-sitl`) ---
    //
    // Run with:
    //   docker run -d --network host --name px4-sitl px4io/px4-sitl:latest
    //   cargo test px4_sitl -- --ignored --nocapture
    //
    // PX4's GCS mavlink link binds UDP 18570 with no fixed peer: it streams to
    // whoever last sent it valid frames. `vehicle_status.gcs_connection_lost`
    // goes false once it accepts our GCS heartbeats; `telemetry_status` rx
    // counters on instance 0 track received frames on that link.

    fn docker(args: &[&str]) -> std::process::Output {
        std::process::Command::new("docker")
            .args(args)
            .output()
            .expect("docker CLI must be available")
    }

    fn container_running(name: &str) -> bool {
        let out = docker(&[
            "ps",
            "--filter",
            &format!("name={name}"),
            "--format",
            "{{.Names}}",
        ]);
        String::from_utf8_lossy(&out.stdout)
            .lines()
            .any(|l| l.trim() == name)
    }

    fn px4_gcs_link_healthy() -> bool {
        // gcs_connection_lost on vehicle_status flips false when PX4 accepts our heartbeat
        let out = docker(&[
            "exec",
            "px4-sitl",
            "sh",
            "-c",
            "timeout 2 /opt/px4/bin/px4-listener vehicle_status 2>/dev/null",
        ]);
        let text = String::from_utf8_lossy(&out.stdout);
        text.contains("gcs_connection_lost: False")
    }

    fn px4_gcs_rx_count() -> u64 {
        // Instance 0 is the first mavlink start = GCS link on 18570
        let out = docker(&[
            "exec",
            "px4-sitl",
            "sh",
            "-c",
            "timeout 2 /opt/px4/bin/px4-listener telemetry_status 2>/dev/null",
        ]);
        let text = String::from_utf8_lossy(&out.stdout);
        let inst0 = text.split("Instance 1:").next().unwrap_or("");
        inst0
            .lines()
            .find(|l| l.contains("rx_message_count:"))
            .and_then(|l| l.split(':').nth(1))
            .and_then(|v| v.trim().parse().ok())
            .unwrap_or(0)
    }

    fn wait_for_event(
        rx: &mpsc::Receiver<Event>,
        timeout: Duration,
        pred: impl Fn(&TelemetryEvent) -> bool,
    ) -> bool {
        let deadline = Instant::now() + timeout;
        while Instant::now() < deadline {
            match rx.recv_timeout(Duration::from_millis(200)) {
                Ok(ev) if pred(&ev.kind) => return true,
                Ok(_) => {}
                Err(mpsc::RecvTimeoutError::Timeout) => {}
                Err(mpsc::RecvTimeoutError::Disconnected) => return false,
            }
        }
        false
    }

    fn wait_for_healthy_link(rx: &mpsc::Receiver<Event>, timeout: Duration) -> bool {
        // Drain events while polling PX4's own view of the GCS link
        let deadline = Instant::now() + timeout;
        while Instant::now() < deadline {
            while rx.try_recv().is_ok() {}
            if px4_gcs_link_healthy() {
                return true;
            }
            thread::sleep(Duration::from_millis(300));
        }
        false
    }

    #[test]
    #[ignore = "requires running docker container px4-sitl (--network host)"]
    fn px4_sitl_round_trip_and_recovery() {
        assert!(
            container_running("px4-sitl"),
            "start PX4 first: docker run -d --network host --name px4-sitl px4io/px4-sitl:latest"
        );

        let (tx, rx) = mpsc::sync_channel(CHANNEL_CAPACITY);
        let stats = Arc::new(Stats::default());
        let shared = Arc::new(SharedConn::default());
        let rx_before = px4_gcs_rx_count();

        spawn_receiver(
            tx.clone(),
            Arc::clone(&stats),
            Arc::clone(&shared),
            "udpout:127.0.0.1:18570".to_string(),
        );
        spawn_sender(shared, tx, Arc::clone(&stats));

        // 1) PX4 heartbeats must reach the GCS event channel
        assert!(
            wait_for_event(&rx, Duration::from_secs(15), |e| {
                matches!(e, TelemetryEvent::Heartbeat)
            }),
            "no heartbeat from PX4 SITL"
        );

        // 2) PX4 must receive our GCS heartbeats (rx counter delta + flag)
        assert!(
            wait_for_healthy_link(&rx, Duration::from_secs(15)),
            "PX4 never marked the GCS link healthy (gcs_connection_lost stayed true)"
        );
        let rx_after = px4_gcs_rx_count();
        assert!(
            rx_after > rx_before,
            "PX4 GCS link rx_message_count did not increase ({rx_before} -> {rx_after})"
        );

        // 3) Vehicle position/attitude streams (configured at 50 Hz on this link)
        assert!(
            wait_for_event(&rx, Duration::from_secs(10), |e| {
                matches!(e, TelemetryEvent::Position { .. })
            }),
            "no GLOBAL_POSITION_INT from PX4"
        );

        // 4) Stop PX4: link must leave Connected (Lost via heartbeat age, or
        //    transport failure if the connected UDP socket errors)
        let stop = docker(&["stop", "px4-sitl"]);
        assert!(stop.status.success(), "docker stop failed: {stop:?}");

        let mut saw_not_connected = false;
        let mut last_hb: Option<Instant> = None;
        let mut transport = TransportState::Up;
        let deadline = Instant::now() + Duration::from_secs(8);
        while Instant::now() < deadline {
            while let Ok(ev) = rx.try_recv() {
                match ev.kind {
                    TelemetryEvent::Heartbeat => last_hb = Some(ev.received_at),
                    TelemetryEvent::Transport(TransportEvent::Connecting) => {
                        transport = TransportState::Connecting
                    }
                    TelemetryEvent::Transport(TransportEvent::Up) => transport = TransportState::Up,
                    TelemetryEvent::Transport(TransportEvent::Reconnecting) => {
                        transport = TransportState::Reconnecting
                    }
                    TelemetryEvent::Transport(TransportEvent::Failed(_)) => {
                        transport = TransportState::Failed
                    }
                    _ => {}
                }
            }
            if link_state(last_hb, &transport, Instant::now()) != LinkState::Connected {
                saw_not_connected = true;
                break;
            }
            thread::sleep(Duration::from_millis(100));
        }
        assert!(
            saw_not_connected,
            "link stayed Connected after PX4 was stopped"
        );

        // 5) Start PX4 again: heartbeats and a healthy GCS link must return
        let start = docker(&["start", "px4-sitl"]);
        assert!(start.status.success(), "docker start failed: {start:?}");

        assert!(
            wait_for_event(&rx, Duration::from_secs(30), |e| {
                matches!(e, TelemetryEvent::Heartbeat)
            }),
            "no heartbeat after PX4 restart"
        );
        assert!(
            wait_for_healthy_link(&rx, Duration::from_secs(20)),
            "PX4 did not accept our GCS heartbeats after restart"
        );
    }
}
