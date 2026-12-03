use eframe::egui;
use egui_plot::{Line, Plot, PlotPoints};
use mavlink::MavConnection;
use mavlink::dialects::common::MavMessage;
use std::collections::VecDeque;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, mpsc};
use std::thread;
use std::time::{Duration, Instant};
use walkers::{HttpTiles, Map, MapMemory, lon_lat, sources::OpenStreetMap};

const LINK_TIMEOUT: Duration = Duration::from_secs(2);
const HISTORY_SECS: f64 = 60.0;
// How many events may wait between the receiver thread and the UI before we start dropping
const CHANNEL_CAPACITY: usize = 256;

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
}

fn parse(msg: MavMessage) -> Option<TelemetryEvent> {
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
// dropped and counted. Returns false when the UI side is gone and the thread should stop.
fn forward(tx: &mpsc::SyncSender<Event>, event: Event, stats: &Stats) -> bool {
    match tx.try_send(event) {
        Ok(()) => true,
        Err(mpsc::TrySendError::Full(_)) => {
            stats.dropped.fetch_add(1, Ordering::Relaxed);
            true
        }
        Err(mpsc::TrySendError::Disconnected(_)) => false,
    }
}

fn spawn_receiver(tx: mpsc::SyncSender<Event>, stats: Arc<Stats>) {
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
            match mavlink::connect::<MavMessage>("udpin:0.0.0.0:14550") {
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
                            Ok((_header, msg)) => {
                                recv_errors = 0;
                                stats.received.fetch_add(1, Ordering::Relaxed);
                                let Some(kind) = parse(msg) else { continue };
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
                }
                TelemetryEvent::Position { lat, lon, alt_m } => {
                    if valid_gps(lat, lon) {
                        self.telemetry.lat = lat;
                        self.telemetry.lon = lon;
                        self.telemetry.alt_m = alt_m;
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
            }
        }
    }

    // Recompute messages per second about once a second
    fn update_rate(&mut self) {
        let elapsed = self.rate_checked.elapsed();
        if elapsed >= Duration::from_secs(1) {
            let total = self.stats.received.load(Ordering::Relaxed);
            self.msg_per_sec = (total - self.rate_last_total) as f64 / elapsed.as_secs_f64();
            self.rate_last_total = total;
            self.rate_checked = Instant::now();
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
                ui.label(format!("Msgs/s: {:.0}", self.msg_per_sec));
                ui.label(format!(
                    "Dropped: {}",
                    self.stats.dropped.load(Ordering::Relaxed)
                ));

                ui.separator();
                let t = &self.telemetry;
                ui.label(format!("Roll:  {:.1}°", t.roll_deg));
                ui.label(format!("Pitch: {:.1}°", t.pitch_deg));
                ui.label(format!("Yaw:   {:.1}°", t.yaw_deg));
                ui.separator();
                ui.label(format!("Lat: {:.6}", t.lat));
                ui.label(format!("Lon: {:.6}", t.lon));
                ui.label(format!("Alt (AMSL): {:.1} m", t.alt_m));

                ui.separator();
                ui.label("Altitude AMSL (m), last 60 s");
                let points: Vec<[f64; 2]> = self.altitude.iter().copied().collect();
                Plot::new("altitude").height(180.0).show(ui, |plot| {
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

fn main() -> eframe::Result<()> {
    let (tx, rx) = mpsc::sync_channel(CHANNEL_CAPACITY);
    let stats = Arc::new(Stats::default());
    spawn_receiver(tx, Arc::clone(&stats));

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
        let Some(TelemetryEvent::Attitude { roll_deg, .. }) = parse(msg) else {
            panic!("expected attitude");
        };
        assert!((roll_deg - 180.0).abs() < 0.001);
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
}
