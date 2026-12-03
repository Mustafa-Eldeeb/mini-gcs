use eframe::egui;
use egui_plot::{Line, Plot, PlotPoints};
use mavlink::MavConnection;
use mavlink::dialects::common::MavMessage;
use std::collections::VecDeque;
use std::sync::mpsc;
use std::thread;
use std::time::{Duration, Instant};
use walkers::{HttpTiles, Map, MapMemory, lon_lat, sources::OpenStreetMap};

const LINK_TIMEOUT: Duration = Duration::from_secs(2);
const HISTORY_SECS: f64 = 60.0;

// Adds a [time, value] sample and drops samples older than the history window
fn push_sample(history: &mut VecDeque<[f64; 2]>, time: f64, value: f64) {
    history.push_back([time, value]);
    while history.front().is_some_and(|p| time - p[0] > HISTORY_SECS) {
        history.pop_front();
    }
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
}

fn link_state(last_heartbeat: Option<Instant>, now: Instant) -> LinkState {
    match last_heartbeat {
        None => LinkState::Waiting,
        Some(t) if now.duration_since(t) <= LINK_TIMEOUT => LinkState::Connected,
        Some(_) => LinkState::Lost,
    }
}

fn spawn_receiver(tx: mpsc::Sender<TelemetryEvent>) {
    thread::spawn(move || {
        let conn =
            mavlink::connect::<MavMessage>("udpin:0.0.0.0:14550").expect("connection failed");
        loop {
            match conn.recv() {
                Ok((_header, msg)) => {
                    let Some(event) = parse(msg) else { continue };
                    if tx.send(event).is_err() {
                        break;
                    }
                }
                Err(e) => {
                    eprintln!("recv error: {e:?}");
                    thread::sleep(Duration::from_millis(100));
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
}

struct GcsApp {
    rx: mpsc::Receiver<TelemetryEvent>,
    telemetry: Telemetry,
    last_heartbeat: Option<Instant>,
    tiles: HttpTiles,
    map_memory: MapMemory,
    started: Instant,
    altitude: VecDeque<[f64; 2]>,
}

impl GcsApp {
    fn new(rx: mpsc::Receiver<TelemetryEvent>, ctx: egui::Context) -> Self {
        Self {
            rx,
            telemetry: Telemetry::default(),
            last_heartbeat: None,
            tiles: HttpTiles::new(OpenStreetMap, ctx),
            map_memory: MapMemory::default(),
            started: Instant::now(),
            altitude: VecDeque::new(),
        }
    }

    // Pull everything that arrived since the last frame
    fn drain_events(&mut self) {
        while let Ok(event) = self.rx.try_recv() {
            match event {
                TelemetryEvent::Heartbeat => self.last_heartbeat = Some(Instant::now()),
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
                    self.telemetry.lat = lat;
                    self.telemetry.lon = lon;
                    self.telemetry.alt_m = alt_m;
                    let time = self.started.elapsed().as_secs_f64();
                    push_sample(&mut self.altitude, time, alt_m);
                }
            }
        }
    }
}

impl eframe::App for GcsApp {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        self.drain_events();

        egui::Panel::left("telemetry")
            .default_size(260.0)
            .show(ui, |ui| {
                ui.heading("Mini GCS");

                match link_state(self.last_heartbeat, Instant::now()) {
                    LinkState::Waiting => {
                        ui.colored_label(egui::Color32::GRAY, "Waiting for vehicle...")
                    }
                    LinkState::Connected => ui.colored_label(egui::Color32::GREEN, "Connected"),
                    LinkState::Lost => ui.colored_label(egui::Color32::RED, "LINK LOST"),
                };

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
            ui.hyperlink_to(
                "© OpenStreetMap contributors",
                "https://www.openstreetmap.org/copyright",
            );
            let t = &self.telemetry;
            let position = lon_lat(t.lon, t.lat);
            // Keep the vehicle centred, so its arrow is always at the middle of the map
            self.map_memory.follow_my_position();
            let map = ui.add(Map::new(
                Some(&mut self.tiles),
                &mut self.map_memory,
                position,
            ));
            if self.last_heartbeat.is_some() {
                draw_vehicle(&ui.painter_at(map.rect), map.rect.center(), t.yaw_deg);
            }
        });

        // About 30 FPS: redraw every 33 ms
        ui.ctx().request_repaint_after(Duration::from_millis(33));
    }
}

fn main() -> eframe::Result<()> {
    let (tx, rx) = mpsc::channel();
    spawn_receiver(tx);

    eframe::run_native(
        "Mini GCS",
        eframe::NativeOptions::default(),
        Box::new(move |cc| Ok(Box::new(GcsApp::new(rx, cc.egui_ctx.clone())))),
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
        assert_eq!(link_state(None, start), LinkState::Waiting);
        assert_eq!(
            link_state(Some(start), start + LINK_TIMEOUT),
            LinkState::Connected
        );
        assert_eq!(
            link_state(Some(start), start + Duration::from_secs(3)),
            LinkState::Lost
        );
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
}