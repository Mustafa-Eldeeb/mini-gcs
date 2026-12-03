use eframe::egui;
use mavlink::dialects::common::MavMessage;
use mavlink::MavConnection;
use std::sync::mpsc;
use std::thread;
use std::time::{Duration, Instant};

const LINK_TIMEOUT: Duration = Duration::from_secs(2);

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
        let conn = mavlink::connect::<MavMessage>("udpin:0.0.0.0:14550")
            .expect("connection failed");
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
}

impl GcsApp {
    fn new(rx: mpsc::Receiver<TelemetryEvent>) -> Self {
        Self {
            rx,
            telemetry: Telemetry::default(),
            last_heartbeat: None,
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
                }
            }
        }
    }
}

impl eframe::App for GcsApp {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        self.drain_events();

        egui::CentralPanel::default().show_inside(ui, |ui| {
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
        Box::new(move |_cc| Ok(Box::new(GcsApp::new(rx)))),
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
}