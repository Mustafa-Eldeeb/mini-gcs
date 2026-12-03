use eframe::egui;
use mavlink::dialects::common::MavMessage;
use mavlink::MavConnection;
use std::sync::mpsc;
use std::thread;

#[derive(Debug, Clone)]
enum TelemetryEvent {
    Heartbeat,
    Attitude { roll_deg: f32, pitch_deg: f32, yaw_deg: f32 },
    Position { lat: f64, lon: f64, alt_m: f64 },
}

fn spawn_receiver(tx: mpsc::Sender<TelemetryEvent>) {
    thread::spawn(move || {
        let conn = mavlink::connect::<MavMessage>("udpin:0.0.0.0:14550")
            .expect("connection failed");
        loop {
            match conn.recv() {
                Ok((_header, msg)) => {
                    let event = match msg {
                        MavMessage::HEARTBEAT(_) => TelemetryEvent::Heartbeat,
                        MavMessage::ATTITUDE(a) => TelemetryEvent::Attitude {
                            roll_deg: a.roll.to_degrees(),
                            pitch_deg: a.pitch.to_degrees(),
                            yaw_deg: a.yaw.to_degrees(),
                        },
                        MavMessage::GLOBAL_POSITION_INT(p) => TelemetryEvent::Position {
                            lat: p.lat as f64 / 1e7,
                            lon: p.lon as f64 / 1e7,
                            alt_m: p.alt as f64 / 1000.0,
                        },
                        _ => continue,
                    };
                    if tx.send(event).is_err() {
                        break;
                    }
                }
                Err(e) => eprintln!("recv error: {e:?}"),
            }
        }
    });
}

struct GcsApp;

impl eframe::App for GcsApp {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        ui.heading("Mini GCS");
    }
}

fn main() -> eframe::Result<()> {
    let (tx, _rx) = mpsc::channel();
    spawn_receiver(tx);

    eframe::run_native(
        "Mini GCS",
        eframe::NativeOptions::default(),
        Box::new(|_cc| Ok(Box::new(GcsApp))),
    )
}