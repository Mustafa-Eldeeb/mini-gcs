use crate::mavlink::{
    ArmResult, SharedConn, ack_timed_out, arm_disarm_message, arm_result_from_ack, send_message,
};
use crate::telemetry::{
    Event, LinkState, Stats, Telemetry, TelemetryEvent, TransportEvent, TransportState, VehicleId,
    armed_from_base_mode, battery_remaining_pct, battery_voltage_v, flight_mode_from_custom_mode,
    flight_mode_label, link_state, push_breadcrumb, push_sample, stale_marker, valid_gps,
};
use eframe::egui;
use egui_plot::{Line, Plot, PlotPoints};
use std::collections::VecDeque;
use std::sync::Arc;
use std::sync::atomic::Ordering;
use std::sync::mpsc;
use std::time::{Duration, Instant};
use walkers::{HttpTiles, Map, MapMemory, lon_lat, sources::OpenStreetMap};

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

// Draws the breadcrumb trail as a polyline using the same geographic projector
// as the vehicle marker so the path stays glued to the map under pan/zoom.
fn draw_breadcrumb(
    painter: &egui::Painter,
    projector: &walkers::Projector,
    trail: &VecDeque<[f64; 2]>,
) {
    if trail.len() < 2 {
        return;
    }
    let points: Vec<egui::Pos2> = trail
        .iter()
        .map(|p| {
            // trail stores [lat, lon]; lon_lat takes (lon, lat)
            let v = projector.project(lon_lat(p[1], p[0]));
            egui::Pos2::new(v.x, v.y)
        })
        .collect();
    painter.add(egui::Shape::line(
        points,
        egui::Stroke::new(2.0, egui::Color32::from_rgb(30, 144, 255)),
    ));
}

// Arm/disarm UI flow: idle → confirmation dialog → waiting for ACK → result
#[derive(Debug, Clone, Copy, PartialEq)]
enum ArmPhase {
    Idle,
    // true = arm, false = disarm; dialog is open
    Confirm(bool),
    // Command sent, waiting for COMMAND_ACK
    Waiting { arm: bool, sent_at: Instant },
    // Terminal display until the user starts something new
    Result { arm: bool, result: ArmResult },
}

pub struct GcsApp {
    rx: mpsc::Receiver<Event>,
    stats: Arc<Stats>,
    telemetry: Telemetry,
    // Arrival time of the last heartbeat, as stamped by the receiver thread
    last_heartbeat: Option<Instant>,
    // Raw HEARTBEAT.base_mode from the last heartbeat (None = never seen / legacy log)
    last_base_mode: Option<u8>,
    // Raw HEARTBEAT.custom_mode from the last heartbeat (PX4 flight mode)
    last_custom_mode: Option<u32>,
    transport: TransportState,
    // Latest transport error message, kept for display until the link recovers
    transport_error: Option<String>,
    // Latest transmit error, if any
    tx_error: Option<String>,
    tiles: HttpTiles,
    map_memory: MapMemory,
    started: Instant,
    altitude: VecDeque<[f64; 2]>,
    // Map trail of recent fixes [lat, lon], sampled by distance
    breadcrumb: VecDeque<[f64; 2]>,
    rate_checked: Instant,
    rate_last_total: u64,
    msg_per_sec: f64,
    // True when events come from --replay instead of a live MAVLink link
    replay: bool,
    // Live link shared with the receiver for sending commands from the UI
    shared: Arc<SharedConn>,
    // Vehicle system id learned from heartbeats (command target)
    vehicle: Arc<VehicleId>,
    arm_phase: ArmPhase,
}

impl GcsApp {
    pub fn new(
        rx: mpsc::Receiver<Event>,
        stats: Arc<Stats>,
        ctx: egui::Context,
        replay: bool,
        shared: Arc<SharedConn>,
        vehicle: Arc<VehicleId>,
    ) -> Self {
        Self {
            rx,
            stats,
            telemetry: Telemetry::default(),
            last_heartbeat: None,
            last_base_mode: None,
            last_custom_mode: None,
            transport: TransportState::Connecting,
            transport_error: None,
            tx_error: None,
            tiles: HttpTiles::new(OpenStreetMap, ctx),
            map_memory: MapMemory::default(),
            started: Instant::now(),
            altitude: VecDeque::new(),
            breadcrumb: VecDeque::new(),
            rate_checked: Instant::now(),
            rate_last_total: 0,
            msg_per_sec: 0.0,
            replay,
            shared,
            vehicle,
            arm_phase: ArmPhase::Idle,
        }
    }

    // Pull everything that arrived since the last frame
    fn drain_events(&mut self) {
        while let Ok(event) = self.rx.try_recv() {
            match event.kind {
                // Use the receiver's arrival timestamp, not the drain time,
                // so a backed-up queue cannot fake a LINK LOST
                TelemetryEvent::Heartbeat {
                    base_mode,
                    custom_mode,
                } => {
                    self.last_heartbeat = Some(event.received_at);
                    self.last_base_mode = base_mode;
                    self.last_custom_mode = custom_mode;
                }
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
                TelemetryEvent::Position {
                    lat,
                    lon,
                    alt_m,
                    vx_mps,
                    vy_mps,
                    vz_mps,
                } => {
                    if valid_gps(lat, lon) {
                        self.telemetry.lat = lat;
                        self.telemetry.lon = lon;
                        self.telemetry.alt_m = alt_m;
                        self.telemetry.vx_mps = vx_mps;
                        self.telemetry.vy_mps = vy_mps;
                        self.telemetry.vz_mps = vz_mps;
                        self.telemetry.last_position = Some(event.received_at);
                        // Follow the vehicle exactly once, on the first valid fix, so the
                        // user can pan freely afterwards until they press Recenter.
                        if !self.telemetry.has_fix {
                            self.telemetry.has_fix = true;
                            self.map_memory.follow_my_position();
                        }
                        let time = self.started.elapsed().as_secs_f64();
                        push_sample(&mut self.altitude, time, alt_m);
                        push_breadcrumb(&mut self.breadcrumb, lat, lon);
                    }
                }
                TelemetryEvent::Battery {
                    voltage_mv,
                    remaining_pct,
                    current_ca,
                } => {
                    self.telemetry.battery_voltage_mv = Some(voltage_mv);
                    self.telemetry.battery_remaining_pct = Some(remaining_pct);
                    self.telemetry.battery_current_ca = Some(current_ca);
                    self.telemetry.last_battery = Some(event.received_at);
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
                TelemetryEvent::CommandAck { command, result } => {
                    if let Some(arm_result) = arm_result_from_ack(command, result)
                        && let ArmPhase::Waiting { arm, .. } = self.arm_phase
                    {
                        self.arm_phase = ArmPhase::Result {
                            arm,
                            result: arm_result,
                        };
                    }
                }
            }
        }
    }

    // Send ARM/DISARM once the confirmation dialog accepts
    fn send_arm_command(&mut self, arm: bool) {
        let Some(sysid) = self.vehicle.load() else {
            self.arm_phase = ArmPhase::Result {
                arm,
                result: ArmResult::Failed,
            };
            return;
        };
        let target = u8::try_from(sysid).unwrap_or(u8::MAX);
        let msg = arm_disarm_message(arm, target);
        match send_message(&self.shared, &msg) {
            Ok(()) => {
                self.arm_phase = ArmPhase::Waiting {
                    arm,
                    sent_at: Instant::now(),
                };
            }
            Err(e) => {
                self.tx_error = Some(format!("command send: {e}"));
                self.arm_phase = ArmPhase::Result {
                    arm,
                    result: ArmResult::Failed,
                };
            }
        }
    }

    // Promote Waiting → TimedOut when no ACK arrived in time
    fn check_arm_timeout(&mut self) {
        if let ArmPhase::Waiting { arm, sent_at } = self.arm_phase
            && ack_timed_out(sent_at, Instant::now())
        {
            self.arm_phase = ArmPhase::Result {
                arm,
                result: ArmResult::TimedOut,
            };
        }
    }

    // Confirmation dialog + result line (called from the left panel)
    fn show_arm_ui(&mut self, ui: &mut egui::Ui, link: LinkState) {
        self.check_arm_timeout();

        let can_command = link == LinkState::Connected && !self.replay;
        ui.horizontal(|ui| {
            ui.add_enabled_ui(can_command, |ui| {
                if ui.button("Arm").clicked() {
                    self.arm_phase = ArmPhase::Confirm(true);
                }
                if ui.button("Disarm").clicked() {
                    self.arm_phase = ArmPhase::Confirm(false);
                }
            });
        });
        if !can_command && self.replay {
            ui.label("Commands disabled in replay");
        }

        // Result / progress line
        match self.arm_phase {
            ArmPhase::Waiting { arm, .. } => {
                ui.colored_label(
                    egui::Color32::YELLOW,
                    format!("Waiting for {} ACK…", if arm { "ARM" } else { "DISARM" }),
                );
            }
            ArmPhase::Result { arm, result } => {
                let what = if arm { "Arm" } else { "Disarm" };
                let (color, text) = match result {
                    ArmResult::Accepted => (egui::Color32::GREEN, format!("{what}: accepted")),
                    ArmResult::Denied => (egui::Color32::RED, format!("{what}: denied")),
                    ArmResult::Failed => (egui::Color32::RED, format!("{what}: failed")),
                    ArmResult::TimedOut => (egui::Color32::YELLOW, format!("{what}: timeout")),
                };
                ui.colored_label(color, text);
            }
            _ => {}
        }

        // Modal-style confirmation (egui Window on the shared context)
        if let ArmPhase::Confirm(arm) = self.arm_phase {
            let mut open = true;
            let mut confirmed = false;
            let title = if arm {
                "Arm vehicle?"
            } else {
                "Disarm vehicle?"
            };
            let response = egui::Window::new(title)
                .collapsible(false)
                .resizable(false)
                .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
                .show(ui.ctx(), |ui| {
                    ui.label(if arm {
                        "Send MAV_CMD_COMPONENT_ARM_DISARM (arm)?"
                    } else {
                        "Send MAV_CMD_COMPONENT_ARM_DISARM (disarm)?"
                    });
                    ui.horizontal(|ui| {
                        if ui.button("Cancel").clicked() {
                            confirmed = false;
                            open = false;
                        }
                        if ui.button("Confirm").clicked() {
                            confirmed = true;
                            open = false;
                        }
                    });
                });
            // Window closed with the X (or Esc): treat as cancel
            if let Some(inner) = response
                && inner.response.clicked()
            {
                open = false;
            }
            if confirmed {
                self.send_arm_command(arm);
            } else if !open {
                self.arm_phase = ArmPhase::Idle;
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
                if self.replay {
                    ui.colored_label(egui::Color32::YELLOW, "REPLAY MODE");
                }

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
                let link = link_state(self.last_heartbeat, &self.transport, Instant::now());
                // Armed state at the top of the panel: UNKNOWN unless the link is
                // Connected and a heartbeat carried base_mode (PX4: 29 / 157).
                match (link, self.last_base_mode) {
                    (LinkState::Connected, Some(bm)) if armed_from_base_mode(bm) => {
                        ui.colored_label(
                            egui::Color32::from_rgb(255, 140, 0),
                            format!("ARMED (base_mode={bm})"),
                        );
                    }
                    (LinkState::Connected, Some(bm)) => {
                        ui.colored_label(egui::Color32::GRAY, format!("DISARMED (base_mode={bm})"));
                    }
                    (LinkState::Connected, None) => {
                        ui.colored_label(egui::Color32::GRAY, "UNKNOWN");
                    }
                    _ => {
                        ui.colored_label(egui::Color32::GRAY, "UNKNOWN");
                    }
                }
                // Flight mode from HEARTBEAT.custom_mode (PX4 main/sub bits)
                match (link, self.last_custom_mode) {
                    (LinkState::Connected, Some(cm)) => {
                        let mode = flight_mode_from_custom_mode(cm);
                        ui.label(format!("Mode: {}", flight_mode_label(&mode)));
                    }
                    (LinkState::Connected, None) => {
                        ui.label("Mode: UNKNOWN");
                    }
                    _ => {
                        ui.label("Mode: UNKNOWN");
                    }
                }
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
                self.show_arm_ui(ui, link);

                ui.separator();
                let now = Instant::now();
                let att_mark = stale_marker(self.telemetry.last_attitude, now);
                let pos_mark = stale_marker(self.telemetry.last_position, now);
                let bat_mark = stale_marker(self.telemetry.last_battery, now);
                let t = &self.telemetry;
                ui.label(format!("Roll:  {:.1}°{att_mark}", t.roll_deg));
                ui.label(format!("Pitch: {:.1}°{att_mark}", t.pitch_deg));
                ui.label(format!("Yaw:   {:.1}°{att_mark}", t.yaw_deg));
                ui.separator();
                ui.label(format!("Lat: {:.6}{pos_mark}", t.lat));
                ui.label(format!("Lon: {:.6}{pos_mark}", t.lon));
                ui.label(format!("Alt (AMSL): {:.1} m{pos_mark}", t.alt_m));
                // Ground speeds from GLOBAL_POSITION_INT (m/s, N/E/D)
                match (t.vx_mps, t.vy_mps, t.vz_mps) {
                    (Some(vx), Some(vy), Some(vz)) => {
                        let gs = (vx * vx + vy * vy).sqrt();
                        ui.label(format!("Speed: gs {:.2} m/s  vz {vz:+.2}{pos_mark}", gs));
                        ui.label(format!("  Vn {vx:+.2}  Ve {vy:+.2} m/s"));
                    }
                    _ => {
                        ui.colored_label(egui::Color32::GRAY, "Speed: UNKNOWN");
                    }
                }
                // Battery from SYS_STATUS (observed PX4: 16200 mV / 100 %)
                match (
                    t.battery_voltage_mv.and_then(battery_voltage_v),
                    t.battery_remaining_pct.and_then(battery_remaining_pct),
                ) {
                    (Some(v), Some(p)) => {
                        ui.label(format!("Batt: {v:.1} V ({p}%){bat_mark}"));
                    }
                    (Some(v), None) => {
                        ui.label(format!("Batt: {v:.1} V (UNKNOWN%){bat_mark}"));
                    }
                    (None, Some(p)) => {
                        ui.label(format!("Batt: UNKNOWN V ({p}%){bat_mark}"));
                    }
                    (None, None) => {
                        if t.last_battery.is_some() {
                            ui.colored_label(
                                egui::Color32::GRAY,
                                format!("Batt: UNKNOWN (raw sentinels){bat_mark}"),
                            );
                        } else {
                            ui.colored_label(egui::Color32::GRAY, "Batt: UNKNOWN");
                        }
                    }
                }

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
            let painter = ui.painter_at(map.rect);
            draw_breadcrumb(&painter, &projector, &self.breadcrumb);
            draw_vehicle(
                &painter,
                egui::Pos2::new(screen_pos.x, screen_pos.y),
                t.yaw_deg,
            );
        });

        // About 30 FPS: redraw every 33 ms
        ui.ctx().request_repaint_after(Duration::from_millis(33));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn heading_points_the_right_way_on_screen() {
        let north = heading_offset(0.0, 10.0);
        assert!(north.x.abs() < 0.001 && (north.y + 10.0).abs() < 0.001);
        let east = heading_offset(90.0, 10.0);
        assert!((east.x - 10.0).abs() < 0.001 && east.y.abs() < 0.001);
    }

    #[test]
    fn armed_label_unknown_when_link_not_connected() {
        // Pure display rule: only Connected + known base_mode yields ARMED/DISARMED
        let now = Instant::now();
        let up = TransportState::Up;
        // No heartbeat → Waiting → UNKNOWN regardless of a remembered base_mode
        let link = link_state(None, &up, now);
        assert_ne!(link, LinkState::Connected);
        // Stale heartbeat → Lost → UNKNOWN
        let lost = link_state(Some(now - Duration::from_secs(5)), &up, now);
        assert_eq!(lost, LinkState::Lost);
    }

    #[test]
    fn armed_label_from_observed_px4_base_modes() {
        // Observed live: disarmed=29, armed=157
        assert!(!armed_from_base_mode(29));
        assert!(armed_from_base_mode(157));
    }
}
