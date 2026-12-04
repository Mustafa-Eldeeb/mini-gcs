use crate::mavlink::{
    ArmResult, DEFAULT_MISSION_ALT_M, MissionResult, PlanOptions, SharedConn, WP_REMOVE_RADIUS_PX,
    Waypoint, ack_timed_out, arm_disarm_message, arm_result_from_ack, mission_count_message,
    mission_item_for_request, mission_result_from_ack, mission_start_message,
    mission_start_result_from_ack, mission_timed_out, nearest_waypoint_screen, plan_items,
    send_message,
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

// Pixels per degree of pitch on the artificial horizon (classic ~3 px/° at this size)
const HORIZON_PX_PER_DEG: f32 = 2.5;

// Horizon line geometry for the artificial horizon display.
// Returns (dir_x, dir_y, up_x, up_y): unit direction along the horizon and the
// unit "sky" direction, both already rotated by roll. Pitch only shifts the line
// vertically (positive pitch = nose up = horizon lower on screen).
// Observed convention matches ATTITUDE: roll + = right wing down.
fn horizon_axes(roll_deg: f32) -> (f32, f32, f32, f32) {
    let rad = roll_deg.to_radians();
    let (sin, cos) = rad.sin_cos();
    // Horizon direction after banking right: (cos, -sin) … roll 0 → (1, 0)
    // Sky direction: perpendicular, roll 0 → (0, -1); roll +90 → (-1, 0)
    (cos, -sin, -sin, -cos)
}

// Endpoints of the horizon segment of half-width `half_width` through `center`.
fn horizon_endpoints(
    center: egui::Pos2,
    half_width: f32,
    roll_deg: f32,
    pitch_deg: f32,
    px_per_deg: f32,
) -> (egui::Pos2, egui::Pos2) {
    let (dx, dy, _, _) = horizon_axes(roll_deg);
    let y0 = center.y + pitch_deg * px_per_deg;
    (
        egui::Pos2::new(center.x - dx * half_width, y0 - dy * half_width),
        egui::Pos2::new(center.x + dx * half_width, y0 + dy * half_width),
    )
}

// Artificial horizon: sky/ground split by the attitude horizon, fixed aircraft symbol.
// `fresh` greys the display when attitude is missing or stale.
fn draw_artificial_horizon(
    painter: &egui::Painter,
    rect: egui::Rect,
    roll_deg: f32,
    pitch_deg: f32,
    fresh: bool,
) {
    let center = rect.center();
    let radius = (rect.width().min(rect.height())) * 0.5 - 2.0;
    if radius <= 1.0 {
        return;
    }
    let sky = if fresh {
        egui::Color32::from_rgb(70, 130, 180)
    } else {
        egui::Color32::from_rgb(90, 90, 90)
    };
    let ground = if fresh {
        egui::Color32::from_rgb(139, 90, 43)
    } else {
        egui::Color32::from_rgb(70, 70, 70)
    };
    let (dx, dy, up_x, up_y) = horizon_axes(roll_deg);
    let y0 = center.y + pitch_deg * HORIZON_PX_PER_DEG;
    // Far endpoints so the two half-planes cover the whole clipped circle
    let reach = radius * 4.0;
    let l = egui::Pos2::new(center.x - dx * reach, y0 - dy * reach);
    let r = egui::Pos2::new(center.x + dx * reach, y0 + dy * reach);
    let sky_poly = vec![
        l,
        r,
        egui::Pos2::new(r.x + up_x * reach, r.y + up_y * reach),
        egui::Pos2::new(l.x + up_x * reach, l.y + up_y * reach),
    ];
    let ground_poly = vec![
        l,
        r,
        egui::Pos2::new(r.x - up_x * reach, r.y - up_y * reach),
        egui::Pos2::new(l.x - up_x * reach, l.y - up_y * reach),
    ];

    let clip = egui::Rect::from_center_size(center, egui::vec2(radius * 2.0, radius * 2.0));
    let clipped = painter.with_clip_rect(clip.intersect(rect));
    clipped.add(egui::Shape::convex_polygon(
        sky_poly,
        sky,
        egui::Stroke::NONE,
    ));
    clipped.add(egui::Shape::convex_polygon(
        ground_poly,
        ground,
        egui::Stroke::NONE,
    ));
    // Horizon line itself
    let (hl, hr) = horizon_endpoints(center, radius, roll_deg, pitch_deg, HORIZON_PX_PER_DEG);
    clipped.add(egui::Shape::line(
        vec![hl, hr],
        egui::Stroke::new(1.5, egui::Color32::WHITE),
    ));
    // Fixed aircraft symbol (yellow wings + dot) at display centre
    let wing = radius * 0.45;
    let stroke = egui::Stroke::new(2.5, egui::Color32::from_rgb(255, 220, 0));
    clipped.add(egui::Shape::line(
        vec![
            egui::Pos2::new(center.x - wing, center.y),
            egui::Pos2::new(center.x - radius * 0.15, center.y),
        ],
        stroke,
    ));
    clipped.add(egui::Shape::line(
        vec![
            egui::Pos2::new(center.x + radius * 0.15, center.y),
            egui::Pos2::new(center.x + wing, center.y),
        ],
        stroke,
    ));
    clipped.add(egui::Shape::circle_filled(
        center,
        2.5,
        egui::Color32::from_rgb(255, 220, 0),
    ));
    // Bezel
    painter.add(egui::Shape::circle_stroke(
        center,
        radius,
        egui::Stroke::new(2.0, egui::Color32::DARK_GRAY),
    ));
    if !fresh {
        painter.text(
            center,
            egui::Align2::CENTER_CENTER,
            "ATT UNKNOWN",
            egui::FontId::proportional(11.0),
            egui::Color32::LIGHT_GRAY,
        );
    }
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

// Mission upload flow: idle → MISSION_COUNT sent → answering MISSION_REQUEST* → ACK / timeout
#[derive(Debug, Clone, Copy, PartialEq)]
enum MissionPhase {
    Idle,
    // MISSION_COUNT sent; waiting for first MISSION_REQUEST*
    CountSent { sent_at: Instant },
    // Vehicle is pulling items; `sent` = number of MISSION_ITEM_INT answered so far
    Transferring { sent_at: Instant, sent: u16 },
    Result(MissionResult),
    // Upload clicked with zero waypoints — surface why nothing was sent
    NoPlan,
}

// MAV_CMD_MISSION_START flow (after a successful upload)
#[derive(Debug, Clone, Copy, PartialEq)]
enum StartPhase {
    Idle,
    Waiting { sent_at: Instant },
    Result(MissionResult),
}

// Draws the planned mission path and numbered waypoint markers.
fn draw_mission(painter: &egui::Painter, projector: &walkers::Projector, waypoints: &[Waypoint]) {
    if waypoints.is_empty() {
        return;
    }
    let projected: Vec<egui::Pos2> = waypoints
        .iter()
        .map(|wp| {
            let v = projector.project(lon_lat(wp.lon, wp.lat));
            egui::Pos2::new(v.x, v.y)
        })
        .collect();
    if projected.len() >= 2 {
        painter.add(egui::Shape::line(
            projected.clone(),
            egui::Stroke::new(2.5, egui::Color32::from_rgb(255, 140, 0)),
        ));
    }
    for (i, p) in projected.iter().enumerate() {
        painter.add(egui::Shape::circle_filled(
            *p,
            9.0,
            egui::Color32::from_rgb(255, 140, 0),
        ));
        painter.text(
            *p,
            egui::Align2::CENTER_CENTER,
            format!("{}", i + 1),
            egui::FontId::proportional(11.0),
            egui::Color32::BLACK,
        );
    }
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
    // Operator mission plan (empty until Plan mode is used)
    waypoints: Vec<Waypoint>,
    // True while left-click on the map appends a waypoint
    plan_mode: bool,
    // Default altitude for new plan-mode clicks (metres AGL)
    plan_alt_m: f32,
    // Expand the uploaded mission with takeoff first / RTL last
    include_takeoff: bool,
    include_rtl: bool,
    mission_phase: MissionPhase,
    // Last MISSION_CURRENT.seq seen from the vehicle
    mission_current: Option<u16>,
    // In-flight MAV_CMD_MISSION_START
    start_phase: StartPhase,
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
            waypoints: Vec::new(),
            plan_mode: false,
            plan_alt_m: DEFAULT_MISSION_ALT_M,
            include_takeoff: false,
            include_rtl: false,
            mission_phase: MissionPhase::Idle,
            mission_current: None,
            start_phase: StartPhase::Idle,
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
                    if matches!(self.start_phase, StartPhase::Waiting { .. })
                        && let Some(start_result) = mission_start_result_from_ack(command, result)
                    {
                        self.start_phase = StartPhase::Result(start_result);
                    }
                }
                TelemetryEvent::MissionAck { result } => {
                    if matches!(
                        self.mission_phase,
                        MissionPhase::CountSent { .. } | MissionPhase::Transferring { .. }
                    ) {
                        self.mission_phase = MissionPhase::Result(mission_result_from_ack(result));
                    }
                }
                TelemetryEvent::MissionRequest { seq } => {
                    self.on_mission_request(seq);
                }
                TelemetryEvent::MissionCurrent { seq } => {
                    self.mission_current = Some(seq);
                }
            }
        }
    }

    // Vehicle pulled item `seq` during upload: answer with MISSION_ITEM_INT.
    fn on_mission_request(&mut self, seq: u16) {
        if !matches!(
            self.mission_phase,
            MissionPhase::CountSent { .. } | MissionPhase::Transferring { .. }
        ) {
            return;
        }
        let Some(sysid) = self.vehicle.load() else {
            self.mission_phase = MissionPhase::Result(MissionResult::Failed);
            return;
        };
        let target = u8::try_from(sysid).unwrap_or(u8::MAX);
        let items = plan_items(&self.waypoints, self.plan_options());
        let Some(msg) = mission_item_for_request(seq, &items, target) else {
            // Out-of-range request: stop rather than loop forever
            self.mission_phase = MissionPhase::Result(MissionResult::Failed);
            return;
        };
        match send_message(&self.shared, &msg) {
            Ok(()) => {
                self.mission_phase = MissionPhase::Transferring {
                    sent_at: Instant::now(),
                    sent: seq.saturating_add(1),
                };
            }
            Err(e) => {
                self.tx_error = Some(format!("mission item send: {e}"));
                self.mission_phase = MissionPhase::Result(MissionResult::Failed);
            }
        }
    }

    // Start a mission upload: MISSION_COUNT first, then answer MISSION_REQUEST*.
    fn start_mission_upload(&mut self) {
        if self.waypoints.is_empty() {
            // Empty plan: do not send MISSION_COUNT 0 (that would clear the
            // vehicle mission). Tell the operator why nothing happened.
            self.mission_phase = MissionPhase::NoPlan;
            return;
        }
        let Some(sysid) = self.vehicle.load() else {
            self.mission_phase = MissionPhase::Result(MissionResult::Failed);
            return;
        };
        let target = u8::try_from(sysid).unwrap_or(u8::MAX);
        let items = plan_items(&self.waypoints, self.plan_options());
        let count = u16::try_from(items.len()).unwrap_or(u16::MAX);
        let msg = mission_count_message(count, target);
        match send_message(&self.shared, &msg) {
            Ok(()) => {
                self.mission_phase = MissionPhase::CountSent {
                    sent_at: Instant::now(),
                };
                self.start_phase = StartPhase::Idle;
            }
            Err(e) => {
                self.tx_error = Some(format!("mission count send: {e}"));
                self.mission_phase = MissionPhase::Result(MissionResult::Failed);
            }
        }
    }

    fn plan_options(&self) -> PlanOptions {
        PlanOptions {
            takeoff: self.include_takeoff,
            rtl: self.include_rtl,
        }
    }

    // Number of wire items that will be uploaded for the current plan.
    fn mission_item_count(&self) -> usize {
        plan_items(&self.waypoints, self.plan_options()).len()
    }

    // Send MAV_CMD_MISSION_START (from seq 0) after a successful upload.
    fn start_mission(&mut self) {
        let Some(sysid) = self.vehicle.load() else {
            self.start_phase = StartPhase::Result(MissionResult::Failed);
            return;
        };
        let target = u8::try_from(sysid).unwrap_or(u8::MAX);
        let msg = mission_start_message(target, 0);
        match send_message(&self.shared, &msg) {
            Ok(()) => {
                self.start_phase = StartPhase::Waiting {
                    sent_at: Instant::now(),
                };
            }
            Err(e) => {
                self.tx_error = Some(format!("mission start send: {e}"));
                self.start_phase = StartPhase::Result(MissionResult::Failed);
            }
        }
    }

    // Promote an in-flight upload / start to TimedOut when the vehicle goes quiet.
    fn check_mission_timeout(&mut self) {
        let sent_at = match self.mission_phase {
            MissionPhase::CountSent { sent_at } | MissionPhase::Transferring { sent_at, .. } => {
                sent_at
            }
            MissionPhase::Idle | MissionPhase::Result(_) | MissionPhase::NoPlan => {
                if let StartPhase::Waiting { sent_at } = self.start_phase {
                    sent_at
                } else {
                    return;
                }
            }
        };
        if mission_timed_out(sent_at, Instant::now()) {
            if matches!(self.start_phase, StartPhase::Waiting { .. }) {
                self.start_phase = StartPhase::Result(MissionResult::TimedOut);
            } else {
                self.mission_phase = MissionPhase::Result(MissionResult::TimedOut);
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

    // Mission plan controls: Plan toggle, waypoint count, Upload / Clear, status.
    fn show_mission_ui(&mut self, ui: &mut egui::Ui, link: LinkState) {
        self.check_mission_timeout();
        let can_command = link == LinkState::Connected && !self.replay;
        let uploading = matches!(
            self.mission_phase,
            MissionPhase::CountSent { .. } | MissionPhase::Transferring { .. }
        );

        ui.horizontal(|ui| {
            if ui
                .selectable_label(self.plan_mode, "Plan")
                .on_hover_text("Left-click map to add waypoint, right-click to remove")
                .clicked()
            {
                self.plan_mode = !self.plan_mode;
            }
            ui.label(format!(
                "{} WP / {} items",
                self.waypoints.len(),
                self.mission_item_count()
            ));
        });
        if self.plan_mode {
            ui.horizontal(|ui| {
                ui.label("Alt (m)");
                ui.add(
                    egui::DragValue::new(&mut self.plan_alt_m)
                        .range(1.0..=500.0)
                        .speed(1.0)
                        .suffix(" m"),
                );
            });
            ui.horizontal(|ui| {
                ui.checkbox(&mut self.include_takeoff, "Takeoff")
                    .on_hover_text("Prepend MAV_CMD_NAV_TAKEOFF at the first waypoint");
                ui.checkbox(&mut self.include_rtl, "RTL")
                    .on_hover_text("Append MAV_CMD_NAV_RETURN_TO_LAUNCH");
            });
            ui.colored_label(
                egui::Color32::from_rgb(255, 140, 0),
                "Left-click add · right-click remove",
            );
        }

        ui.horizontal(|ui| {
            ui.add_enabled_ui(can_command && !uploading, |ui| {
                if ui
                    .button("Upload")
                    .on_hover_text("Send MISSION_COUNT + items to the vehicle")
                    .clicked()
                {
                    self.start_mission_upload();
                }
            });
            if ui.button("Clear plan").clicked() {
                self.waypoints.clear();
                self.mission_phase = MissionPhase::Idle;
                self.start_phase = StartPhase::Idle;
            }
        });

        // Start only after a successful upload of the current plan
        if can_command
            && matches!(
                self.mission_phase,
                MissionPhase::Result(MissionResult::Accepted)
            )
            && matches!(self.start_phase, StartPhase::Idle | StartPhase::Result(_))
            && ui
                .button("Start mission")
                .on_hover_text("Send MAV_CMD_MISSION_START (seq 0)")
                .clicked()
        {
            self.start_mission();
        }
        if !can_command && self.replay {
            ui.colored_label(egui::Color32::GRAY, "Mission disabled in replay");
        }

        if let Some(seq) = self.mission_current {
            ui.colored_label(egui::Color32::LIGHT_BLUE, format!("Current WP: {seq}"));
        }

        match self.mission_phase {
            MissionPhase::CountSent { .. } => {
                ui.colored_label(egui::Color32::YELLOW, "Mission: waiting for request…");
            }
            MissionPhase::Transferring { sent, .. } => {
                ui.colored_label(
                    egui::Color32::YELLOW,
                    format!(
                        "Mission: transferring {sent}/{}…",
                        self.mission_item_count()
                    ),
                );
            }
            MissionPhase::Result(result) => {
                let (color, text) = match result {
                    MissionResult::Accepted => {
                        (egui::Color32::GREEN, "Mission: accepted".to_string())
                    }
                    MissionResult::Denied => (egui::Color32::RED, "Mission: denied".to_string()),
                    MissionResult::Failed => (egui::Color32::RED, "Mission: failed".to_string()),
                    MissionResult::TimedOut => {
                        (egui::Color32::YELLOW, "Mission: timeout".to_string())
                    }
                };
                ui.colored_label(color, text);
            }
            MissionPhase::NoPlan => {
                ui.colored_label(
                    egui::Color32::RED,
                    "Mission: no waypoints — enable Plan and left-click the map",
                );
            }
            MissionPhase::Idle => {}
        }

        match self.start_phase {
            StartPhase::Waiting { .. } => {
                ui.colored_label(egui::Color32::YELLOW, "Start: waiting for ACK…");
            }
            StartPhase::Result(result) => {
                let (color, text) = match result {
                    MissionResult::Accepted => {
                        (egui::Color32::GREEN, "Start: accepted".to_string())
                    }
                    MissionResult::Denied => (egui::Color32::RED, "Start: denied".to_string()),
                    MissionResult::Failed => (egui::Color32::RED, "Start: failed".to_string()),
                    MissionResult::TimedOut => {
                        (egui::Color32::YELLOW, "Start: timeout".to_string())
                    }
                };
                ui.colored_label(color, text);
            }
            StartPhase::Idle => {}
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
                self.show_mission_ui(ui, link);

                ui.separator();
                let now = Instant::now();
                let att_mark = stale_marker(self.telemetry.last_attitude, now);
                let pos_mark = stale_marker(self.telemetry.last_position, now);
                let bat_mark = stale_marker(self.telemetry.last_battery, now);
                let t = &self.telemetry;
                // Artificial horizon: only "fresh" once attitude has actually arrived
                let att_fresh = self.telemetry.last_attitude.is_some() && att_mark.is_empty();
                let (roll, pitch) = (t.roll_deg, t.pitch_deg);
                let horizon_rect = {
                    let side = 120.0f32;
                    let size = egui::vec2(side, side);
                    let pos = ui.available_rect_before_wrap().left_top()
                        + egui::vec2(((ui.available_width() - side) * 0.5).max(0.0), 4.0);
                    egui::Rect::from_min_size(pos, size)
                };
                ui.allocate_space(egui::vec2(0.0, 128.0));
                draw_artificial_horizon(ui.painter(), horizon_rect, roll, pitch, att_fresh);
                ui.label(format!("Roll:  {roll:.1}°{att_mark}"));
                ui.label(format!("Pitch: {pitch:.1}°{att_mark}"));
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
            draw_mission(&painter, &projector, &self.waypoints);
            draw_vehicle(
                &painter,
                egui::Pos2::new(screen_pos.x, screen_pos.y),
                t.yaw_deg,
            );

            // Plan mode: primary click adds a waypoint, secondary removes the nearest
            if self.plan_mode {
                if map.clicked_by(egui::PointerButton::Primary)
                    && let Some(pos) = map.interact_pointer_pos()
                {
                    let geo = projector.unproject(pos.to_vec2());
                    // walkers Position: x() = lon, y() = lat
                    if valid_gps(geo.y(), geo.x()) {
                        self.waypoints.push(Waypoint {
                            lat: geo.y(),
                            lon: geo.x(),
                            alt_m: self.plan_alt_m,
                        });
                    }
                }
                if map.clicked_by(egui::PointerButton::Secondary)
                    && let Some(pos) = map.interact_pointer_pos()
                {
                    let projected: Vec<(f32, f32)> = self
                        .waypoints
                        .iter()
                        .map(|wp| {
                            let v = projector.project(lon_lat(wp.lon, wp.lat));
                            (v.x, v.y)
                        })
                        .collect();
                    if let Some(idx) =
                        nearest_waypoint_screen((pos.x, pos.y), &projected, WP_REMOVE_RADIUS_PX)
                    {
                        self.waypoints.remove(idx);
                    }
                }
            }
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
    fn horizon_level_at_zero_attitude() {
        let c = egui::Pos2::new(50.0, 50.0);
        let (l, r) = horizon_endpoints(c, 40.0, 0.0, 0.0, 2.5);
        assert!((l.y - 50.0).abs() < 0.001 && (r.y - 50.0).abs() < 0.001);
        assert!((l.x - 10.0).abs() < 0.001 && (r.x - 90.0).abs() < 0.001);
    }

    #[test]
    fn horizon_pitch_shifts_down_for_nose_up() {
        // +10° nose up → horizon 25 px lower at 2.5 px/°
        let c = egui::Pos2::new(50.0, 50.0);
        let (l, r) = horizon_endpoints(c, 40.0, 0.0, 10.0, 2.5);
        assert!((l.y - 75.0).abs() < 0.001 && (r.y - 75.0).abs() < 0.001);
    }

    #[test]
    fn horizon_roll_puts_sky_on_the_left_when_banked_right() {
        // +90° roll (right wing down): horizon vertical, sky direction points left
        let (dx, dy, up_x, up_y) = horizon_axes(90.0);
        assert!(dx.abs() < 0.001, "horizon dir x should be ~0, got {dx}");
        assert!(
            (dy + 1.0).abs() < 0.001,
            "horizon dir y should be -1, got {dy}"
        );
        assert!(
            (up_x + 1.0).abs() < 0.001,
            "sky should point left, got {up_x}"
        );
        assert!(up_y.abs() < 0.001, "sky y should be ~0, got {up_y}");
        // +30°: right side of horizon higher on screen (smaller y)
        let c = egui::Pos2::new(50.0, 50.0);
        let (l, r) = horizon_endpoints(c, 40.0, 30.0, 0.0, 2.5);
        assert!(
            r.y < l.y,
            "right side should be higher when banked right: l.y={} r.y={}",
            l.y,
            r.y
        );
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
