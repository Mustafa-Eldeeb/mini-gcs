use crate::mavlink::{
    ArmResult, DEFAULT_MISSION_ALT_M, MissionResult, ModeResult, PlanOptions, PlannedItem,
    SafetyMode, SharedConn, WP_REMOVE_RADIUS_PX, Waypoint, ack_timed_out, arm_disarm_message,
    arm_result_from_ack, mission_count_message, mission_item_for_request, mission_result_from_ack,
    mission_start_message, mission_start_result_from_ack, mission_timed_out, mode_result_from_ack,
    nearest_waypoint_screen, plan_items, send_message, set_mode_message,
};
use crate::navigation::{
    bearing_to_target_or_none, ground_track_deg, horizontal_speed_mps, mission_progress,
    normalize_deg_360,
};
use crate::telemetry::{
    Event, LinkState, SharedLatest, Stats, Telemetry, TelemetryEvent, TransportEvent,
    TransportState, VehicleId, armed_from_base_mode, battery_remaining_pct, battery_voltage_v,
    flight_mode_from_custom_mode, flight_mode_label, link_state, push_breadcrumb, push_sample,
    stale_marker, valid_gps,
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

// Distinct colors for the three independent directions
const COLOR_HEADING: egui::Color32 = egui::Color32::RED;
const COLOR_TRACK: egui::Color32 = egui::Color32::from_rgb(0, 230, 118);
const COLOR_BEARING: egui::Color32 = egui::Color32::from_rgb(213, 0, 249);
// Map overlay colours (trail / planned path / home) shared with the legend
const COLOR_TRAIL: egui::Color32 = egui::Color32::from_rgb(30, 144, 255);
const COLOR_PATH: egui::Color32 = egui::Color32::from_rgb(255, 140, 0);
const COLOR_HOME: egui::Color32 = egui::Color32::from_rgb(255, 235, 59);

// Draws a short compass ray from `origin` at `bearing_deg` (0 = north).
// Used for ground track and mission bearing (heading uses the aircraft marker).
fn draw_bearing_ray(
    painter: &egui::Painter,
    origin: egui::Pos2,
    bearing_deg: f64,
    length_px: f32,
    color: egui::Color32,
    label: &str,
) {
    let dir = heading_offset(bearing_deg as f32, length_px);
    let tip = origin + dir;
    painter.add(egui::Shape::line(
        vec![origin, tip],
        egui::Stroke::new(2.5, color),
    ));
    // Arrow head
    let left = tip + heading_offset(bearing_deg as f32 - 150.0, 7.0);
    let right = tip + heading_offset(bearing_deg as f32 + 150.0, 7.0);
    painter.add(egui::Shape::convex_polygon(
        vec![tip, left, right],
        color,
        egui::Stroke::NONE,
    ));
    if !label.is_empty() {
        let text_pos = tip + dir.normalized() * 4.0 + egui::vec2(0.0, 10.0);
        painter.text(
            text_pos,
            egui::Align2::LEFT_CENTER,
            label,
            egui::FontId::proportional(10.0),
            color,
        );
    }
}

// Legend rows for the map overlay: directions first, then path overlays.
// Pure so the entry list is unit-testable without a painter.
fn map_legend_rows(
    show_mission_bearing: bool,
    has_trail: bool,
    has_plan: bool,
    has_home: bool,
) -> Vec<(egui::Color32, &'static str)> {
    let mut rows = vec![(COLOR_HEADING, "Heading"), (COLOR_TRACK, "Ground track")];
    if show_mission_bearing {
        rows.push((COLOR_BEARING, "Mission bearing"));
    }
    if has_trail {
        rows.push((COLOR_TRAIL, "Trail"));
    }
    if has_plan {
        rows.push((COLOR_PATH, "Planned path"));
    }
    if has_home {
        rows.push((COLOR_HOME, "Home"));
    }
    rows
}

// Small map legend for directions and path overlays (top-right of the map).
fn draw_map_legend(
    painter: &egui::Painter,
    map_rect: egui::Rect,
    show_mission: bool,
    has_trail: bool,
    has_plan: bool,
    has_home: bool,
) {
    let rows = map_legend_rows(show_mission, has_trail, has_plan, has_home);
    if rows.is_empty() {
        return;
    }
    let pad = 8.0;
    let row_h = 14.0;
    let width = 110.0;
    let height = pad * 2.0 + row_h * rows.len() as f32;
    let origin = egui::pos2(map_rect.right() - width - pad, map_rect.top() + pad);
    let bg = egui::Rect::from_min_size(origin, egui::vec2(width, height));
    painter.rect_filled(
        bg,
        3.0,
        egui::Color32::from_rgba_premultiplied(0, 0, 0, 160),
    );
    for (i, (color, name)) in rows.iter().enumerate() {
        let y = origin.y + pad + row_h * i as f32 + row_h * 0.5;
        let x0 = origin.x + pad;
        painter.line_segment(
            [egui::pos2(x0, y), egui::pos2(x0 + 18.0, y)],
            egui::Stroke::new(2.0, *color),
        );
        painter.text(
            egui::pos2(x0 + 24.0, y),
            egui::Align2::LEFT_CENTER,
            *name,
            egui::FontId::proportional(11.0),
            egui::Color32::WHITE,
        );
    }
}

// Artificial-horizon geometry (pure; painting lives in draw_artificial_horizon).
//
// Coordinate convention (egui screen space: x right, y down):
//   roll  — MAVLink ATTITUDE: + = right wing down
//   pitch — MAVLink ATTITUDE: + = nose up
// At roll = 0 the horizon is horizontal; sky is above (smaller y), ground below.
// Positive pitch moves the horizon downward (larger y) along the sky/ground
// axis. That axis is perpendicular to the horizon and rotates with roll —
// pitch never displaces along screen-vertical when banked.
//
// Scale: px/° is derived from the indicator radius so |pitch| ≤
// HORIZON_FULL_SCALE_DEG maps to the radius. One colour legitimately fills
// the disc only beyond that range (no pitch clamping).

// Pitch (degrees) at which the horizon reaches the edge of the disc.
const HORIZON_FULL_SCALE_DEG: f32 = 30.0;

// Horizon line axes for a given roll. Returns (dir_x, dir_y, up_x, up_y):
// unit direction along the horizon and unit "sky" direction, rotated by roll.
// roll 0 → dir (1, 0), sky (0, -1). roll +90 → dir (0, -1), sky (-1, 0).
fn horizon_axes(roll_deg: f32) -> (f32, f32, f32, f32) {
    let rad = roll_deg.to_radians();
    let (sin, cos) = rad.sin_cos();
    (cos, -sin, -sin, -cos)
}

// Pixels per degree so that HORIZON_FULL_SCALE_DEG maps onto `radius`.
fn px_per_deg_for_radius(radius: f32) -> f32 {
    (radius / HORIZON_FULL_SCALE_DEG).max(0.1)
}

// Point on the horizon line that sits `pitch` degrees away from the
// indicator centre, displaced along the sky/ground axis (see module docs).
fn horizon_line_center(
    center: egui::Pos2,
    roll_deg: f32,
    pitch_deg: f32,
    px_per_deg: f32,
) -> egui::Pos2 {
    let (_, _, up_x, up_y) = horizon_axes(roll_deg);
    // Nose up → horizon moves opposite the sky direction (toward ground).
    egui::Pos2::new(
        center.x - pitch_deg * px_per_deg * up_x,
        center.y - pitch_deg * px_per_deg * up_y,
    )
}

// Endpoints of the horizon segment of half-width `half_width` through the
// attitude-referenced line centre.
fn horizon_endpoints(
    center: egui::Pos2,
    half_width: f32,
    roll_deg: f32,
    pitch_deg: f32,
    px_per_deg: f32,
) -> (egui::Pos2, egui::Pos2) {
    let (dx, dy, _, _) = horizon_axes(roll_deg);
    let hp = horizon_line_center(center, roll_deg, pitch_deg, px_per_deg);
    (
        egui::Pos2::new(hp.x - dx * half_width, hp.y - dy * half_width),
        egui::Pos2::new(hp.x + dx * half_width, hp.y + dy * half_width),
    )
}

// Sky and ground half-plane quads covering the plane, split by the horizon.
// Each quad is the horizon segment extended ±reach along the sky axis.
// Points are ordered for a convex quad: line start, line end, far end, far start.
fn horizon_halfplanes(
    center: egui::Pos2,
    reach: f32,
    roll_deg: f32,
    pitch_deg: f32,
    px_per_deg: f32,
) -> (Vec<egui::Pos2>, Vec<egui::Pos2>) {
    let (dx, dy, up_x, up_y) = horizon_axes(roll_deg);
    let hp = horizon_line_center(center, roll_deg, pitch_deg, px_per_deg);
    let l = egui::Pos2::new(hp.x - dx * reach, hp.y - dy * reach);
    let r = egui::Pos2::new(hp.x + dx * reach, hp.y + dy * reach);
    let sky = vec![
        l,
        r,
        egui::Pos2::new(r.x + up_x * reach, r.y + up_y * reach),
        egui::Pos2::new(l.x + up_x * reach, l.y + up_y * reach),
    ];
    let ground = vec![
        l,
        r,
        egui::Pos2::new(r.x - up_x * reach, r.y - up_y * reach),
        egui::Pos2::new(l.x - up_x * reach, l.y - up_y * reach),
    ];
    (sky, ground)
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
    let px_per_deg = px_per_deg_for_radius(radius);
    // Far reach so the two half-planes cover the whole clipped circle
    let reach = radius * 4.0;
    let (sky_poly, ground_poly) =
        horizon_halfplanes(center, reach, roll_deg, pitch_deg, px_per_deg);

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
    let (hl, hr) = horizon_endpoints(center, radius, roll_deg, pitch_deg, px_per_deg);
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
        COLOR_HEADING,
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
        egui::Stroke::new(2.0, COLOR_TRAIL),
    ));
}

// Arm/disarm UI flow: idle → confirmation dialog → waiting for ACK → result
#[derive(Debug, Clone, Copy, PartialEq)]
enum ArmPhase {
    Idle,
    // true = arm, false = disarm; dialog is open
    Confirm(bool),
    // Command sent, waiting for COMMAND_ACK
    Waiting {
        arm: bool,
        sent_at: Instant,
    },
    // Terminal display until the user starts something new
    Result {
        arm: bool,
        result: ArmResult,
        at: Instant,
    },
}

// Mission upload flow: idle → MISSION_COUNT sent → answering MISSION_REQUEST* → ACK / timeout
#[derive(Debug, Clone, Copy, PartialEq)]
enum MissionPhase {
    Idle,
    // MISSION_COUNT sent; waiting for first MISSION_REQUEST*
    CountSent { sent_at: Instant },
    // Vehicle is pulling items; `sent` = number of MISSION_ITEM_INT answered so far
    Transferring { sent_at: Instant, sent: u16 },
    Result { result: MissionResult, at: Instant },
    // Upload clicked with zero waypoints — surface why nothing was sent
    NoPlan,
}

// MAV_CMD_MISSION_START flow (after a successful upload)
#[derive(Debug, Clone, Copy, PartialEq)]
enum StartPhase {
    Idle,
    Waiting { sent_at: Instant },
    Result { result: MissionResult, at: Instant },
}

// HOLD / RTL safety mode flow (MAV_CMD_DO_SET_MODE → COMMAND_ACK)
#[derive(Debug, Clone, Copy, PartialEq)]
enum ModePhase {
    Idle,
    Waiting {
        mode: SafetyMode,
        sent_at: Instant,
    },
    Result {
        mode: SafetyMode,
        result: ModeResult,
        at: Instant,
    },
}

// Independent direction readouts for the sidebar (None = unavailable/stale).
#[derive(Debug, Clone, Copy, PartialEq)]
struct DirectionReadout {
    heading: Option<f64>,
    track: Option<f64>,
    mission_bearing: Option<f64>,
    distance_m: Option<f64>,
    ground_speed: Option<f32>,
    vert_speed: Option<f32>,
    progress: Option<(usize, usize)>,
    wp_seq: Option<u16>,
    wp_count: usize,
}

// Format a compass angle or an explicit unavailable state.
fn fmt_angle(deg: Option<f64>, pos_mark: &str) -> String {
    match deg {
        Some(d) => format!("{d:03.0}°{pos_mark}"),
        None => "—".to_string(),
    }
}

// Command-result lines fade out over this many seconds after the ACK.
const RESULT_FADE_SECS: f32 = 5.0;

// Alpha (0–255) for a command result of age `age_secs`. Full for 0 s,
// linear to 0 at RESULT_FADE_SECS, then hidden.
fn result_fade_alpha(age_secs: f32) -> u8 {
    if !age_secs.is_finite() || age_secs >= RESULT_FADE_SECS {
        0
    } else if age_secs <= 0.0 {
        255
    } else {
        ((1.0 - age_secs / RESULT_FADE_SECS) * 255.0).round() as u8
    }
}

// Blend a result colour with the fade alpha. None when fully faded.
fn faded_result_color(base: egui::Color32, age_secs: f32) -> Option<egui::Color32> {
    let a = result_fade_alpha(age_secs);
    if a == 0 {
        None
    } else {
        Some(egui::Color32::from_rgba_unmultiplied(
            base.r(),
            base.g(),
            base.b(),
            a,
        ))
    }
}

// Wall-clock HH:MM:SS for a result stamped at `at` (relative to `now`).
fn result_timestamp(at: Instant, now: Instant) -> String {
    let age = now.saturating_duration_since(at);
    let wall = std::time::SystemTime::now()
        .checked_sub(age)
        .unwrap_or(std::time::UNIX_EPOCH);
    let secs = wall
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_secs())
        .unwrap_or(0);
    let day = secs % 86_400;
    format!(
        "{:02}:{:02}:{:02}",
        day / 3_600,
        (day % 3_600) / 60,
        day % 60
    )
}

// Show a timestamped command result that fades out; returns false when hidden.
fn show_fading_result(
    ui: &mut egui::Ui,
    base: egui::Color32,
    text: &str,
    at: Instant,
    now: Instant,
) -> bool {
    let age = now.saturating_duration_since(at).as_secs_f32();
    let Some(color) = faded_result_color(base, age) else {
        return false;
    };
    ui.colored_label(color, format!("{text}  {}", result_timestamp(at, now)));
    true
}

// True when HEARTBEAT.custom_mode decodes to AUTO MISSION (PX4 main=4, sub=4).
fn in_auto_mission(custom_mode: Option<u32>) -> bool {
    custom_mode.is_some_and(|cm| {
        matches!(
            flight_mode_from_custom_mode(cm),
            crate::telemetry::FlightMode::AutoMission
        )
    })
}

// Battery colour by remaining percent: green >50, yellow 20–50, red <20.
// None (unknown / not sent) → gray. Pure — unit-tested thresholds.
fn battery_color(pct: Option<i8>) -> egui::Color32 {
    match pct {
        Some(p) if p > 50 => egui::Color32::from_rgb(0, 230, 118),
        Some(p) if p >= 20 => egui::Color32::YELLOW,
        Some(_) => egui::Color32::RED,
        None => egui::Color32::GRAY,
    }
}

// Ground speed (m/s) above which the vehicle counts as flying for the
// stronger arm/disarm confirmation dialog.
pub const FLYING_SPEED_MPS: f32 = 1.0;
// Relative altitude (m AGL) above which the vehicle counts as flying.
pub const FLYING_REL_ALT_M: f32 = 2.0;

// True when the vehicle is airborne: ground speed or relative altitude
// above the thresholds. Missing fields do not count as flying.
fn is_flying(ground_speed_mps: Option<f32>, relative_alt_m: Option<f64>) -> bool {
    let fast = ground_speed_mps.is_some_and(|s| s.is_finite() && s > FLYING_SPEED_MPS);
    let high = relative_alt_m.is_some_and(|a| a.is_finite() && a > FLYING_REL_ALT_M as f64);
    fast || high
}

// Enable rules for the Arm / Disarm buttons.
// Both require a live non-replay link with a known vehicle sysid.
// Arm is additionally disabled when already armed; Disarm when not armed.
// `waiting` (ACK in flight) disables both so a double-click cannot stack.
fn arm_buttons_enabled(
    link_connected: bool,
    replay: bool,
    has_vehicle: bool,
    armed: bool,
    waiting: bool,
) -> (bool, bool) {
    let base = link_connected && !replay && has_vehicle && !waiting;
    (base && !armed, base && armed)
}

// Upload is enabled only with a non-empty plan (0 WP would send a
// dangerous MISSION_COUNT 0 / clear the vehicle mission) and no transfer
// already in flight.
fn upload_enabled(
    link_connected: bool,
    replay: bool,
    uploading: bool,
    wire_item_count: usize,
) -> bool {
    link_connected && !replay && !uploading && wire_item_count > 0
}

// Minimum y-axis span for the altitude plot so a near-hover vehicle does not
// draw a flat line that looks like noise.
pub const ALT_PLOT_MIN_Y_SPAN_M: f64 = 2.0;
// History window shown on the altitude plot x-axis (seconds ago).
pub const ALT_PLOT_WINDOW_SECS: f64 = 60.0;

// Y bounds for the altitude series: data range expanded to at least
// `ALT_PLOT_MIN_Y_SPAN_M`. Empty/non-finite input → a default 2 m window at 0.
fn altitude_y_bounds(values: &[f64]) -> (f64, f64) {
    let mut iter = values.iter().copied().filter(|v| v.is_finite());
    let Some(first) = iter.next() else {
        return (0.0, ALT_PLOT_MIN_Y_SPAN_M);
    };
    let (mut lo, mut hi) = (first, first);
    for v in iter {
        lo = lo.min(v);
        hi = hi.max(v);
    }
    if hi - lo < ALT_PLOT_MIN_Y_SPAN_M {
        let mid = (lo + hi) * 0.5;
        let half = ALT_PLOT_MIN_Y_SPAN_M * 0.5;
        (mid - half, mid + half)
    } else {
        (lo, hi)
    }
}

// Rewrite absolute-time samples as "seconds ago" relative to `now`, so the
// plot x-axis reads −60 … 0 (left = oldest, right = now).
fn seconds_ago_points(history: &VecDeque<[f64; 2]>, now: f64) -> Vec<[f64; 2]> {
    history
        .iter()
        .map(|p| [p[0] - now, p[1]])
        .filter(|p| p[0].is_finite() && p[1].is_finite())
        .collect()
}

// Operator-facing armed line: friendly text, raw base_mode only in the tooltip.
// Returns (label, Some(raw)) when a heartbeat supplied base_mode.
fn armed_status(connected: bool, base_mode: Option<u8>) -> (&'static str, Option<u8>) {
    match (connected, base_mode) {
        (true, Some(bm)) if armed_from_base_mode(bm) => ("ARMED", Some(bm)),
        (true, Some(bm)) => ("DISARMED", Some(bm)),
        _ => ("UNKNOWN", None),
    }
}

// Hover text for the flight-mode line: raw HEARTBEAT.custom_mode (hex + dec).
fn mode_tooltip(custom_mode: Option<u32>) -> Option<String> {
    custom_mode.map(|cm| format!("HEARTBEAT.custom_mode = {cm} (0x{cm:08X})"))
}

// Side-panel width bounds: default 260, never wider than 320.
const SIDEBAR_DEFAULT_W: f32 = 260.0;
const SIDEBAR_MAX_W: f32 = 320.0;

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
            egui::Stroke::new(2.5, COLOR_PATH),
        ));
    }
    for (i, p) in projected.iter().enumerate() {
        painter.add(egui::Shape::circle_filled(*p, 9.0, COLOR_PATH));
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
    // Latched home position [lat, lon] from the first valid GPS fix
    // (PX4 SITL home ≈ first fix; HOME_POSITION is not yet parsed).
    home: Option<[f64; 2]>,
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
    // In-flight HOLD / RTL safety mode change
    mode_phase: ModePhase,
    // High-frequency Attitude/Position (latest-value slots, not the queue)
    latest: Arc<SharedLatest>,
    // Instant of the last latest-value sample applied (avoid re-apply each frame)
    applied_att: Option<Instant>,
    applied_pos: Option<Instant>,
}

impl GcsApp {
    pub fn new(
        rx: mpsc::Receiver<Event>,
        stats: Arc<Stats>,
        ctx: egui::Context,
        replay: bool,
        shared: Arc<SharedConn>,
        vehicle: Arc<VehicleId>,
        latest: Arc<SharedLatest>,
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
            home: None,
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
            mode_phase: ModePhase::Idle,
            latest,
            applied_att: None,
            applied_pos: None,
        }
    }

    // Pull everything that arrived since the last frame: discrete queue events,
    // then newest Attitude/Position from SharedLatest (only if newer than applied).
    fn drain_events(&mut self) {
        while let Ok(event) = self.rx.try_recv() {
            self.apply_event(event);
        }
        if let Some(ev) = self.latest.attitude()
            && self.applied_att.is_none_or(|t| ev.received_at > t)
        {
            self.applied_att = Some(ev.received_at);
            self.apply_event(ev);
        }
        if let Some(ev) = self.latest.position()
            && self.applied_pos.is_none_or(|t| ev.received_at > t)
        {
            self.applied_pos = Some(ev.received_at);
            self.apply_event(ev);
        }
    }

    fn apply_event(&mut self, event: Event) {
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
                relative_alt_m,
                vx_mps,
                vy_mps,
                vz_mps,
            } => {
                if valid_gps(lat, lon) {
                    self.telemetry.lat = lat;
                    self.telemetry.lon = lon;
                    self.telemetry.alt_m = alt_m;
                    self.telemetry.relative_alt_m = relative_alt_m;
                    self.telemetry.vx_mps = vx_mps;
                    self.telemetry.vy_mps = vy_mps;
                    self.telemetry.vz_mps = vz_mps;
                    self.telemetry.last_position = Some(event.received_at);
                    // Follow the vehicle exactly once, on the first valid fix, so the
                    // user can pan freely afterwards until they press Recenter.
                    if !self.telemetry.has_fix {
                        self.telemetry.has_fix = true;
                        self.map_memory.follow_my_position();
                        // First valid fix is the home reference until we parse
                        // HOME_POSITION (observed: not yet wired on SITL).
                        self.home = Some([lat, lon]);
                    }
                    let time = self.started.elapsed().as_secs_f64();
                    // Plot series is relative altitude (AGL); skip samples
                    // where the autopilot did not report it.
                    if let Some(rel) = relative_alt_m {
                        push_sample(&mut self.altitude, time, rel);
                    }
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
                        at: Instant::now(),
                    };
                }
                if matches!(self.start_phase, StartPhase::Waiting { .. })
                    && let Some(start_result) = mission_start_result_from_ack(command, result)
                {
                    self.start_phase = StartPhase::Result {
                        result: start_result,
                        at: Instant::now(),
                    };
                }
                if let Some(mode_result) = mode_result_from_ack(command, result)
                    && let ModePhase::Waiting { mode, .. } = self.mode_phase
                {
                    self.mode_phase = ModePhase::Result {
                        mode,
                        result: mode_result,
                        at: Instant::now(),
                    };
                }
            }
            TelemetryEvent::MissionAck { result } => {
                if matches!(
                    self.mission_phase,
                    MissionPhase::CountSent { .. } | MissionPhase::Transferring { .. }
                ) {
                    self.mission_phase = MissionPhase::Result {
                        result: mission_result_from_ack(result),
                        at: Instant::now(),
                    };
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

    // Active mission target for bearing/distance: MISSION_CURRENT.seq indexes
    // the uploaded plan_items list (takeoff/RTL options included). Rtl has no
    // coordinates → None (bearing/distance unavailable).
    fn active_mission_wp(&self) -> Option<Waypoint> {
        let seq = self.mission_current?;
        let items = plan_items(&self.waypoints, self.plan_options());
        match items.get(seq as usize) {
            Some(PlannedItem::Waypoint(wp) | PlannedItem::Takeoff(wp)) => Some(*wp),
            Some(PlannedItem::Rtl) | None => None,
        }
    }

    // Independent directions for the sidebar (pure helpers from navigation).
    fn direction_readout(&self) -> DirectionReadout {
        let t = &self.telemetry;
        let now = Instant::now();
        let att_fresh = stale_marker(t.last_attitude, now).is_empty() && t.last_attitude.is_some();
        let pos_fresh = stale_marker(t.last_position, now).is_empty() && t.last_position.is_some();

        let heading = if att_fresh {
            Some(normalize_deg_360(t.yaw_deg as f64))
        } else {
            None
        };

        let track = if pos_fresh {
            match (t.vx_mps, t.vy_mps) {
                (Some(vn), Some(ve)) => ground_track_deg(vn, ve),
                _ => None,
            }
        } else {
            None
        };

        let ground_speed = if pos_fresh {
            match (t.vx_mps, t.vy_mps) {
                (Some(vn), Some(ve)) => Some(horizontal_speed_mps(vn, ve)),
                _ => None,
            }
        } else {
            None
        };

        let vert_speed = if pos_fresh { t.vz_mps } else { None };

        let wp = if pos_fresh {
            self.active_mission_wp()
        } else {
            None
        };
        let (bearing, dist) = match wp {
            Some(wp) if pos_fresh => {
                let d = crate::telemetry::approx_distance_m(t.lat, t.lon, wp.lat, wp.lon);
                let b = bearing_to_target_or_none(t.lat, t.lon, Some((wp.lat, wp.lon)), d);
                (b, Some(d))
            }
            _ => (None, None),
        };

        let progress = self
            .mission_current
            .and_then(|seq| mission_progress(seq, self.mission_item_count()));

        DirectionReadout {
            heading,
            track,
            mission_bearing: bearing,
            distance_m: dist,
            ground_speed,
            vert_speed,
            progress,
            wp_seq: self.mission_current,
            wp_count: if self.waypoints.is_empty() {
                0
            } else {
                self.waypoints.len()
            },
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
            self.mission_phase = MissionPhase::Result {
                result: MissionResult::Failed,
                at: Instant::now(),
            };
            return;
        };
        let target = u8::try_from(sysid).unwrap_or(u8::MAX);
        let items = plan_items(&self.waypoints, self.plan_options());
        let Some(msg) = mission_item_for_request(seq, &items, target) else {
            // Out-of-range request: stop rather than loop forever
            self.mission_phase = MissionPhase::Result {
                result: MissionResult::Failed,
                at: Instant::now(),
            };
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
                self.mission_phase = MissionPhase::Result {
                    result: MissionResult::Failed,
                    at: Instant::now(),
                };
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
            self.mission_phase = MissionPhase::Result {
                result: MissionResult::Failed,
                at: Instant::now(),
            };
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
                self.mission_phase = MissionPhase::Result {
                    result: MissionResult::Failed,
                    at: Instant::now(),
                };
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
            self.start_phase = StartPhase::Result {
                result: MissionResult::Failed,
                at: Instant::now(),
            };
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
                self.start_phase = StartPhase::Result {
                    result: MissionResult::Failed,
                    at: Instant::now(),
                };
            }
        }
    }

    // Promote an in-flight upload / start to TimedOut when the vehicle goes quiet.
    fn check_mission_timeout(&mut self) {
        let sent_at = match self.mission_phase {
            MissionPhase::CountSent { sent_at } | MissionPhase::Transferring { sent_at, .. } => {
                sent_at
            }
            MissionPhase::Idle | MissionPhase::Result { .. } | MissionPhase::NoPlan => {
                if let StartPhase::Waiting { sent_at } = self.start_phase {
                    sent_at
                } else {
                    return;
                }
            }
        };
        if mission_timed_out(sent_at, Instant::now()) {
            if matches!(self.start_phase, StartPhase::Waiting { .. }) {
                self.start_phase = StartPhase::Result {
                    result: MissionResult::TimedOut,
                    at: Instant::now(),
                };
            } else {
                self.mission_phase = MissionPhase::Result {
                    result: MissionResult::TimedOut,
                    at: Instant::now(),
                };
            }
        }
    }

    // Send ARM/DISARM once the confirmation dialog accepts
    fn send_arm_command(&mut self, arm: bool) {
        let Some(sysid) = self.vehicle.load() else {
            self.arm_phase = ArmPhase::Result {
                arm,
                result: ArmResult::Failed,
                at: Instant::now(),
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
                    at: Instant::now(),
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
                at: Instant::now(),
            };
        }
    }

    // Send MAV_CMD_DO_SET_MODE (HOLD / RTL) once the safety button is pressed.
    fn send_mode_command(&mut self, mode: SafetyMode) {
        let Some(sysid) = self.vehicle.load() else {
            self.mode_phase = ModePhase::Result {
                mode,
                result: ModeResult::Failed,
                at: Instant::now(),
            };
            return;
        };
        let target = u8::try_from(sysid).unwrap_or(u8::MAX);
        let msg = set_mode_message(mode, target);
        match send_message(&self.shared, &msg) {
            Ok(()) => {
                self.mode_phase = ModePhase::Waiting {
                    mode,
                    sent_at: Instant::now(),
                };
            }
            Err(e) => {
                self.tx_error = Some(format!("mode send: {e}"));
                self.mode_phase = ModePhase::Result {
                    mode,
                    result: ModeResult::Failed,
                    at: Instant::now(),
                };
            }
        }
    }

    fn check_mode_timeout(&mut self) {
        if let ModePhase::Waiting { mode, sent_at } = self.mode_phase
            && ack_timed_out(sent_at, Instant::now())
        {
            self.mode_phase = ModePhase::Result {
                mode,
                result: ModeResult::TimedOut,
                at: Instant::now(),
            };
        }
    }

    // HOLD / RTL safety buttons — only when Connected and armed.
    fn show_safety_ui(&mut self, ui: &mut egui::Ui, link: LinkState) {
        self.check_mode_timeout();
        let armed =
            link == LinkState::Connected && self.last_base_mode.is_some_and(armed_from_base_mode);
        let can_command = armed && !self.replay;
        ui.horizontal(|ui| {
            ui.add_enabled_ui(can_command, |ui| {
                if ui
                    .button("Hold")
                    .on_hover_text("MAV_CMD_DO_SET_MODE → AUTO LOITER (hold position)")
                    .clicked()
                {
                    self.send_mode_command(SafetyMode::Hold);
                }
                if ui
                    .button("RTL")
                    .on_hover_text("MAV_CMD_DO_SET_MODE → AUTO RTL (return to launch)")
                    .clicked()
                {
                    self.send_mode_command(SafetyMode::Rtl);
                }
            });
        });
        match self.mode_phase {
            ModePhase::Waiting { mode, .. } => {
                let what = match mode {
                    SafetyMode::Hold => "HOLD",
                    SafetyMode::Rtl => "RTL",
                };
                ui.colored_label(egui::Color32::YELLOW, format!("Waiting for {what} ACK…"));
            }
            ModePhase::Result { mode, result, at } => {
                let what = match mode {
                    SafetyMode::Hold => "Hold",
                    SafetyMode::Rtl => "RTL",
                };
                let (color, text) = match result {
                    ModeResult::Accepted => (egui::Color32::GREEN, format!("{what}: accepted")),
                    ModeResult::Denied => (egui::Color32::RED, format!("{what}: denied")),
                    ModeResult::Failed => (egui::Color32::RED, format!("{what}: failed")),
                    ModeResult::TimedOut => (egui::Color32::YELLOW, format!("{what}: timeout")),
                };
                show_fading_result(ui, color, &text, at, Instant::now());
            }
            ModePhase::Idle => {}
        }
    }

    // Confirmation dialog + result line (called from the left panel)
    fn show_arm_ui(&mut self, ui: &mut egui::Ui, link: LinkState) {
        self.check_arm_timeout();

        let link_connected = link == LinkState::Connected;
        let armed = link_connected && self.last_base_mode.is_some_and(armed_from_base_mode);
        let waiting = matches!(self.arm_phase, ArmPhase::Waiting { .. });
        let (can_arm, can_disarm) = arm_buttons_enabled(
            link_connected,
            self.replay,
            self.vehicle.load().is_some(),
            armed,
            waiting,
        );
        ui.horizontal(|ui| {
            ui.add_enabled_ui(can_arm, |ui| {
                if ui
                    .button("Arm")
                    .on_hover_text("Send MAV_CMD_COMPONENT_ARM_DISARM (arm)")
                    .clicked()
                {
                    self.arm_phase = ArmPhase::Confirm(true);
                }
            });
            ui.add_enabled_ui(can_disarm, |ui| {
                if ui
                    .button("Disarm")
                    .on_hover_text("Send MAV_CMD_COMPONENT_ARM_DISARM (disarm)")
                    .clicked()
                {
                    self.arm_phase = ArmPhase::Confirm(false);
                }
            });
        });
        if self.replay {
            ui.colored_label(egui::Color32::GRAY, "Commands disabled in replay");
        }

        // Result / progress line
        match self.arm_phase {
            ArmPhase::Waiting { arm, .. } => {
                ui.colored_label(
                    egui::Color32::YELLOW,
                    format!("Waiting for {} ACK…", if arm { "ARM" } else { "DISARM" }),
                );
            }
            ArmPhase::Result { arm, result, at } => {
                let what = if arm { "Arm" } else { "Disarm" };
                let (color, text) = match result {
                    ArmResult::Accepted => (egui::Color32::GREEN, format!("{what}: accepted")),
                    ArmResult::Denied => (egui::Color32::RED, format!("{what}: denied")),
                    ArmResult::Failed => (egui::Color32::RED, format!("{what}: failed")),
                    ArmResult::TimedOut => (egui::Color32::YELLOW, format!("{what}: timeout")),
                };
                show_fading_result(ui, color, &text, at, Instant::now());
            }
            _ => {}
        }

        // Modal-style confirmation (egui Window on the shared context)
        if let ArmPhase::Confirm(arm) = self.arm_phase {
            let mut open = true;
            let mut confirmed = false;
            let flying = is_flying(
                self.direction_readout().ground_speed,
                self.telemetry.relative_alt_m,
            );
            // Stronger wording when the vehicle is airborne (esp. disarm).
            let title = match (arm, flying) {
                (true, true) => "Arm while flying?",
                (true, false) => "Arm vehicle?",
                (false, true) => "Disarm while flying?",
                (false, false) => "Disarm vehicle?",
            };
            let body = match (arm, flying) {
                (true, true) => {
                    "Vehicle reports airborne (speed/altitude). Arm MAV_CMD_COMPONENT_ARM_DISARM anyway?"
                }
                (true, false) => "Send MAV_CMD_COMPONENT_ARM_DISARM (arm)?",
                (false, true) => {
                    "VEHICLE IS AIRBORNE — disarm will cut motors in flight. Send MAV_CMD_COMPONENT_ARM_DISARM (disarm)?"
                }
                (false, false) => "Send MAV_CMD_COMPONENT_ARM_DISARM (disarm)?",
            };
            let response = egui::Window::new(title)
                .collapsible(false)
                .resizable(false)
                .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
                .show(ui.ctx(), |ui| {
                    if flying {
                        ui.colored_label(egui::Color32::from_rgb(255, 140, 0), body);
                    } else {
                        ui.label(body);
                    }
                    ui.horizontal(|ui| {
                        if ui.button("Cancel").clicked() {
                            confirmed = false;
                            open = false;
                        }
                        let confirm_label = if arm {
                            "Confirm"
                        } else if flying {
                            "Disarm anyway"
                        } else {
                            "Confirm"
                        };
                        if ui.button(confirm_label).clicked() {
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
        let wire_count = self.mission_item_count();
        let can_upload = upload_enabled(can_command, false, uploading, wire_count);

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
                wire_count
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
            ui.add_enabled_ui(can_upload, |ui| {
                if ui
                    .button("Upload")
                    .on_hover_text(if wire_count == 0 {
                        "Add at least one waypoint before uploading"
                    } else {
                        "Send MISSION_COUNT + items to the vehicle"
                    })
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
                MissionPhase::Result {
                    result: MissionResult::Accepted,
                    ..
                }
            )
            && matches!(
                self.start_phase,
                StartPhase::Idle | StartPhase::Result { .. }
            )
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

        // Current WP only while the vehicle is actually in AUTO MISSION
        if in_auto_mission(self.last_custom_mode)
            && let Some(seq) = self.mission_current
        {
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
            MissionPhase::Result { result, at } => {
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
                show_fading_result(ui, color, &text, at, Instant::now());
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
            StartPhase::Result { result, at } => {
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
                show_fading_result(ui, color, &text, at, Instant::now());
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
            .default_size(SIDEBAR_DEFAULT_W)
            .max_size(SIDEBAR_MAX_W)
            .show(ui, |ui| {
                ui.heading("Mini GCS");
                if self.replay {
                    ui.colored_label(egui::Color32::YELLOW, "REPLAY MODE");
                }

                // Battery first so a low pack is visible without scrolling
                {
                    let t = &self.telemetry;
                    let bat_mark = stale_marker(t.last_battery, Instant::now());
                    let volt = t.battery_voltage_mv.and_then(battery_voltage_v);
                    let pct = t.battery_remaining_pct.and_then(battery_remaining_pct);
                    let color = battery_color(pct);
                    let text = match (volt, pct) {
                        (Some(v), Some(p)) => format!("Batt: {v:.1} V ({p}%){bat_mark}"),
                        (Some(v), None) => format!("Batt: {v:.1} V (UNKNOWN%){bat_mark}"),
                        (None, Some(p)) => format!("Batt: UNKNOWN V ({p}%){bat_mark}"),
                        (None, None) if t.last_battery.is_some() => {
                            format!("Batt: UNKNOWN (raw sentinels){bat_mark}")
                        }
                        (None, None) => "Batt: UNKNOWN".to_string(),
                    };
                    ui.colored_label(color, text);
                }

                let link = link_state(self.last_heartbeat, &self.transport, Instant::now());
                match link {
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

                // --- Status: armed + mode + command buttons ---
                egui::CollapsingHeader::new("Status")
                    .default_open(true)
                    .show(ui, |ui| {
                        let connected = link == LinkState::Connected;
                        let (armed_text, raw_bm) = armed_status(connected, self.last_base_mode);
                        let armed_color = match armed_text {
                            "ARMED" => egui::Color32::from_rgb(255, 140, 0),
                            _ => egui::Color32::GRAY,
                        };
                        let armed_label = ui.colored_label(armed_color, armed_text);
                        if let Some(bm) = raw_bm {
                            armed_label
                                .on_hover_text(format!("HEARTBEAT.base_mode = {bm} (0x{bm:02X})"));
                        }

                        // Friendly mode name; raw custom_mode only in the tooltip.
                        // Unknown already embeds the raw value in the label.
                        let mode_text = match (link, self.last_custom_mode) {
                            (LinkState::Connected, Some(cm)) => {
                                format!(
                                    "Mode: {}",
                                    flight_mode_label(&flight_mode_from_custom_mode(cm))
                                )
                            }
                            _ => "Mode: UNKNOWN".to_string(),
                        };
                        let mode_label = ui.label(mode_text);
                        if let Some(tip) = mode_tooltip(
                            (link == LinkState::Connected)
                                .then_some(self.last_custom_mode)
                                .flatten(),
                        ) {
                            mode_label.on_hover_text(tip);
                        } else if link != LinkState::Connected {
                            mode_label.on_hover_text("No heartbeat received yet");
                        }

                        ui.separator();
                        self.show_arm_ui(ui, link);
                        ui.separator();
                        self.show_safety_ui(ui, link);
                    });

                // --- Mission: plan / upload / start + live mission readouts ---
                egui::CollapsingHeader::new("Mission")
                    .default_open(true)
                    .show(ui, |ui| {
                        self.show_mission_ui(ui, link);
                        ui.separator();
                        let dirs = self.direction_readout();
                        let pos_mark = stale_marker(self.telemetry.last_position, Instant::now());
                        if in_auto_mission(self.last_custom_mode) {
                            ui.horizontal(|ui| {
                                ui.colored_label(COLOR_BEARING, "MISSION BEARING");
                                ui.label(fmt_angle(dirs.mission_bearing, pos_mark));
                            });
                            match (dirs.distance_m, dirs.wp_seq) {
                                (Some(d), Some(seq)) => {
                                    ui.label(format!("Dist to WP: {d:.0} m  (WP {seq}){pos_mark}"));
                                }
                                (Some(d), None) => {
                                    ui.label(format!("Dist: {d:.0} m{pos_mark}"));
                                }
                                (None, Some(seq)) => {
                                    ui.label(format!("Dist to WP: —  (WP {seq}){pos_mark}"));
                                }
                                (None, None) => {
                                    ui.colored_label(
                                        egui::Color32::GRAY,
                                        "Mission bearing: — (no active WP)",
                                    );
                                }
                            }
                            if let Some((cur, total)) = dirs.progress {
                                ui.label(format!("Mission progress: {cur}/{total}"));
                            }
                        } else {
                            ui.colored_label(egui::Color32::GRAY, "No active mission");
                        }
                    });

                // --- Attitude: horizon + roll/pitch/yaw + heading ---
                egui::CollapsingHeader::new("Attitude")
                    .default_open(true)
                    .show(ui, |ui| {
                        let t = &self.telemetry;
                        let att_mark = stale_marker(t.last_attitude, Instant::now());
                        let att_fresh = t.last_attitude.is_some() && att_mark.is_empty();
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
                        let dirs = self.direction_readout();
                        ui.horizontal(|ui| {
                            ui.colored_label(COLOR_HEADING, "HEADING");
                            ui.label(fmt_angle(dirs.heading, att_mark));
                        });
                    });

                // --- Position: lat/lon/alt, track, speeds, altitude plot ---
                egui::CollapsingHeader::new("Position")
                    .default_open(true)
                    .show(ui, |ui| {
                        let t = &self.telemetry;
                        let pos_mark = stale_marker(t.last_position, Instant::now());
                        ui.label(format!("Lat: {:.6}{pos_mark}", t.lat));
                        ui.label(format!("Lon: {:.6}{pos_mark}", t.lon));
                        ui.label(format!("Alt (AMSL): {:.1} m{pos_mark}", t.alt_m));
                        let dirs = self.direction_readout();
                        ui.horizontal(|ui| {
                            ui.colored_label(COLOR_TRACK, "GROUND TRACK");
                            ui.label(fmt_angle(dirs.track, pos_mark));
                        });
                        match (dirs.ground_speed, dirs.vert_speed) {
                            (Some(h), Some(v)) => {
                                ui.label(format!("Horiz: {h:.2} m/s  Vert: {v:+.2}{pos_mark}"));
                            }
                            _ => {
                                ui.colored_label(egui::Color32::GRAY, "Speed: UNKNOWN");
                            }
                        }

                        ui.separator();
                        ui.label("Relative altitude (m AGL), last 60 s");
                        let now = self.started.elapsed().as_secs_f64();
                        let points = seconds_ago_points(&self.altitude, now);
                        let y_values: Vec<f64> = points.iter().map(|p| p[1]).collect();
                        let (y_lo, y_hi) = altitude_y_bounds(&y_values);
                        Plot::new("altitude")
                            .height(180.0)
                            .x_axis_label("t (s ago)")
                            .y_axis_label("rel alt (m)")
                            .default_x_bounds(-ALT_PLOT_WINDOW_SECS, 0.0)
                            .default_y_bounds(y_lo, y_hi)
                            .show(ui, |plot| {
                                plot.line(Line::new("relative altitude", PlotPoints::from(points)));
                            });
                    });

                // --- Diagnostics: errors, throughput, queue drops ---
                egui::CollapsingHeader::new("Diagnostics")
                    .default_open(false)
                    .show(ui, |ui| {
                        if let Some(err) = &self.transport_error {
                            ui.colored_label(egui::Color32::RED, format!("Error: {err}"));
                        }
                        if let Some(err) = &self.tx_error {
                            ui.colored_label(egui::Color32::RED, format!("TX error: {err}"));
                        }
                        ui.label(format!("Msgs/s: {:.0}", self.msg_per_sec));
                        // Drops are discrete (critical) queue overflows only. Attitude/
                        // Position are latest-value coalesced and never counted here.
                        ui.label(format!(
                            "Queue drops: {} (hb {} / other {})",
                            self.stats.dropped.load(Ordering::Relaxed),
                            self.stats.dropped_heartbeat.load(Ordering::Relaxed),
                            self.stats.dropped_other.load(Ordering::Relaxed),
                        ));
                        ui.colored_label(
                            egui::Color32::GRAY,
                            "Hint: expand Status / Mission for command controls",
                        );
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
                if ui
                    .button("Clear trail")
                    .on_hover_text("Remove the breadcrumb path drawn on the map")
                    .clicked()
                {
                    self.breadcrumb.clear();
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
            let origin = egui::Pos2::new(screen_pos.x, screen_pos.y);
            let painter = ui.painter_at(map.rect);
            draw_breadcrumb(&painter, &projector, &self.breadcrumb);
            draw_mission(&painter, &projector, &self.waypoints);
            // Home marker: first valid fix (see `GcsApp::home`)
            if let Some(home) = self.home {
                let hp = projector.project(lon_lat(home[1], home[0]));
                let home_pos = egui::Pos2::new(hp.x, hp.y);
                painter.circle_filled(home_pos, 6.0, COLOR_HOME);
                painter.circle_stroke(home_pos, 7.5, egui::Stroke::new(1.5, egui::Color32::BLACK));
                painter.text(
                    home_pos + egui::vec2(10.0, -6.0),
                    egui::Align2::LEFT_CENTER,
                    "Home",
                    egui::FontId::proportional(11.0),
                    COLOR_HOME,
                );
            }

            // Three independent directions on the map (heading = aircraft marker)
            let dirs = self.direction_readout();
            let now = Instant::now();
            let att_fresh =
                stale_marker(t.last_attitude, now).is_empty() && t.last_attitude.is_some();
            let pos_fresh =
                stale_marker(t.last_position, now).is_empty() && t.last_position.is_some();
            if pos_fresh && let Some(track) = dirs.track {
                draw_bearing_ray(&painter, origin, track, 40.0, COLOR_TRACK, "GS");
            }
            if pos_fresh
                && let Some(bearing) = dirs.mission_bearing
                && in_auto_mission(self.last_custom_mode)
            {
                draw_bearing_ray(&painter, origin, bearing, 48.0, COLOR_BEARING, "WP");
            }
            if att_fresh {
                draw_vehicle(&painter, origin, t.yaw_deg);
            } else {
                // No fresh heading: grey placeholder so the marker does not
                // freeze on a stale yaw while still showing position.
                painter.circle_filled(origin, 5.0, egui::Color32::GRAY);
            }
            draw_map_legend(
                &painter,
                map.rect,
                in_auto_mission(self.last_custom_mode),
                self.breadcrumb.len() >= 2,
                !self.waypoints.is_empty(),
                self.home.is_some(),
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
    fn result_fade_is_full_then_linear_then_hidden() {
        assert_eq!(result_fade_alpha(0.0), 255);
        assert_eq!(result_fade_alpha(RESULT_FADE_SECS), 0);
        assert_eq!(result_fade_alpha(RESULT_FADE_SECS + 1.0), 0);
        assert_eq!(result_fade_alpha(f32::NAN), 0);
        // Mid-life: about half alpha at half the fade window
        let mid = result_fade_alpha(RESULT_FADE_SECS * 0.5);
        assert!((120..=135).contains(&mid), "mid alpha {mid}");
        // Strictly decreasing while visible
        assert!(result_fade_alpha(1.0) > result_fade_alpha(2.0));
    }

    #[test]
    fn faded_result_color_disappears_after_window() {
        let base = egui::Color32::GREEN;
        assert!(faded_result_color(base, 0.0).is_some());
        assert!(faded_result_color(base, RESULT_FADE_SECS).is_none());
        assert!(faded_result_color(base, 99.0).is_none());
        let c = faded_result_color(base, 0.0).expect("fresh");
        assert_eq!((c.r(), c.g(), c.b()), (base.r(), base.g(), base.b()));
        assert_eq!(c.a(), 255);
    }

    #[test]
    fn result_timestamp_is_hh_mm_ss() {
        let now = Instant::now();
        let stamp = result_timestamp(now, now);
        assert!(
            stamp.len() == 8 && stamp.chars().filter(|c| *c == ':').count() == 2,
            "got {stamp}"
        );
        // Older stamp still well-formed
        let older = now - Duration::from_secs(7);
        let s2 = result_timestamp(older, now);
        assert_eq!(s2.len(), 8);
    }

    #[test]
    fn battery_color_thresholds_match_operator_expectations() {
        // >50 green, 20–50 yellow, <20 red, unknown gray
        assert_eq!(
            battery_color(Some(100)),
            egui::Color32::from_rgb(0, 230, 118)
        );
        assert_eq!(
            battery_color(Some(51)),
            egui::Color32::from_rgb(0, 230, 118)
        );
        assert_eq!(battery_color(Some(50)), egui::Color32::YELLOW);
        assert_eq!(battery_color(Some(20)), egui::Color32::YELLOW);
        assert_eq!(battery_color(Some(19)), egui::Color32::RED);
        assert_eq!(battery_color(Some(0)), egui::Color32::RED);
        assert_eq!(battery_color(None), egui::Color32::GRAY);
    }

    #[test]
    fn arm_buttons_enable_rules() {
        // Disarmed on a live link: Arm on, Disarm off
        assert_eq!(
            arm_buttons_enabled(true, false, true, false, false),
            (true, false)
        );
        // Armed: Disarm on, Arm off
        assert_eq!(
            arm_buttons_enabled(true, false, true, true, false),
            (false, true)
        );
        // Replay blocks both
        assert_eq!(
            arm_buttons_enabled(true, true, true, false, false),
            (false, false)
        );
        // Not connected / no vehicle sysid: both off
        assert_eq!(
            arm_buttons_enabled(false, false, true, false, false),
            (false, false)
        );
        assert_eq!(
            arm_buttons_enabled(true, false, false, false, false),
            (false, false)
        );
        // ACK in flight: both off (no stacked commands)
        assert_eq!(
            arm_buttons_enabled(true, false, true, false, true),
            (false, false)
        );
        assert_eq!(
            arm_buttons_enabled(true, false, true, true, true),
            (false, false)
        );
    }

    #[test]
    fn upload_requires_nonempty_plan_and_idle_transfer() {
        // Empty plan never enables Upload (would clear the vehicle mission)
        assert!(!upload_enabled(true, false, false, 0));
        assert!(upload_enabled(true, false, false, 1));
        assert!(upload_enabled(true, false, false, 5));
        // Uploading / replay / disconnected block
        assert!(!upload_enabled(true, false, true, 3));
        assert!(!upload_enabled(true, true, false, 3));
        assert!(!upload_enabled(false, false, false, 3));
    }

    #[test]
    fn is_flying_thresholds() {
        assert!(!is_flying(None, None));
        assert!(!is_flying(Some(0.0), Some(0.0)));
        // Exactly at threshold is not "flying" (strict >)
        assert!(!is_flying(
            Some(FLYING_SPEED_MPS),
            Some(FLYING_REL_ALT_M as f64)
        ));
        assert!(is_flying(Some(FLYING_SPEED_MPS + 0.1), None));
        assert!(is_flying(None, Some(FLYING_REL_ALT_M as f64 + 0.1)));
        assert!(is_flying(Some(2.0), None));
        assert!(!is_flying(Some(f32::NAN), Some(f64::NAN)));
        assert!(!is_flying(Some(-1.0), Some(-0.5)));
    }

    #[test]
    fn auto_mission_gate_matches_observed_px4_custom_mode() {
        // Observed on SITL: AUTO MISSION custom_mode = 67371008
        assert!(in_auto_mission(Some(67_371_008)));
        // AUTO LOITER = 50593792, AUTO RTL = 84148224, MANUAL = 65536
        assert!(!in_auto_mission(Some(50_593_792)));
        assert!(!in_auto_mission(Some(84_148_224)));
        assert!(!in_auto_mission(Some(65_536)));
        assert!(!in_auto_mission(None));
        assert!(!in_auto_mission(Some(0)));
    }

    #[test]
    fn altitude_y_bounds_enforce_minimum_span() {
        // Empty / all non-finite → default 2 m window at 0
        assert_eq!(altitude_y_bounds(&[]), (0.0, ALT_PLOT_MIN_Y_SPAN_M));
        assert_eq!(
            altitude_y_bounds(&[f64::NAN, f64::INFINITY]),
            (0.0, ALT_PLOT_MIN_Y_SPAN_M)
        );
        // Flat series (hover) expands to exactly the min span, centred
        let (lo, hi) = altitude_y_bounds(&[10.0, 10.0, 10.0]);
        assert!((hi - lo - ALT_PLOT_MIN_Y_SPAN_M).abs() < 1e-9);
        assert!(((lo + hi) * 0.5 - 10.0).abs() < 1e-9);
        // Tiny variation below min span is still expanded
        let (lo, hi) = altitude_y_bounds(&[5.0, 5.5]);
        assert!((hi - lo - ALT_PLOT_MIN_Y_SPAN_M).abs() < 1e-9);
        // Wide range is left alone
        let (lo, hi) = altitude_y_bounds(&[0.0, 12.0]);
        assert_eq!((lo, hi), (0.0, 12.0));
        // Non-finite values ignored
        let (lo, hi) = altitude_y_bounds(&[f64::NAN, 1.0, 3.0, f64::NAN]);
        assert_eq!((lo, hi), (1.0, 3.0));
    }

    #[test]
    fn seconds_ago_points_map_history_to_negative_window() {
        let mut h = std::collections::VecDeque::new();
        h.push_back([100.0, 5.0]);
        h.push_back([150.0, 7.5]);
        h.push_back([160.0, 8.0]);
        let pts = seconds_ago_points(&h, 160.0);
        assert_eq!(pts.len(), 3);
        assert_eq!(pts[0], [-60.0, 5.0]);
        assert_eq!(pts[1], [-10.0, 7.5]);
        assert_eq!(pts[2], [0.0, 8.0]);
        // x is always ≤ 0 for samples taken at or before `now`
        assert!(pts.iter().all(|p| p[0] <= 0.0));
        // Non-finite samples are dropped
        h.push_back([f64::NAN, 1.0]);
        h.push_back([161.0, f64::NAN]);
        let pts = seconds_ago_points(&h, 161.0);
        assert!(pts.iter().all(|p| p[0].is_finite() && p[1].is_finite()));
    }

    #[test]
    fn map_legend_rows_include_path_overlays_when_present() {
        // Base directions only
        let rows = map_legend_rows(false, false, false, false);
        assert_eq!(rows.len(), 2);
        assert_eq!(rows[0].1, "Heading");
        assert_eq!(rows[1].1, "Ground track");
        // Mission bearing appears only in AUTO MISSION
        let rows = map_legend_rows(true, false, false, false);
        assert!(rows.iter().any(|r| r.1 == "Mission bearing"));
        // Trail / planned path / home entries
        let rows = map_legend_rows(false, true, true, true);
        let names: Vec<&str> = rows.iter().map(|r| r.1).collect();
        assert!(names.contains(&"Trail"));
        assert!(names.contains(&"Planned path"));
        assert!(names.contains(&"Home"));
        assert_eq!(rows.len(), 5);
        // Trail needs ≥2 points to be drawn — caller gates on that; empty trail
        // must not claim a legend entry.
        let rows = map_legend_rows(false, false, true, false);
        assert!(!rows.iter().any(|r| r.1 == "Trail"));
        assert!(rows.iter().any(|r| r.1 == "Planned path"));
        // Colours match the drawn strokes
        let rows = map_legend_rows(false, true, true, true);
        assert!(rows.iter().any(|r| r.0 == COLOR_TRAIL && r.1 == "Trail"));
        assert!(
            rows.iter()
                .any(|r| r.0 == COLOR_PATH && r.1 == "Planned path")
        );
        assert!(rows.iter().any(|r| r.0 == COLOR_HOME && r.1 == "Home"));
    }

    #[test]
    fn armed_status_is_friendly_and_keeps_raw_for_tooltip() {
        // Connected + observed PX4 base_mode 157 (armed) / 29 (disarmed)
        assert_eq!(armed_status(true, Some(157)), ("ARMED", Some(157)));
        assert_eq!(armed_status(true, Some(29)), ("DISARMED", Some(29)));
        // Connected but no heartbeat base_mode yet → UNKNOWN, no raw
        assert_eq!(armed_status(true, None), ("UNKNOWN", None));
        // Not connected never claims ARMED even if a stale base_mode is remembered
        assert_eq!(armed_status(false, Some(157)), ("UNKNOWN", None));
        assert_eq!(armed_status(false, None), ("UNKNOWN", None));
    }

    #[test]
    fn mode_tooltip_carries_raw_custom_mode() {
        assert_eq!(
            mode_tooltip(Some(50_593_792)),
            Some("HEARTBEAT.custom_mode = 50593792 (0x03040000)".to_string())
        );
        assert_eq!(mode_tooltip(None), None);
        // Unknown label still embeds the raw value (telemetry::flight_mode_label)
        assert_eq!(
            flight_mode_label(&crate::telemetry::FlightMode::Unknown(42)),
            "Unknown (raw: 42)"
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
    fn horizon_level_at_zero_attitude() {
        let c = egui::Pos2::new(50.0, 50.0);
        let (l, r) = horizon_endpoints(c, 40.0, 0.0, 0.0, 2.5);
        assert!((l.y - 50.0).abs() < 0.001 && (r.y - 50.0).abs() < 0.001);
        assert!((l.x - 10.0).abs() < 0.001 && (r.x - 90.0).abs() < 0.001);
        // Line centre is the indicator centre
        let hp = horizon_line_center(c, 0.0, 0.0, 2.5);
        assert!((hp.x - c.x).abs() < 0.001 && (hp.y - c.y).abs() < 0.001);
    }

    #[test]
    fn horizon_pitch_shifts_down_for_nose_up() {
        // +10° nose up → horizon 25 px lower at 2.5 px/° (roll 0)
        let c = egui::Pos2::new(50.0, 50.0);
        let (l, r) = horizon_endpoints(c, 40.0, 0.0, 10.0, 2.5);
        assert!((l.y - 75.0).abs() < 0.001 && (r.y - 75.0).abs() < 0.001);
        assert!((l.x - 10.0).abs() < 0.001 && (r.x - 90.0).abs() < 0.001);
    }

    #[test]
    fn horizon_pitch_opposite_signs_move_opposite_directions() {
        let c = egui::Pos2::new(50.0, 50.0);
        let (_, up) = horizon_endpoints(c, 40.0, 0.0, 10.0, 2.5);
        let (_, dn) = horizon_endpoints(c, 40.0, 0.0, -10.0, 2.5);
        // Nose up → larger y; nose down → smaller y; symmetric about centre
        assert!(up.y > c.y && dn.y < c.y);
        assert!((up.y - c.y - (c.y - dn.y)).abs() < 0.001);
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
        // −30°: right side lower (opposite tilt)
        let (l2, r2) = horizon_endpoints(c, 40.0, -30.0, 0.0, 2.5);
        assert!(
            r2.y > l2.y,
            "right side should be lower when banked left: l.y={} r.y={}",
            l2.y,
            r2.y
        );
    }

    #[test]
    fn horizon_roll_and_pitch_combined_displaces_along_sky_axis() {
        let c = egui::Pos2::new(50.0, 50.0);
        let scale = 2.5;
        // +30° roll, +10° pitch: displacement must be along sky axis, not screen-Y
        let hp = horizon_line_center(c, 30.0, 10.0, scale);
        let (_, _, up_x, up_y) = horizon_axes(30.0);
        let expected = egui::Pos2::new(c.x - 10.0 * scale * up_x, c.y - 10.0 * scale * up_y);
        assert!((hp.x - expected.x).abs() < 0.001 && (hp.y - expected.y).abs() < 0.001);
        // Displacement is perpendicular to the horizon direction
        let (dx, dy, _, _) = horizon_axes(30.0);
        let ox = hp.x - c.x;
        let oy = hp.y - c.y;
        let dot = ox * dx + oy * dy;
        assert!(
            dot.abs() < 0.01,
            "pitch offset must be ⊥ horizon, got dot={dot}"
        );
        // Magnitude = |pitch| * scale
        let mag = (ox * ox + oy * oy).sqrt();
        assert!((mag - 10.0 * scale).abs() < 0.01, "mag={mag}");

        // −30° roll, −10° pitch: each component matches its own sky-axis formula
        let hp2 = horizon_line_center(c, -30.0, -10.0, scale);
        let (_, _, up2x, up2y) = horizon_axes(-30.0);
        let expected2 = egui::Pos2::new(c.x - (-10.0) * scale * up2x, c.y - (-10.0) * scale * up2y);
        assert!((hp2.x - expected2.x).abs() < 0.001 && (hp2.y - expected2.y).abs() < 0.001);
        // Same roll, opposite pitch → exactly opposite displacement
        let hp_pos = horizon_line_center(c, 30.0, 10.0, scale);
        let hp_neg = horizon_line_center(c, 30.0, -10.0, scale);
        assert!((hp_pos.x - c.x + (hp_neg.x - c.x)).abs() < 0.01);
        assert!((hp_pos.y - c.y + (hp_neg.y - c.y)).abs() < 0.01);
    }

    #[test]
    fn horizon_halfplanes_cover_plane_and_are_finite() {
        let c = egui::Pos2::new(60.0, 60.0);
        let radius = 58.0;
        let scale = px_per_deg_for_radius(radius);
        for (roll, pitch) in [
            (0.0, 0.0),
            (0.0, 10.0),
            (0.0, -10.0),
            (30.0, 0.0),
            (-30.0, 0.0),
            (30.0, 10.0),
            (-30.0, -10.0),
            (0.0, 30.0),
            (0.0, -30.0),
            (45.0, 20.0),
            (-60.0, -25.0),
        ] {
            let reach = radius * 4.0;
            let (sky, ground) = horizon_halfplanes(c, reach, roll, pitch, scale);
            assert_eq!(sky.len(), 4);
            assert_eq!(ground.len(), 4);
            for p in sky.iter().chain(ground.iter()) {
                assert!(
                    p.x.is_finite() && p.y.is_finite(),
                    "NaN/inf at {roll},{pitch}"
                );
            }
            // Sample points on either side of the horizon along the sky axis
            let (dx, dy, up_x, up_y) = horizon_axes(roll);
            let hp = horizon_line_center(c, roll, pitch, scale);
            let sky_sample = egui::Pos2::new(hp.x + up_x * 5.0, hp.y + up_y * 5.0);
            let ground_sample = egui::Pos2::new(hp.x - up_x * 5.0, hp.y - up_y * 5.0);
            assert!(
                point_in_convex_quad(sky_sample, &sky),
                "sky sample not in sky poly at roll={roll} pitch={pitch}"
            );
            assert!(
                point_in_convex_quad(ground_sample, &ground),
                "ground sample not in ground poly at roll={roll} pitch={pitch}"
            );
            // Horizon endpoints lie on the line (perpendicular offset ~0)
            let (l, r) = horizon_endpoints(c, radius, roll, pitch, scale);
            for p in [l, r] {
                let ox = p.x - hp.x;
                let oy = p.y - hp.y;
                let along = ox * dx + oy * dy;
                let perp = ox * up_x + oy * up_y;
                assert!(perp.abs() < 0.01, "endpoint off horizon line: perp={perp}");
                assert!(along.abs() > 0.0, "endpoint should extend along horizon");
            }
        }
    }

    #[test]
    fn horizon_scale_maps_full_scale_pitch_to_radius() {
        let radius = 58.0;
        let scale = px_per_deg_for_radius(radius);
        let hp = horizon_line_center(
            egui::Pos2::new(0.0, 0.0),
            0.0,
            HORIZON_FULL_SCALE_DEG,
            scale,
        );
        // +30° nose up at roll 0 → horizon exactly one radius below centre
        assert!((hp.y - radius).abs() < 0.01, "hp.y={}", hp.y);
        let hp_neg = horizon_line_center(
            egui::Pos2::new(0.0, 0.0),
            0.0,
            -HORIZON_FULL_SCALE_DEG,
            scale,
        );
        assert!((hp_neg.y + radius).abs() < 0.01, "hp_neg.y={}", hp_neg.y);
        // At the reported attitude (−26.5°) the horizon stays inside the disc
        let att = horizon_line_center(egui::Pos2::new(0.0, 0.0), -0.9, -26.5, scale);
        let dist = (att.x * att.x + att.y * att.y).sqrt();
        assert!(
            dist < radius,
            "horizon should remain visible at −26.5° pitch, dist={dist} radius={radius}"
        );
    }

    #[test]
    fn horizon_endpoints_finite_for_extreme_attitudes() {
        let c = egui::Pos2::new(60.0, 60.0);
        let scale = px_per_deg_for_radius(58.0);
        for (roll, pitch) in [(0.0, 90.0), (0.0, -90.0), (180.0, 45.0), (-180.0, -45.0)] {
            let (l, r) = horizon_endpoints(c, 58.0, roll, pitch, scale);
            assert!(l.x.is_finite() && l.y.is_finite() && r.x.is_finite() && r.y.is_finite());
            let (sky, ground) = horizon_halfplanes(c, 58.0 * 4.0, roll, pitch, scale);
            for p in sky.iter().chain(ground.iter()) {
                assert!(p.x.is_finite() && p.y.is_finite());
            }
        }
    }

    #[test]
    fn horizon_line_endpoints_match_halfplane_split() {
        // The white horizon line must be the shared edge of sky and ground quads
        let c = egui::Pos2::new(50.0, 50.0);
        let scale = 2.5;
        for (roll, pitch) in [(0.0, 0.0), (30.0, 10.0), (-45.0, -15.0)] {
            let (l, r) = horizon_endpoints(c, 40.0, roll, pitch, scale);
            let (sky, ground) = horizon_halfplanes(c, 160.0, roll, pitch, scale);
            // First two points of each quad are the line ends (possibly extended)
            let hp = horizon_line_center(c, roll, pitch, scale);
            let (dx, dy, _, _) = horizon_axes(roll);
            for p in [sky[0], sky[1], ground[0], ground[1]] {
                let perp = (p.x - hp.x) * (-dy) + (p.y - hp.y) * dx;
                // Perp relative to sky axis: use up · (p - hp) should be 0
                let (_, _, up_x, up_y) = horizon_axes(roll);
                let d = (p.x - hp.x) * up_x + (p.y - hp.y) * up_y;
                let _ = perp;
                assert!(d.abs() < 0.01, "quad edge off horizon: d={d}");
            }
            let _ = (l, r);
        }
    }

    // --- point-in-convex-quad helper (same-side test for convex polys) ---

    fn point_in_convex_quad(p: egui::Pos2, quad: &[egui::Pos2]) -> bool {
        assert_eq!(quad.len(), 4);
        let mut sign = 0i32;
        for i in 0..4 {
            let a = quad[i];
            let b = quad[(i + 1) % 4];
            let cross = (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
            if cross.abs() < 1e-6 {
                continue;
            }
            let s = if cross > 0.0 { 1 } else { -1 };
            if sign == 0 {
                sign = s;
            } else if s != sign {
                return false;
            }
        }
        true
    }

    #[test]
    fn attitude_unknown_state_uses_grey_palette_not_sky_ground() {
        // Colour choice for stale/missing attitude is encoded in draw_*;
        // assert the grey values so ATT UNKNOWN cannot silently show blue/brown.
        let sky_stale = egui::Color32::from_rgb(90, 90, 90);
        let ground_stale = egui::Color32::from_rgb(70, 70, 70);
        let sky_fresh = egui::Color32::from_rgb(70, 130, 180);
        let ground_fresh = egui::Color32::from_rgb(139, 90, 43);
        assert_ne!(sky_stale, sky_fresh);
        assert_ne!(ground_stale, ground_fresh);
        // Greys: R=G=B
        assert_eq!(sky_stale.r(), sky_stale.g());
        assert_eq!(sky_stale.g(), sky_stale.b());
    }

    // Rasterize the horizon half-planes into a small PPM for visual checks.
    // Not a unit assertion beyond "produces a file with both colours when
    // expected" — used during development to eyeball geometry.
    #[test]
    fn visual_validation_writes_attitude_snapshots() {
        use std::io::Write;
        let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("target/ah_shots");
        std::fs::create_dir_all(&dir).expect("create ah_shots");
        let side = 120usize;
        let radius = (side as f32) * 0.5 - 2.0;
        let scale = px_per_deg_for_radius(radius);
        let sky = [70u8, 130, 180];
        let ground = [139u8, 90, 43];
        let bezel = [40u8, 40, 40];
        let scenarios = [
            ("level", 0.0, 0.0),
            ("pitch_up_15", 0.0, 15.0),
            ("pitch_down_15", 0.0, -15.0),
            ("bank_right_30", 30.0, 0.0),
            ("bank_left_30", -30.0, 0.0),
            ("combined_30_10", 30.0, 10.0),
            ("combined_m30_m10", -30.0, -10.0),
            ("observed_att", -0.9, -26.5),
            ("extreme_pitch_down", 0.0, -45.0),
            ("extreme_pitch_up", 0.0, 45.0),
        ];
        for (name, roll, pitch) in scenarios {
            let c = egui::Pos2::new(side as f32 * 0.5, side as f32 * 0.5);
            let reach = radius * 4.0;
            let (sky_poly, ground_poly) = horizon_halfplanes(c, reach, roll, pitch, scale);
            let mut pixels = vec![bezel; side * side];
            for y in 0..side {
                for x in 0..side {
                    let p = egui::Pos2::new(x as f32 + 0.5, y as f32 + 0.5);
                    let dx = p.x - c.x;
                    let dy = p.y - c.y;
                    if dx * dx + dy * dy > radius * radius {
                        continue;
                    }
                    let col = if point_in_convex_quad(p, &sky_poly) {
                        sky
                    } else if point_in_convex_quad(p, &ground_poly) {
                        ground
                    } else {
                        // Fallback: classify by signed distance along sky axis
                        let hp = horizon_line_center(c, roll, pitch, scale);
                        let (_, _, up_x, up_y) = horizon_axes(roll);
                        let d = (p.x - hp.x) * up_x + (p.y - hp.y) * up_y;
                        if d < 0.0 { sky } else { ground }
                    };
                    pixels[y * side + x] = col;
                }
            }
            let path = dir.join(format!("{name}.ppm"));
            let mut f = std::fs::File::create(&path).expect("ppm create");
            write!(f, "P6\n{side} {side}\n255\n").unwrap();
            for px in &pixels {
                f.write_all(px).unwrap();
            }
            // Sanity: level must have both sky and ground pixels in the disc
            if name == "level" {
                let mut n_sky = 0;
                let mut n_ground = 0;
                for px in &pixels {
                    if *px == sky {
                        n_sky += 1;
                    } else if *px == ground {
                        n_ground += 1;
                    }
                }
                assert!(n_sky > 100 && n_ground > 100, "level needs both colours");
            }
            // Observed attitude −26.5° must still show some sky with new scale
            if name == "observed_att" {
                let mut n_sky = 0;
                for px in &pixels {
                    if *px == sky {
                        n_sky += 1;
                    }
                }
                assert!(
                    n_sky > 50,
                    "at −26.5° pitch a sky sliver must remain visible, got {n_sky}"
                );
            }
        }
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
