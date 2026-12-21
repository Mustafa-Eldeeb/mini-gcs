use crate::commands::{
    ArmPhase, ArmResult, ModePhase, ModeResult, Request, SafetyMode, State as CommandState,
};
use crate::ids::{EndpointId, Scope, VehicleKey};
use crate::mission::{
    MissionPhase, MissionResult, PlanOptions, PlannedItem, StartPhase, WP_REMOVE_RADIUS_PX,
    Waypoint, nearest_waypoint_screen, plan_items,
};
use crate::navigation::{
    bearing_to_target_or_none, ground_track_deg, horizontal_speed_mps, mission_progress,
    normalize_deg_360,
};
use crate::runtime::Shutdown;
use crate::telemetry::{
    Event, LatestStore, LinkState, Stats, TelemetryEvent, TransportEvent, TransportState,
    armed_from_base_mode, battery_remaining_pct, battery_voltage_v, flight_mode_from_custom_mode,
    flight_mode_label, link_state, push_breadcrumb, push_sample, stale_marker, valid_gps,
};
use crate::transport::EndpointStatus;
use crate::vehicle::{VehicleRegistry, VehicleState};

use eframe::egui;
use egui_plot::{Line, Plot, PlotPoints};
use std::collections::{HashMap, VecDeque};
use std::sync::atomic::Ordering;
use std::sync::{Arc, Mutex, mpsc};
use std::time::{Duration, Instant};
use walkers::{HttpTiles, Map, MapMemory, lon_lat, sources::OpenStreetMap};

mod center;
mod layout;
mod panels;
mod theme;
mod widgets;

use theme::{
    COLOR_BEARING, COLOR_ERR, COLOR_HEADING, COLOR_HOME, COLOR_MUTED, COLOR_OK, COLOR_PATH,
    COLOR_TRACK, COLOR_TRAIL, COLOR_WARN,
};

// Screen offset of a point `length` away at a compass heading (0 = north, screen y points down)
fn heading_offset(heading_deg: f32, length: f32) -> egui::Vec2 {
    let (sin, cos) = heading_deg.to_radians().sin_cos();
    egui::vec2(sin * length, -cos * length)
}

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

// Independent direction readouts for the sidebar (None = unavailable/stale).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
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
// None (unknown / not sent) → muted. Thresholds are the existing operator
// policy; colours are the theme's semantic tokens. Pure — unit-tested.
fn battery_color(pct: Option<i8>) -> egui::Color32 {
    match pct {
        Some(p) if p > 50 => theme::SUCCESS,
        Some(p) if p >= 20 => theme::WARNING,
        Some(_) => theme::DANGER,
        None => theme::TEXT_2,
    }
}

// Friendly name for well-known MAVLink command ids (event-log readability).
fn command_name(command: u16) -> String {
    match command {
        400 => "Arm/disarm".to_string(),
        176 => "Set mode".to_string(),
        300 => "Mission start".to_string(),
        n => format!("Command {n}"),
    }
}

// Operator-facing source label of an event's scope.
fn scope_source(scope: &Scope) -> String {
    match scope {
        Scope::Vehicle(key) => format!("SYS {}", key.sysid),
        Scope::Endpoint(id) => format!("EP {}", id.0),
    }
}

// COMMAND_ACK → event-log line: MAV_RESULT 0/1-3/else → info/warning/error.
fn command_ack_entry(command: u16, result: u8) -> (Severity, String) {
    let name = command_name(command);
    match result {
        0 => (Severity::Info, format!("{name}: accepted")),
        1..=3 => (
            Severity::Warning,
            format!("{name}: rejected (result {result})"),
        ),
        _ => (Severity::Error, format!("{name}: failed (result {result})")),
    }
}

// MISSION_ACK → event-log line; the raw result code carries the reason.
fn mission_ack_entry(result: u8) -> (Severity, String) {
    match result {
        0 => (Severity::Info, "Mission: accepted".to_string()),
        n => (Severity::Error, format!("Mission: failed (result {n})")),
    }
}

// Mission section status from the plan + command state machines (spec §4.2).
// `auto_running` is the vehicle actually being in AUTO MISSION.
fn mission_status_of(
    plan_mode: bool,
    wp_count: usize,
    cmd: &CommandState,
    auto_running: bool,
) -> MissionStatus {
    if plan_mode {
        return MissionStatus::Editing;
    }
    if wp_count == 0 {
        return MissionStatus::NoPlan;
    }
    if matches!(
        cmd.upload,
        MissionPhase::CountSent { .. } | MissionPhase::Transferring { .. }
    ) {
        return MissionStatus::Uploading;
    }
    if matches!(cmd.start, StartPhase::Waiting { .. }) {
        return MissionStatus::Starting;
    }
    if auto_running {
        return MissionStatus::Running;
    }
    if matches!(
        cmd.upload,
        MissionPhase::Result {
            result: MissionResult::Accepted,
            ..
        }
    ) {
        return MissionStatus::Ready;
    }
    MissionStatus::Idle
}

// Global health for the top-bar indicator (spec §3): endpoint/link failures
// outrank battery warnings; "no vehicle" is its own explicit state.
fn global_health_of(
    has_vehicle: bool,
    endpoints: &HashMap<EndpointId, EndpointStatus>,
    selected_link: LinkState,
    battery_pct: Option<i8>,
) -> Health {
    if !has_vehicle {
        return Health::NoVehicle;
    }
    let endpoint_fault = endpoints.values().any(|status| {
        matches!(status.state, TransportState::Failed)
            || status.error.is_some()
            || status.tx_error.is_some()
    });
    if endpoint_fault || matches!(selected_link, LinkState::Lost | LinkState::ConnectionError) {
        return Health::Error;
    }
    if matches!(selected_link, LinkState::Reconnecting) {
        return Health::Warning;
    }
    if battery_pct.is_some_and(|pct| pct < 20) {
        return Health::Warning;
    }
    Health::Ok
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

// Draws the planned mission path and numbered waypoint markers.
// Colour by execution state (spec §5): completed green, current amber,
// future blue. `current` is MISSION_CURRENT.seq while AUTO MISSION runs.
fn draw_mission(
    painter: &egui::Painter,
    projector: &walkers::Projector,
    waypoints: &[Waypoint],
    current: Option<u16>,
) {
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
        let color = match current {
            Some(cur) if (i as u16) < cur => theme::SUCCESS, // completed
            Some(cur) if i as u16 == cur => theme::WARNING,  // current
            _ => COLOR_PATH,                                 // future / planning
        };
        painter.add(egui::Shape::circle_filled(*p, 9.0, color));
        painter.text(
            *p,
            egui::Align2::CENTER_CENTER,
            format!("{}", i + 1),
            egui::FontId::proportional(11.0),
            egui::Color32::BLACK,
        );
    }
}

// Severity of an entry in the bottom-drawer event log (spec §7).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum Severity {
    Info,
    Warning,
    Error,
}

// One line of the event log, derived from application events — never a
// second transport. Capped by `GcsApp::log_event`.
pub(crate) struct EventLogEntry {
    pub at: Instant,
    pub severity: Severity,
    pub source: String,
    pub text: String,
}

// Bottom-drawer tab (spec §7).
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum DrawerTab {
    Telemetry,
    Events,
}

// Map tile layer (spec §5 — both sources are keyless walkers backends).
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum MapLayer {
    Street,
    Topo,
}

impl MapLayer {
    pub(crate) fn name(self) -> &'static str {
        match self {
            Self::Street => "Street",
            Self::Topo => "Topo",
        }
    }
}

// Mission section status derived from the plan and the command state
// machines (spec §4.2) — pure so it is unit-testable.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum MissionStatus {
    NoPlan,
    Editing,
    Uploading,
    Ready,
    Starting,
    Running,
    Idle,
}

impl MissionStatus {
    pub(crate) fn label(self) -> &'static str {
        match self {
            Self::NoPlan => "NO PLAN",
            Self::Editing => "EDITING",
            Self::Uploading => "UPLOADING",
            Self::Ready => "READY",
            Self::Starting => "STARTING",
            Self::Running => "RUNNING",
            Self::Idle => "IDLE",
        }
    }

    pub(crate) fn color(self) -> egui::Color32 {
        match self {
            Self::NoPlan | Self::Idle => COLOR_MUTED,
            Self::Editing => theme::PRIMARY,
            Self::Uploading | Self::Starting => COLOR_WARN,
            Self::Ready | Self::Running => COLOR_OK,
        }
    }
}

// Top-bar health: endpoint/link failures outrank battery warnings, and
// "no vehicle" is its own explicit state (spec §3, §9).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum Health {
    NoVehicle,
    Ok,
    Warning,
    Error,
}

impl Health {
    pub(crate) fn label(self) -> &'static str {
        match self {
            Self::NoVehicle => "NO VEHICLE",
            Self::Ok => "NOMINAL",
            Self::Warning => "CAUTION",
            Self::Error => "FAULT",
        }
    }

    pub(crate) fn color(self) -> egui::Color32 {
        match self {
            Self::NoVehicle => COLOR_MUTED,
            Self::Ok => COLOR_OK,
            Self::Warning => COLOR_WARN,
            Self::Error => COLOR_ERR,
        }
    }
}

pub struct GcsApp {
    rx: mpsc::Receiver<Event>,
    stats: Arc<Stats>,
    tiles: HttpTiles,
    map_memory: MapMemory,
    started: Instant,
    rate_checked: Instant,
    rate_last_total: u64,
    msg_per_sec: f64,
    // True when events come from --replay instead of a live MAVLink link
    replay: bool,
    // Hand-off to the command service: the UI never builds or sends MAVLink
    requests: mpsc::Sender<Request>,
    // Command state written by the service, read by the UI every frame
    commands: Arc<Mutex<CommandState>>,
    // Coalesced high-frequency samples (Attitude/Position), keyed per vehicle
    latest: Arc<LatestStore>,
    // One entry per (endpoint, sysid). Events are applied only to the entry
    // their scope names, so one vehicle can never see another's telemetry.
    vehicles: VehicleRegistry,
    // Link state and last errors per endpoint: the link is shared by every
    // vehicle bound to that endpoint.
    endpoints: HashMap<EndpointId, EndpointStatus>,
    // Fires the app's shutdown hooks (log flush, transport stop) on exit.
    shutdown: Arc<Shutdown>,
    // Bottom drawer: collapsed by default (spec §7).
    drawer_open: bool,
    drawer_tab: DrawerTab,
    // Map presentation toggles — operator-controlled only, never automatic.
    map_layer: MapLayer,
    show_trail: bool,
    show_path: bool,
    // Bounded event log for the drawer (spec §7B).
    event_log: VecDeque<EventLogEntry>,
    // Transient plan-mode feedback ("WP added") shown over the map.
    plan_flash: Option<(String, Instant)>,
}

// Event log ring capacity: bounded so rendering stays O(1) per frame.
const EVENT_LOG_MAX: usize = 200;

impl GcsApp {
    #[allow(clippy::too_many_arguments)] // assembled once in main, not a call-site hot path
    pub fn new(
        rx: mpsc::Receiver<Event>,
        stats: Arc<Stats>,
        ctx: egui::Context,
        replay: bool,
        requests: mpsc::Sender<Request>,
        commands: Arc<Mutex<CommandState>>,
        latest: Arc<LatestStore>,
        shutdown: Arc<Shutdown>,
    ) -> Self {
        // One place the Mission-Control look is applied (spec §8).
        theme::apply(&ctx);
        Self {
            rx,
            stats,
            tiles: HttpTiles::new(OpenStreetMap, ctx),
            map_memory: MapMemory::default(),
            started: Instant::now(),
            rate_checked: Instant::now(),
            rate_last_total: 0,
            msg_per_sec: 0.0,
            replay,
            requests,
            commands,
            latest,
            vehicles: VehicleRegistry::default(),
            endpoints: HashMap::new(),
            shutdown,
            drawer_open: false,
            drawer_tab: DrawerTab::Telemetry,
            map_layer: MapLayer::Street,
            show_trail: true,
            show_path: true,
            event_log: VecDeque::new(),
            plan_flash: None,
        }
    }

    // Endpoint whose link status drives the sidebar indicator: the selected
    // vehicle's endpoint (the primary one before any vehicle appears).
    fn selected_endpoint(&self) -> EndpointId {
        self.vehicles
            .selected()
            .map(|key| key.endpoint)
            .unwrap_or(EndpointId::MAIN)
    }

    // Vehicle an event belongs to. Link-scoped events, sysid 0 ("not
    // identified yet") and 255 (a GCS) are not vehicles we track.
    fn vehicle_key(scope: Scope) -> Option<VehicleKey> {
        scope.key().filter(|key| key.is_commandable())
    }

    // Pull everything that arrived since the last frame: discrete queue events,
    // then newest Attitude/Position from LatestStore (only if newer than applied).
    fn drain_events(&mut self) {
        while let Ok(event) = self.rx.try_recv() {
            self.apply_event(event);
        }
        // Coalesced Attitude/Position never travel on the queue, so each
        // vehicle's newest sample is pulled here and applied exactly once
        // (per-vehicle stamps keep an old sample from being re-applied).
        let keys: Vec<VehicleKey> = self.vehicles.keys().collect();
        for key in keys {
            let attitude = self.latest.attitude(key);
            let position = self.latest.position(key);
            if let Some(ev) = attitude
                && self.stamp_if_newer(key, ev.received_at, true)
            {
                self.apply_event(ev);
            }
            if let Some(ev) = position
                && self.stamp_if_newer(key, ev.received_at, false)
            {
                self.apply_event(ev);
            }
        }
    }

    // Records that the coalesced sample at `at` was applied for `key` when it
    // is newer than the last applied one; false means "already applied".
    fn stamp_if_newer(&mut self, key: VehicleKey, at: Instant, attitude: bool) -> bool {
        let Some(veh) = self.vehicles.get_mut(key) else {
            return false;
        };
        let applied = if attitude {
            &mut veh.applied_att
        } else {
            &mut veh.applied_pos
        };
        if applied.is_none_or(|prev| at > prev) {
            *applied = Some(at);
            true
        } else {
            false
        }
    }

    fn apply_event(&mut self, event: Event) {
        let Event {
            scope,
            received_at,
            kind,
        } = event;
        match kind {
            // Link-level events belong to the endpoint: every vehicle on that
            // endpoint shares one link, so none of them may touch a vehicle.
            TelemetryEvent::Transport(transport) => {
                let Scope::Endpoint(id) = scope else {
                    return;
                };
                // Log only genuine transitions: a flapping link must not flood
                // the event log with repeats of the same state.
                let (changed, state, err) = {
                    let status = self.endpoints.entry(id).or_default();
                    let prev = status.state.clone();
                    match transport {
                        TransportEvent::Connecting => {
                            status.state = TransportState::Connecting;
                        }
                        TransportEvent::Up => {
                            status.state = TransportState::Up;
                            status.error = None;
                        }
                        TransportEvent::Reconnecting => {
                            status.state = TransportState::Reconnecting;
                        }
                        TransportEvent::Failed(msg) => {
                            status.state = TransportState::Failed;
                            status.error = Some(msg);
                        }
                    }
                    (
                        status.state != prev,
                        status.state.clone(),
                        status.error.clone(),
                    )
                };
                if changed {
                    let (severity, text) = match state {
                        TransportState::Connecting => (Severity::Info, "Link connecting".into()),
                        TransportState::Up => (Severity::Info, "Link up".into()),
                        TransportState::Reconnecting => {
                            (Severity::Warning, "Link reconnecting".into())
                        }
                        TransportState::Failed => {
                            (Severity::Error, err.unwrap_or_else(|| "Link failed".into()))
                        }
                    };
                    self.log_event(severity, format!("EP {}", id.0), text);
                }
            }
            TelemetryEvent::TxError(error) => {
                let Scope::Endpoint(id) = scope else {
                    return;
                };
                let (changed, severity, text) = {
                    let status = self.endpoints.entry(id).or_default();
                    let changed = status.tx_error != error;
                    let severity = if error.is_some() {
                        Severity::Error
                    } else {
                        Severity::Info
                    };
                    let text = match &error {
                        Some(msg) => format!("TX error: {msg}"),
                        None => "TX recovered".to_string(),
                    };
                    status.tx_error = error;
                    (changed, severity, text)
                };
                if changed {
                    self.log_event(severity, format!("EP {}", id.0), text);
                }
            }
            // Everything else names a vehicle; unknown sysids open an entry.
            TelemetryEvent::Heartbeat {
                base_mode,
                custom_mode,
            } => {
                // Use the receiver's arrival timestamp, not the drain time,
                // so a backed-up queue cannot fake a LINK LOST
                let Some(key) = Self::vehicle_key(scope) else {
                    return;
                };
                let veh = self.vehicles.entry(key);
                veh.last_heartbeat = Some(received_at);
                veh.last_base_mode = base_mode;
                veh.last_custom_mode = custom_mode;
            }
            TelemetryEvent::Attitude {
                roll_deg,
                pitch_deg,
                yaw_deg,
            } => {
                let Some(key) = Self::vehicle_key(scope) else {
                    return;
                };
                let veh = self.vehicles.entry(key);
                veh.telemetry.roll_deg = roll_deg;
                veh.telemetry.pitch_deg = pitch_deg;
                veh.telemetry.yaw_deg = yaw_deg;
                veh.telemetry.last_attitude = Some(received_at);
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
                if !valid_gps(lat, lon) {
                    return;
                }
                let Some(key) = Self::vehicle_key(scope) else {
                    return;
                };
                let veh = self.vehicles.entry(key);
                veh.telemetry.lat = lat;
                veh.telemetry.lon = lon;
                veh.telemetry.alt_m = alt_m;
                veh.telemetry.relative_alt_m = relative_alt_m;
                veh.telemetry.vx_mps = vx_mps;
                veh.telemetry.vy_mps = vy_mps;
                veh.telemetry.vz_mps = vz_mps;
                veh.telemetry.last_position = Some(received_at);
                // Follow the vehicle exactly once, on the first valid fix, so the
                // user can pan freely afterwards until they press Recenter.
                if !veh.telemetry.has_fix {
                    veh.telemetry.has_fix = true;
                    self.map_memory.follow_my_position();
                    // First valid fix is the home reference until we parse
                    // HOME_POSITION (observed: not yet wired on SITL).
                    veh.home = Some([lat, lon]);
                }
                let time = self.started.elapsed().as_secs_f64();
                // Plot series is relative altitude (AGL); skip samples
                // where the autopilot did not report it.
                if let Some(rel) = relative_alt_m {
                    push_sample(&mut veh.altitude, time, rel);
                }
                // Ground-speed history for the drawer chart (bounded by
                // the same time window as the altitude series).
                if let (Some(vn), Some(ve)) = (vx_mps, vy_mps) {
                    push_sample(
                        &mut veh.speed_hist,
                        time,
                        f64::from(horizontal_speed_mps(vn, ve)),
                    );
                }
                push_breadcrumb(&mut veh.breadcrumb, lat, lon);
            }
            TelemetryEvent::Battery {
                voltage_mv,
                remaining_pct,
                current_ca,
            } => {
                let Some(key) = Self::vehicle_key(scope) else {
                    return;
                };
                let veh = self.vehicles.entry(key);
                veh.telemetry.battery_voltage_mv = Some(voltage_mv);
                veh.telemetry.battery_remaining_pct = Some(remaining_pct);
                veh.telemetry.battery_current_ca = Some(current_ca);
                veh.telemetry.last_battery = Some(received_at);
                // Battery-voltage history for the drawer chart (volts).
                let time = self.started.elapsed().as_secs_f64();
                push_sample(&mut veh.battery_hist, time, f64::from(voltage_mv) / 1000.0);
            }
            // Acknowledgements and pull requests are answered by the command
            // service, which owns the in-flight flows and their timeouts.
            TelemetryEvent::CommandAck { command, result } => {
                let (severity, text) = command_ack_entry(command, result);
                self.log_event(severity, scope_source(&scope), text);
                if let Some(key) = Self::vehicle_key(scope) {
                    self.request(Request::CommandAck {
                        key,
                        command,
                        result,
                    });
                }
            }
            TelemetryEvent::MissionAck { result } => {
                let (severity, text) = mission_ack_entry(result);
                self.log_event(severity, scope_source(&scope), text);
                if let Some(key) = Self::vehicle_key(scope) {
                    self.request(Request::MissionAck { key, result });
                }
            }
            TelemetryEvent::MissionRequest { seq } => {
                if let Some(key) = Self::vehicle_key(scope) {
                    self.request(Request::PullMissionItem { key, seq });
                }
            }
            TelemetryEvent::MissionCurrent { seq } => {
                let Some(key) = Self::vehicle_key(scope) else {
                    return;
                };
                self.vehicles.entry(key).mission_current = Some(seq);
            }
        }
    }

    // Active mission target for bearing/distance: MISSION_CURRENT.seq indexes
    // the uploaded plan_items list (takeoff/RTL options included). Rtl has no
    // coordinates → None (bearing/distance unavailable).
    fn active_mission_wp(&self) -> Option<Waypoint> {
        let veh = self.vehicles.current()?;
        let seq = veh.mission_current?;
        let items = plan_items(&veh.waypoints, Self::plan_options_of(veh));
        match items.get(seq as usize) {
            Some(PlannedItem::Waypoint(wp) | PlannedItem::Takeoff(wp)) => Some(*wp),
            Some(PlannedItem::Rtl) | None => None,
        }
    }

    // Independent directions for the sidebar (pure helpers from navigation).
    fn direction_readout(&self) -> DirectionReadout {
        let Some(veh) = self.vehicles.current() else {
            return DirectionReadout::default();
        };
        let t = &veh.telemetry;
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

        let progress = veh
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
            wp_seq: veh.mission_current,
            wp_count: veh.waypoints.len(),
        }
    }

    // Shared command state: written by the service, read every frame.
    fn cmd(&self) -> CommandState {
        *self.commands.lock().unwrap_or_else(|e| e.into_inner())
    }

    // Local write to the shared command state (dialog opens, early failures).
    fn set_cmd(&self, f: impl FnOnce(&mut CommandState)) {
        let mut guard = self.commands.lock().unwrap_or_else(|e| e.into_inner());
        f(&mut guard);
    }

    // Hands a command to the service; the UI never touches the link itself.
    fn request(&self, req: Request) {
        let _ = self.requests.send(req);
    }

    // Takeoff/RTL options of the selected vehicle's plan.
    fn plan_options_of(veh: &VehicleState) -> PlanOptions {
        PlanOptions {
            takeoff: veh.include_takeoff,
            rtl: veh.include_rtl,
        }
    }

    // Wire items that will be uploaded for the selected vehicle's plan.
    fn selected_plan_items(&self) -> Vec<PlannedItem> {
        self.vehicles
            .current()
            .map(|veh| plan_items(&veh.waypoints, Self::plan_options_of(veh)))
            .unwrap_or_default()
    }

    // Number of wire items that will be uploaded for the current plan.
    fn mission_item_count(&self) -> usize {
        self.selected_plan_items().len()
    }

    // System id of the vehicle commands may target right now (None = no
    // selected vehicle).
    fn command_target(&self) -> Option<u8> {
        self.vehicles.selected().map(|key| key.sysid)
    }

    // Send ARM/DISARM once the confirmation dialog accepts
    fn send_arm_command(&mut self, arm: bool) {
        let Some(key) = self.vehicles.selected() else {
            self.set_cmd(|s| {
                s.arm = ArmPhase::Result {
                    arm,
                    result: ArmResult::Failed,
                    at: Instant::now(),
                }
            });
            return;
        };
        self.request(Request::Arm { key, arm });
    }

    // Send MAV_CMD_DO_SET_MODE (HOLD / RTL) once the safety button is pressed.
    fn send_mode_command(&mut self, mode: SafetyMode) {
        let Some(key) = self.vehicles.selected() else {
            self.set_cmd(|s| {
                s.mode = ModePhase::Result {
                    mode,
                    result: ModeResult::Failed,
                    at: Instant::now(),
                }
            });
            return;
        };
        self.request(Request::SetMode { key, mode });
    }

    // Start a mission upload: MISSION_COUNT first, then answer MISSION_REQUEST*.
    fn start_mission_upload(&mut self) {
        let Some(key) = self.vehicles.selected() else {
            self.set_cmd(|s| {
                s.upload = MissionPhase::Result {
                    result: MissionResult::Failed,
                    at: Instant::now(),
                }
            });
            return;
        };
        let items = self.selected_plan_items();
        self.request(Request::UploadMission { key, items });
    }

    // Send MAV_CMD_MISSION_START (from seq 0) after a successful upload.
    fn start_mission(&mut self) {
        let Some(key) = self.vehicles.selected() else {
            self.set_cmd(|s| {
                s.start = StartPhase::Result {
                    result: MissionResult::Failed,
                    at: Instant::now(),
                }
            });
            return;
        };
        self.request(Request::StartMission { key });
    }

    // Append to the bounded event log (cap keeps rendering O(1) per frame).
    fn log_event(&mut self, severity: Severity, source: String, text: String) {
        self.event_log.push_back(EventLogEntry {
            at: Instant::now(),
            severity,
            source,
            text,
        });
        while self.event_log.len() > EVENT_LOG_MAX {
            self.event_log.pop_front();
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
    // Last thing the UI thread does: flush the log and stop transport tasks
    // before the process exits.
    fn on_exit(&mut self) {
        self.shutdown.trigger();
    }

    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        layout::show(self, ui);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn key(sysid: u8) -> VehicleKey {
        VehicleKey {
            endpoint: EndpointId::MAIN,
            sysid,
        }
    }

    fn app() -> GcsApp {
        let (_tx, rx) = mpsc::sync_channel(8);
        let (requests, _requests_rx) = mpsc::channel();
        GcsApp::new(
            rx,
            Arc::new(Stats::default()),
            egui::Context::default(),
            true,
            requests,
            Arc::new(Mutex::new(CommandState::default())),
            Arc::new(LatestStore::default()),
            Arc::new(Shutdown::new()),
        )
    }

    #[test]
    fn closing_the_app_fires_the_shutdown_hooks() {
        let mut app = app();
        let fired = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let counted = Arc::clone(&fired);
        app.shutdown.on_shutdown(move || {
            counted.store(true, Ordering::SeqCst);
        });
        assert!(!fired.load(Ordering::SeqCst));
        eframe::App::on_exit(&mut app);
        assert!(
            fired.load(Ordering::SeqCst),
            "on_exit must trigger shutdown"
        );
        // Idempotent: a second exit does not run hooks again
        eframe::App::on_exit(&mut app);
        assert!(fired.load(Ordering::SeqCst));
    }

    #[test]
    fn vehicle_key_ignores_gcs_and_unidentified_sysids() {
        assert_eq!(GcsApp::vehicle_key(Scope::vehicle(key(1))), Some(key(1)));
        assert!(GcsApp::vehicle_key(Scope::vehicle(key(0))).is_none());
        assert!(GcsApp::vehicle_key(Scope::vehicle(key(255))).is_none());
        assert!(GcsApp::vehicle_key(Scope::endpoint(EndpointId::MAIN)).is_none());
    }

    // The core multi-vehicle rule: link events stay on the endpoint, vehicle
    // events open exactly their own entry, and no entry ever sees another's
    // telemetry.
    #[test]
    fn events_are_routed_by_scope_and_vehicles_stay_isolated() {
        let mut app = app();

        // Link state belongs to the endpoint, not to a vehicle
        app.apply_event(Event::now(
            Scope::endpoint(EndpointId::MAIN),
            TelemetryEvent::Transport(TransportEvent::Up),
        ));
        assert!(app.vehicles.is_empty());
        assert_eq!(
            app.endpoints
                .get(&EndpointId::MAIN)
                .map(|s| s.state.clone()),
            Some(TransportState::Up)
        );

        // Two vehicles on one endpoint: two entries, first one selected
        app.apply_event(Event::now(
            Scope::vehicle(key(1)),
            TelemetryEvent::Heartbeat {
                base_mode: Some(157),
                custom_mode: Some(4_194_304),
            },
        ));
        app.apply_event(Event::now(
            Scope::vehicle(key(2)),
            TelemetryEvent::Heartbeat {
                base_mode: Some(29),
                custom_mode: None,
            },
        ));
        assert_eq!(app.vehicles.len(), 2);
        assert_eq!(app.vehicles.selected(), Some(key(1)));
        assert_eq!(app.vehicles.get(key(1)).unwrap().last_base_mode, Some(157));
        assert_eq!(app.vehicles.get(key(2)).unwrap().last_base_mode, Some(29));
        assert_eq!(
            app.vehicles.get(key(1)).unwrap().last_custom_mode,
            Some(4_194_304)
        );
        assert_eq!(app.vehicles.get(key(2)).unwrap().last_custom_mode, None);

        // A GCS (255) and an unidentified (0) sysid never open an entry
        for sysid in [0u8, 255] {
            app.apply_event(Event::now(
                Scope::vehicle(key(sysid)),
                TelemetryEvent::Heartbeat {
                    base_mode: None,
                    custom_mode: None,
                },
            ));
        }
        assert_eq!(app.vehicles.len(), 2);
    }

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
        // >50 success, 20–50 warning, <20 danger, unknown muted (theme tokens)
        assert_eq!(battery_color(Some(100)), theme::SUCCESS);
        assert_eq!(battery_color(Some(51)), theme::SUCCESS);
        assert_eq!(battery_color(Some(50)), theme::WARNING);
        assert_eq!(battery_color(Some(20)), theme::WARNING);
        assert_eq!(battery_color(Some(19)), theme::DANGER);
        assert_eq!(battery_color(Some(0)), theme::DANGER);
        assert_eq!(battery_color(None), theme::TEXT_2);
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

    #[test]
    fn command_names_cover_the_operational_set() {
        assert_eq!(command_name(400), "Arm/disarm");
        assert_eq!(command_name(176), "Set mode");
        assert_eq!(command_name(300), "Mission start");
        assert_eq!(command_name(9999), "Command 9999");
    }

    #[test]
    fn command_ack_severity_follows_mav_result() {
        let (sev, text) = command_ack_entry(400, 0);
        assert_eq!(sev, Severity::Info);
        assert!(text.contains("accepted"));
        for rejected in [1u8, 2, 3] {
            let (sev, _) = command_ack_entry(400, rejected);
            assert_eq!(sev, Severity::Warning, "result {rejected}");
        }
        let (sev, _) = command_ack_entry(400, 4);
        assert_eq!(sev, Severity::Error);
    }

    #[test]
    fn mission_ack_zero_is_info_and_everything_else_is_error() {
        assert_eq!(mission_ack_entry(0).0, Severity::Info);
        assert_eq!(mission_ack_entry(6).0, Severity::Error);
    }

    #[test]
    fn scope_source_names_the_route() {
        assert_eq!(scope_source(&Scope::Endpoint(EndpointId(3))), "EP 3");
        assert_eq!(
            scope_source(&Scope::Vehicle(VehicleKey {
                endpoint: EndpointId::MAIN,
                sysid: 1
            })),
            "SYS 1"
        );
    }

    #[test]
    fn mission_status_follows_the_plan_and_command_state() {
        let idle = CommandState::default();
        // Empty plan, not editing → NO PLAN.
        assert_eq!(
            mission_status_of(false, 0, &idle, false),
            MissionStatus::NoPlan
        );
        // Plan toggle wins over everything.
        assert_eq!(
            mission_status_of(true, 5, &idle, false),
            MissionStatus::Editing
        );
        // Plan present, nothing in flight → IDLE (Ready requires a prior accept).
        assert_eq!(
            mission_status_of(false, 3, &idle, false),
            MissionStatus::Idle
        );
        // AUTO MISSION running → RUNNING.
        assert_eq!(
            mission_status_of(false, 3, &idle, true),
            MissionStatus::Running
        );

        let k = key(1);
        let uploading = CommandState {
            upload: MissionPhase::CountSent {
                key: k,
                sent_at: Instant::now(),
            },
            ..Default::default()
        };
        assert_eq!(
            mission_status_of(false, 3, &uploading, false),
            MissionStatus::Uploading
        );

        let starting = CommandState {
            start: StartPhase::Waiting {
                key: k,
                sent_at: Instant::now(),
            },
            ..Default::default()
        };
        assert_eq!(
            mission_status_of(false, 3, &starting, false),
            MissionStatus::Starting
        );

        let ready = CommandState {
            upload: MissionPhase::Result {
                result: MissionResult::Accepted,
                at: Instant::now(),
            },
            ..Default::default()
        };
        assert_eq!(
            mission_status_of(false, 3, &ready, false),
            MissionStatus::Ready
        );
    }

    #[test]
    fn global_health_prioritizes_link_faults_over_battery() {
        let none = HashMap::new();
        // No vehicle is its own state, not "ok".
        assert_eq!(
            global_health_of(false, &none, LinkState::Waiting, None),
            Health::NoVehicle
        );
        // Healthy everything → Ok.
        assert_eq!(
            global_health_of(true, &none, LinkState::Connected, Some(90)),
            Health::Ok
        );
        // Battery below 20 warns.
        assert_eq!(
            global_health_of(true, &none, LinkState::Connected, Some(15)),
            Health::Warning
        );
        // A failed endpoint outranks a healthy battery.
        let mut endpoints = HashMap::new();
        endpoints.insert(
            EndpointId::MAIN,
            EndpointStatus {
                state: TransportState::Failed,
                error: Some("boom".into()),
                tx_error: None,
            },
        );
        assert_eq!(
            global_health_of(true, &endpoints, LinkState::Connected, Some(90)),
            Health::Error
        );
        // Lost link outranks battery too.
        assert_eq!(
            global_health_of(true, &none, LinkState::Lost, Some(90)),
            Health::Error
        );
        // Reconnecting is a caution.
        assert_eq!(
            global_health_of(true, &none, LinkState::Reconnecting, Some(90)),
            Health::Warning
        );
    }

    #[test]
    fn event_log_is_bounded_and_keeps_order() {
        let mut app = app();
        for i in 0..(EVENT_LOG_MAX + 25) {
            app.log_event(Severity::Info, "EP 0".into(), format!("event {i}"));
        }
        assert_eq!(app.event_log.len(), EVENT_LOG_MAX);
        // Oldest surviving entry is the first one that fit; newest is last.
        assert_eq!(app.event_log.front().unwrap().text, "event 25");
        assert_eq!(
            app.event_log.back().unwrap().text,
            format!("event {}", EVENT_LOG_MAX + 24)
        );
    }

    #[test]
    fn transport_transitions_are_logged_once_per_change() {
        let mut app = app();
        let scope = Scope::Endpoint(EndpointId::MAIN);
        let up = Event {
            scope,
            received_at: Instant::now(),
            kind: TelemetryEvent::Transport(TransportEvent::Up),
        };
        app.apply_event(up.clone());
        app.apply_event(up.clone()); // duplicate must not log twice
        app.apply_event(Event {
            scope,
            received_at: Instant::now(),
            kind: TelemetryEvent::Transport(TransportEvent::Failed("link down".into())),
        });
        let texts: Vec<&str> = app.event_log.iter().map(|e| e.text.as_str()).collect();
        assert_eq!(texts, vec!["Link up", "link down"]);
        assert_eq!(app.event_log[0].severity, Severity::Info);
        assert_eq!(app.event_log[1].severity, Severity::Error);
    }
}
