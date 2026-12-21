//! Design tokens for the Mission-Control look: semantic palette, geometry,
//! typography and the one place the egui context is styled. Widgets must use
//! these tokens instead of scattering hex values.
use eframe::egui;

// ---------------------------------------------------------------------------
// Semantic palette (spec §8)
// ---------------------------------------------------------------------------
/// Main application background.
pub(crate) const BG: egui::Color32 = egui::Color32::from_rgb(0x11, 0x18, 0x20);
/// Panel fill.
pub(crate) const SURFACE: egui::Color32 = egui::Color32::from_rgb(0x1A, 0x25, 0x30);
/// Cards and selected areas.
pub(crate) const SURFACE_ELEVATED: egui::Color32 = egui::Color32::from_rgb(0x22, 0x31, 0x40);
/// Dividers and card borders.
pub(crate) const BORDER: egui::Color32 = egui::Color32::from_rgb(0x34, 0x44, 0x54);
/// Main actions and selection.
pub(crate) const PRIMARY: egui::Color32 = egui::Color32::from_rgb(0x38, 0xA9, 0xE8);
/// Main text.
pub(crate) const TEXT: egui::Color32 = egui::Color32::from_rgb(0xE8, 0xEE, 0xF4);
/// Secondary information.
pub(crate) const TEXT_2: egui::Color32 = egui::Color32::from_rgb(0x9A, 0xA9, 0xB8);
/// Connected / healthy.
pub(crate) const SUCCESS: egui::Color32 = egui::Color32::from_rgb(0x27, 0xC9, 0x85);
/// Warnings.
pub(crate) const WARNING: egui::Color32 = egui::Color32::from_rgb(0xE8, 0xAD, 0x45);
/// Critical / errors.
pub(crate) const DANGER: egui::Color32 = egui::Color32::from_rgb(0xE4, 0x5B, 0x61);

// ---------------------------------------------------------------------------
// Semantic aliases used across panels
// ---------------------------------------------------------------------------
pub(crate) const COLOR_OK: egui::Color32 = SUCCESS;
pub(crate) const COLOR_WARN: egui::Color32 = WARNING;
pub(crate) const COLOR_ERR: egui::Color32 = DANGER;
pub(crate) const COLOR_MUTED: egui::Color32 = TEXT_2;
// Armed is an operational state, not a warning: keep it distinctly orange.
pub(crate) const COLOR_ARMED: egui::Color32 = egui::Color32::from_rgb(0xFF, 0x8C, 0x00);

// ---------------------------------------------------------------------------
// Map overlay colours (kept as names the legend test compares against)
// ---------------------------------------------------------------------------
/// Selected drone marker + heading ray (bright cyan).
pub(crate) const COLOR_DRONE: egui::Color32 = egui::Color32::from_rgb(0x40, 0xE0, 0xFF);
pub(crate) const COLOR_HEADING: egui::Color32 = COLOR_DRONE;
/// Ground-track ray: light green (same family as the trail — both are "actual").
pub(crate) const COLOR_TRACK: egui::Color32 = egui::Color32::from_rgb(0x8B, 0xE9, 0xB8);
/// Mission bearing ray / waypoint attention (amber).
pub(crate) const COLOR_BEARING: egui::Color32 = WARNING;
/// Actual flight trail (green).
pub(crate) const COLOR_TRAIL: egui::Color32 = SUCCESS;
/// Planned mission path (blue — never similar to the green trail).
pub(crate) const COLOR_PATH: egui::Color32 = egui::Color32::from_rgb(0x4C, 0x8D, 0xFF);
/// Home location (white).
pub(crate) const COLOR_HOME: egui::Color32 = egui::Color32::from_rgb(0xFF, 0xFF, 0xFF);

// ---------------------------------------------------------------------------
// Geometry (spec §2)
// ---------------------------------------------------------------------------
pub(crate) const TOP_BAR_H: f32 = 56.0;
pub(crate) const LEFT_PANEL_W: f32 = 260.0;
pub(crate) const LEFT_PANEL_MAX_W: f32 = 340.0;
pub(crate) const RIGHT_PANEL_W: f32 = 300.0;
pub(crate) const RIGHT_PANEL_MAX_W: f32 = 380.0;
pub(crate) const DRAWER_DEFAULT_H: f32 = 200.0;
pub(crate) const CORNER_RADIUS: f32 = 4.0;

/// Style the egui context once at startup: dark Mission-Control visuals,
/// typography hierarchy and consistent spacing (spec §8).
pub(crate) fn apply(ctx: &egui::Context) {
    let mut style = (*ctx.global_style()).clone();

    // Typography hierarchy
    style
        .text_styles
        .insert(egui::TextStyle::Small, egui::FontId::proportional(11.0));
    style
        .text_styles
        .insert(egui::TextStyle::Body, egui::FontId::proportional(13.0));
    style
        .text_styles
        .insert(egui::TextStyle::Heading, egui::FontId::proportional(17.0));
    style
        .text_styles
        .insert(egui::TextStyle::Monospace, egui::FontId::monospace(12.0));

    // Consistent spacing
    style.spacing.item_spacing = egui::vec2(6.0, 4.0);
    style.spacing.button_padding = egui::vec2(8.0, 3.0);
    style.spacing.interact_size = egui::vec2(24.0, 22.0);

    let mut visuals = egui::Visuals::dark();
    visuals.panel_fill = SURFACE;
    visuals.window_fill = SURFACE_ELEVATED;
    visuals.extreme_bg_color = BG;
    visuals.faint_bg_color = SURFACE_ELEVATED;
    visuals.selection.bg_fill = PRIMARY;
    visuals.selection.stroke = egui::Stroke::new(1.0, TEXT);
    visuals.hyperlink_color = PRIMARY;
    visuals.slider_trailing_fill = true;
    let radius = egui::CornerRadius::same(CORNER_RADIUS as u8);
    visuals.window_corner_radius = radius;
    visuals.menu_corner_radius = radius;

    let w = &mut visuals.widgets;
    w.noninteractive.bg_fill = SURFACE_ELEVATED;
    w.noninteractive.weak_bg_fill = SURFACE_ELEVATED;
    w.noninteractive.fg_stroke = egui::Stroke::new(1.0, TEXT_2);
    w.noninteractive.corner_radius = radius;
    w.noninteractive.bg_stroke = egui::Stroke::new(1.0, BORDER);

    w.inactive.bg_fill = SURFACE_ELEVATED;
    w.inactive.weak_bg_fill = SURFACE_ELEVATED;
    w.inactive.fg_stroke = egui::Stroke::new(1.0, TEXT);
    w.inactive.corner_radius = radius;
    w.inactive.bg_stroke = egui::Stroke::new(1.0, BORDER);

    w.hovered.bg_fill = PRIMARY.gamma_multiply(0.35);
    w.hovered.weak_bg_fill = PRIMARY.gamma_multiply(0.35);
    w.hovered.fg_stroke = egui::Stroke::new(1.5, TEXT);
    w.hovered.corner_radius = radius;
    w.hovered.bg_stroke = egui::Stroke::new(1.0, PRIMARY);

    w.active.bg_fill = PRIMARY;
    w.active.weak_bg_fill = PRIMARY;
    w.active.fg_stroke = egui::Stroke::new(1.5, TEXT);
    w.active.corner_radius = radius;
    w.active.bg_stroke = egui::Stroke::new(1.0, TEXT);

    visuals.window_stroke = egui::Stroke::new(1.0, BORDER);
    visuals.popup_shadow = egui::epaint::Shadow {
        offset: [0, 4],
        blur: 12,
        spread: 0,
        color: egui::Color32::from_black_alpha(120),
    };

    style.visuals = visuals;
    ctx.set_global_style(style);
}

// ---------------------------------------------------------------------------
// Typography helpers
// ---------------------------------------------------------------------------
/// Panel / section heading (13 px semibold, spec §8).
pub(crate) fn heading(text: &str) -> egui::RichText {
    egui::RichText::new(text).size(13.5).strong().color(TEXT)
}

/// Secondary label (11–12 px, spec §8).
pub(crate) fn label_2(text: &str) -> egui::RichText {
    egui::RichText::new(text).size(11.5).color(TEXT_2)
}

/// Important telemetry value (22–28 px, spec §8).
pub(crate) fn big_value(text: &str) -> egui::RichText {
    egui::RichText::new(text).size(26.0).strong().color(TEXT)
}

/// A card frame: subtle border, small radius, elevated surface.
pub(crate) fn card(ui: &mut egui::Ui, add: impl FnOnce(&mut egui::Ui)) {
    egui::Frame::NONE
        .fill(SURFACE_ELEVATED)
        .stroke(egui::Stroke::new(1.0, BORDER))
        .corner_radius(egui::CornerRadius::same(CORNER_RADIUS as u8))
        .inner_margin(egui::Margin::symmetric(8, 6))
        .show(ui, add);
}
