//! Frame composition (spec §2): top bar, full-width bottom drawer, then the
//! three columns — fleet/mission left, map center, inspector right.
//!
//! Panel order matters in egui: each panel carves its strip out of the
//! remaining rect, so the drawer is added before the side panels to span the
//! full window width, and the map is added last to absorb the rest.
use super::*;

pub(crate) fn show(app: &mut GcsApp, ui: &mut egui::Ui) {
    app.drain_events();
    app.update_rate();

    panels::top_bar::show(app, ui);

    // Bottom drawer spans the full width below the columns (spec §2).
    // `show_collapsible` owns the expanded flag while rendering, so the
    // Close button reports back instead of writing `drawer_open` directly.
    let mut open = app.drawer_open;
    let mut close_requested = false;
    egui::Panel::bottom("telemetry_drawer")
        .default_size(theme::DRAWER_DEFAULT_H)
        .max_size(320.0)
        .min_size(theme::DRAWER_DEFAULT_H)
        .resizable(true)
        .drag_to_open(true)
        .show_collapsible(ui, &mut open, |ui| {
            close_requested = app.show_bottom(ui);
        });
    app.drawer_open = open && !close_requested;

    egui::Panel::left("fleet_and_mission")
        .default_size(theme::LEFT_PANEL_W)
        .max_size(theme::LEFT_PANEL_MAX_W)
        .min_size(220.0)
        .show(ui, |ui| app.show_left(ui));

    egui::Panel::right("vehicle_inspector")
        .default_size(theme::RIGHT_PANEL_W)
        .max_size(theme::RIGHT_PANEL_MAX_W)
        .min_size(240.0)
        .show(ui, |ui| app.show_right(ui));

    egui::CentralPanel::default().show(ui, |ui| {
        app.show_center(ui);
    });

    // About 30 FPS: redraw every 33 ms
    ui.ctx().request_repaint_after(Duration::from_millis(30));
}
