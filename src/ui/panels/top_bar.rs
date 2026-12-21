//! Top navigation bar (spec §3): identity + mode left, connection summary
//! centre, health badge + drawer toggle + settings right.
use super::*;

pub(crate) fn show(app: &mut GcsApp, ui: &mut egui::Ui) {
    egui::Panel::top("top_bar")
        .exact_size(theme::TOP_BAR_H)
        .show(ui, |ui| {
            ui.horizontal_centered(|ui| {
                // --- Left: identity + operating mode ---
                ui.label(
                    egui::RichText::new("MINI GCS")
                        .size(17.0)
                        .strong()
                        .color(theme::PRIMARY),
                );
                let (mode, color) = if app.replay {
                    ("REPLAY", theme::WARNING)
                } else {
                    ("LIVE", theme::SUCCESS)
                };
                widgets::status_badge(ui, mode, color);

                ui.separator();

                // --- Centre: connection summary ---
                let endpoint = app.selected_endpoint();
                let transport = app
                    .endpoints
                    .get(&endpoint)
                    .map(|status| status.state.clone())
                    .unwrap_or(TransportState::Connecting);
                let ep_color = match transport {
                    TransportState::Up => theme::SUCCESS,
                    TransportState::Connecting | TransportState::Reconnecting => theme::WARNING,
                    TransportState::Failed => theme::DANGER,
                };
                ui.label(
                    egui::RichText::new(format!("EP {}", endpoint.0))
                        .size(12.0)
                        .color(ep_color),
                );
                ui.label(
                    egui::RichText::new(format!("{} VEH", app.vehicles.len()))
                        .size(12.0)
                        .color(theme::TEXT_2),
                );
                let gps = match app.vehicles.current() {
                    Some(veh) if veh.telemetry.has_fix => ("GPS FIX", theme::SUCCESS),
                    Some(_) => ("NO GPS", theme::WARNING),
                    None => ("NO GPS", theme::TEXT_2),
                };
                ui.label(egui::RichText::new(gps.0).size(12.0).color(gps.1));

                // --- Right: health, drawer toggle, settings ---
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui.button("⚙").on_hover_text("Settings").clicked() {
                        // Settings reserved for future display options.
                    }
                    let drawer_label = if app.drawer_open {
                        "▼ Telemetry"
                    } else {
                        "▲ Telemetry"
                    };
                    if ui
                        .button(drawer_label)
                        .on_hover_text("Toggle the bottom telemetry / event-log drawer")
                        .clicked()
                    {
                        app.drawer_open = !app.drawer_open;
                    }

                    // Global health from endpoints + link + battery.
                    let last_heartbeat = app.vehicles.current().and_then(|v| v.last_heartbeat);
                    let link = link_state(last_heartbeat, &transport, Instant::now());
                    let battery = app
                        .vehicles
                        .current()
                        .and_then(|v| v.telemetry.battery_remaining_pct)
                        .and_then(battery_remaining_pct);
                    let health =
                        global_health_of(!app.vehicles.is_empty(), &app.endpoints, link, battery);
                    widgets::status_badge(ui, health.label(), health.color());
                });
            });
        });
}
