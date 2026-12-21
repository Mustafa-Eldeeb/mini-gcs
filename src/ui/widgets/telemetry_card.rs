//! Telemetry value card (spec §6): small secondary label over a prominent
//! value with an optional freshness mark (" (stale)").
use super::*;

pub(crate) fn telemetry_card(ui: &mut egui::Ui, label: &str, value: &str, mark: &str) {
    theme::card(ui, |ui| {
        ui.label(theme::label_2(label));
        ui.horizontal(|ui| {
            ui.label(
                egui::RichText::new(value)
                    .size(15.0)
                    .strong()
                    .color(theme::TEXT),
            );
            if !mark.is_empty() {
                ui.label(theme::label_2(mark));
            }
        });
    });
}
