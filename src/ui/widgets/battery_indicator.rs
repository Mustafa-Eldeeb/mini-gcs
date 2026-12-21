//! Battery block for the inspector (spec §6): large percentage, voltage and
/// operator state (NORMAL/LOW/CRITICAL/UNKNOWN) with freshness mark.
use super::*;

pub(crate) fn battery_indicator(
    ui: &mut egui::Ui,
    pct: Option<i8>,
    volts: Option<f32>,
    mark: &str,
) {
    theme::card(ui, |ui| {
        ui.label(theme::label_2("BATTERY"));
        ui.horizontal(|ui| {
            let (big, color) = match pct {
                Some(p) => (format!("{p}%"), battery_color(pct)),
                None => ("--".to_string(), theme::TEXT_2),
            };
            ui.label(theme::big_value(&big).color(color));
            ui.vertical(|ui| {
                match volts {
                    Some(v) => {
                        ui.label(format!("{v:.1} V"));
                    }
                    None => {
                        ui.label("-- V");
                    }
                }
                let state = match pct {
                    Some(p) if p > 50 => "NORMAL",
                    Some(p) if p >= 20 => "LOW",
                    Some(_) => "CRITICAL",
                    None => "UNKNOWN",
                };
                ui.colored_label(color, state);
            });
            if !mark.is_empty() {
                ui.label(theme::label_2(mark));
            }
        });
    });
}
