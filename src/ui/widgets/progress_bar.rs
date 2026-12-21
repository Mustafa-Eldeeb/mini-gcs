//! Mission progress bar (spec §6): thin filled track with an optional
//! right-aligned count label.
use super::*;

pub(crate) fn progress_bar(
    ui: &mut egui::Ui,
    fraction: f32,
    color: egui::Color32,
    label: Option<&str>,
) {
    let width = ui.available_width();
    let (rect, _) = ui.allocate_exact_size(egui::vec2(width, 10.0), egui::Sense::hover());
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, egui::CornerRadius::same(4), theme::SURFACE_ELEVATED);
    let fill_w = rect.width() * fraction.clamp(0.0, 1.0);
    if fill_w > 0.0 {
        painter.rect_filled(
            egui::Rect::from_min_size(rect.min, egui::vec2(fill_w, rect.height())),
            egui::CornerRadius::same(4),
            color,
        );
    }
    if let Some(text) = label {
        painter.text(
            egui::pos2(rect.right() - 4.0, rect.center().y),
            egui::Align2::RIGHT_CENTER,
            text,
            egui::FontId::proportional(10.0),
            theme::TEXT_2,
        );
    }
}
