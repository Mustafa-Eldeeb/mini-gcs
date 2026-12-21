//! Fleet vehicle card (spec §4.1): one compact row per vehicle — selection
//! target, link dot, mode, armed state and battery at a glance.
use super::*;

pub(crate) struct VehicleCard<'a> {
    pub name: &'a str,
    pub mode: &'a str,
    pub battery: Option<i8>,
    /// Endpoint link is up and a heartbeat arrived recently.
    pub online: bool,
    pub armed: bool,
    pub selected: bool,
}

/// Renders one fleet card; returns true when the operator clicked it.
pub(crate) fn vehicle_card(ui: &mut egui::Ui, card: &VehicleCard<'_>) -> bool {
    let size = egui::vec2(ui.available_width(), 52.0);
    let (rect, response) = ui.allocate_exact_size(size, egui::Sense::click());
    let painter = ui.painter_at(rect);

    let fill = if card.selected {
        theme::SURFACE_ELEVATED
    } else {
        theme::SURFACE
    };
    let stroke = if card.selected {
        egui::Stroke::new(1.5, theme::PRIMARY)
    } else {
        egui::Stroke::new(1.0, theme::BORDER)
    };
    painter.rect_filled(
        rect,
        egui::CornerRadius::same(theme::CORNER_RADIUS as u8),
        fill,
    );
    if response.hovered() && !card.selected {
        painter.rect_filled(
            rect,
            egui::CornerRadius::same(theme::CORNER_RADIUS as u8),
            theme::SURFACE_ELEVATED.gamma_multiply(0.6),
        );
    }
    painter.rect_stroke(
        rect,
        egui::CornerRadius::same(theme::CORNER_RADIUS as u8),
        stroke,
        egui::StrokeKind::Inside,
    );

    // Link dot: green online, muted offline.
    let dot = if card.online {
        theme::SUCCESS
    } else {
        theme::TEXT_2
    };
    painter.circle_filled(rect.left_center() + egui::vec2(10.0, 0.0), 4.0, dot);

    // Name + mode.
    painter.text(
        rect.left_center() + egui::vec2(20.0, -8.0),
        egui::Align2::LEFT_CENTER,
        card.name,
        egui::FontId::proportional(13.0),
        theme::TEXT,
    );
    painter.text(
        rect.left_center() + egui::vec2(20.0, 9.0),
        egui::Align2::LEFT_CENTER,
        card.mode,
        egui::FontId::proportional(11.0),
        theme::TEXT_2,
    );

    // Armed flag.
    if card.armed {
        painter.text(
            rect.right_center() + egui::vec2(-8.0, -8.0),
            egui::Align2::RIGHT_CENTER,
            "ARMED",
            egui::FontId::proportional(10.0),
            theme::COLOR_ARMED,
        );
    }

    // Battery percentage, bottom-right, colour by threshold.
    let (batt_text, batt_color) = match card.battery {
        Some(p) => (format!("{p}%"), battery_color(card.battery)),
        None => ("--".to_string(), theme::TEXT_2),
    };
    painter.text(
        rect.right_center() + egui::vec2(-8.0, 9.0),
        egui::Align2::RIGHT_CENTER,
        batt_text,
        egui::FontId::proportional(11.0),
        batt_color,
    );

    response.clicked()
}
