//! Bottom drawer (spec §7): tabbed Telemetry charts + chronological event
//! log. Collapsed by default; the top-bar button toggles it.
use super::*;

impl GcsApp {
    /// Renders the drawer; returns true when the operator asked to collapse.
    pub(crate) fn show_bottom(&mut self, ui: &mut egui::Ui) -> bool {
        let mut close = false;
        // --- Tab strip + close control ---
        ui.horizontal(|ui| {
            let telemetry = self.drawer_tab == DrawerTab::Telemetry;
            if ui.selectable_label(telemetry, "Telemetry").clicked() {
                self.drawer_tab = DrawerTab::Telemetry;
            }
            let events = self.drawer_tab == DrawerTab::Events;
            if ui.selectable_label(events, "Event log").clicked() {
                self.drawer_tab = DrawerTab::Events;
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui
                    .small_button("Close")
                    .on_hover_text("Collapse the drawer (drag its top edge to reopen)")
                    .clicked()
                {
                    close = true;
                }
                ui.label(theme::label_2(&format!(
                    "{:.0} msg/s · {} drops",
                    self.msg_per_sec,
                    self.stats.dropped.load(Ordering::Relaxed)
                )));
            });
        });
        ui.separator();

        match self.drawer_tab {
            DrawerTab::Telemetry => self.show_drawer_telemetry(ui),
            DrawerTab::Events => self.show_drawer_events(ui),
        }
        close
    }

    // Three bounded history charts side by side (spec §7A).
    fn show_drawer_telemetry(&mut self, ui: &mut egui::Ui) {
        let Some(key) = self.vehicles.selected() else {
            ui.centered_and_justified(|ui| {
                ui.colored_label(theme::TEXT_2, "Waiting for vehicle...");
            });
            return;
        };
        let now = self.started.elapsed().as_secs_f64();
        let (alt, speed, batt) = match self.vehicles.get(key) {
            Some(veh) => (
                seconds_ago_points(&veh.altitude, now),
                seconds_ago_points(&veh.speed_hist, now),
                seconds_ago_points(&veh.battery_hist, now),
            ),
            None => return,
        };

        let height = (ui.available_height() - 22.0).max(80.0);
        ui.columns(3, |cols| {
            plot_column(
                &mut cols[0],
                "Relative altitude (m AGL)",
                "rel alt (m)",
                &alt,
                height,
                true,
            );
            plot_column(
                &mut cols[1],
                "Ground speed (m/s)",
                "speed (m/s)",
                &speed,
                height,
                false,
            );
            plot_column(&mut cols[2], "Battery (V)", "volts", &batt, height, false);
        });
    }

    // Chronological event log with severity colours (spec §7B).
    fn show_drawer_events(&mut self, ui: &mut egui::Ui) {
        if self.event_log.is_empty() {
            ui.centered_and_justified(|ui| {
                ui.colored_label(theme::TEXT_2, "No events yet");
            });
            return;
        }
        let now = Instant::now();
        egui::ScrollArea::vertical()
            .id_salt("event_log_scroll")
            .auto_shrink([false, true])
            .stick_to_bottom(true)
            .show(ui, |ui| {
                for entry in &self.event_log {
                    let color = match entry.severity {
                        Severity::Info => theme::TEXT_2,
                        Severity::Warning => theme::WARNING,
                        Severity::Error => theme::DANGER,
                    };
                    ui.horizontal(|ui| {
                        ui.label(
                            egui::RichText::new(result_timestamp(entry.at, now))
                                .monospace()
                                .color(theme::TEXT_2),
                        );
                        ui.colored_label(color, &entry.text);
                        ui.label(theme::label_2(&entry.source));
                    });
                }
            });
    }
}

// One chart column: title + egui_plot line of the bounded history.
fn plot_column(
    ui: &mut egui::Ui,
    title: &str,
    y_label: &str,
    points: &[[f64; 2]],
    height: f32,
    altitude_style: bool,
) {
    ui.label(theme::label_2(title));
    let y_values: Vec<f64> = points.iter().map(|p| p[1]).collect();
    let (y_lo, y_hi) = if altitude_style {
        altitude_y_bounds(&y_values)
    } else {
        simple_y_bounds(&y_values)
    };
    let id = title.to_string();
    Plot::new(id)
        .height(height)
        .x_axis_label("t (s ago)")
        .y_axis_label(y_label)
        .default_x_bounds(-ALT_PLOT_WINDOW_SECS, 0.0)
        .default_y_bounds(y_lo, y_hi)
        .show(ui, |plot| {
            plot.line(Line::new(title, PlotPoints::from(points.to_vec())));
        });
}

// Generic y bounds for non-altitude series: data range with a minimum span,
// empty/non-finite input → a 1 unit window at 0.
fn simple_y_bounds(values: &[f64]) -> (f64, f64) {
    const MIN_SPAN: f64 = 1.0;
    let mut iter = values.iter().copied().filter(|v| v.is_finite());
    let Some(first) = iter.next() else {
        return (0.0, MIN_SPAN);
    };
    let (mut lo, mut hi) = (first, first);
    for v in iter {
        lo = lo.min(v);
        hi = hi.max(v);
    }
    if hi - lo < MIN_SPAN {
        let mid = (lo + hi) * 0.5;
        (mid - MIN_SPAN * 0.5, mid + MIN_SPAN * 0.5)
    } else {
        (lo, hi)
    }
}
