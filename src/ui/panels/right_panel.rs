//! Right column (spec §5): vehicle inspector — identity header, battery
//! block, attitude horizon and flight-data cards. Read-only telemetry.
use super::*;

impl GcsApp {
    pub(crate) fn show_right(&mut self, ui: &mut egui::Ui) {
        let Some(veh) = self.vehicles.current() else {
            ui.centered_and_justified(|ui| {
                ui.colored_label(theme::TEXT_2, "No vehicle selected");
            });
            return;
        };
        let key_label = self
            .vehicles
            .selected()
            .map(|key| key.label())
            .unwrap_or_else(|| "—".to_string());
        let t = &veh.telemetry;
        let now = Instant::now();
        let att_mark = stale_marker(t.last_attitude, now);
        let pos_mark = stale_marker(t.last_position, now);
        let batt_mark = stale_marker(t.last_battery, now);
        let att_fresh = t.last_attitude.is_some() && att_mark.is_empty();
        let base_mode = veh.last_base_mode;
        let custom_mode = veh.last_custom_mode;
        let has_fix = t.has_fix;
        let last_heartbeat = veh.last_heartbeat;
        let endpoint = self.vehicles.selected().map(|k| k.endpoint);
        let transport = endpoint
            .and_then(|id| self.endpoints.get(&id))
            .map(|status| status.state.clone())
            .unwrap_or(TransportState::Connecting);
        let link = link_state(last_heartbeat, &transport, now);

        egui::ScrollArea::vertical()
            .id_salt("right_scroll")
            .auto_shrink([false, true])
            .show(ui, |ui| {
                // --- Identity header (spec §5) ---
                theme::card(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.label(theme::heading(&key_label));
                        let (armed_text, _) = armed_status(link == LinkState::Connected, base_mode);
                        if armed_text == "ARMED" {
                            widgets::status_badge(ui, "ARMED", theme::COLOR_ARMED);
                        }
                    });
                    let mode_text = match (link, custom_mode) {
                        (LinkState::Connected, Some(cm)) => {
                            flight_mode_label(&flight_mode_from_custom_mode(cm))
                        }
                        _ => "UNKNOWN".to_string(),
                    };
                    ui.label(theme::label_2(&format!("Mode: {mode_text}")));
                    let hb_age = last_heartbeat.map(|hb| now.duration_since(hb).as_secs_f32());
                    let hb_text = match (hb_age, link) {
                        (Some(age), _) if age <= 3.0 => format!("HB {age:.1}s ago"),
                        (Some(age), _) => format!("HB {age:.0}s ago"),
                        (None, _) => "HB never".to_string(),
                    };
                    let hb_color = match link {
                        LinkState::Connected => theme::SUCCESS,
                        LinkState::Reconnecting => theme::WARNING,
                        LinkState::Lost | LinkState::ConnectionError => theme::DANGER,
                        LinkState::Waiting => theme::TEXT_2,
                    };
                    ui.colored_label(hb_color, hb_text);
                });

                // --- Battery block (spec §6) ---
                let volts = t.battery_voltage_mv.and_then(battery_voltage_v);
                let pct = t.battery_remaining_pct.and_then(battery_remaining_pct);
                widgets::battery_indicator(ui, pct, volts, batt_mark);

                // --- Attitude: horizon + numbers (spec §5) ---
                theme::card(ui, |ui| {
                    ui.label(theme::heading("ATTITUDE"));
                    let (roll, pitch) = (t.roll_deg, t.pitch_deg);
                    let horizon_rect = {
                        let side = 140.0f32;
                        let size = egui::vec2(side, side);
                        let pos = ui.available_rect_before_wrap().left_top()
                            + egui::vec2(((ui.available_width() - side) * 0.5).max(0.0), 4.0);
                        egui::Rect::from_min_size(pos, size)
                    };
                    ui.allocate_space(egui::vec2(0.0, 148.0));
                    draw_artificial_horizon(ui.painter(), horizon_rect, roll, pitch, att_fresh);
                    ui.label(format!("Roll:  {roll:.1}°{att_mark}"));
                    ui.label(format!("Pitch: {pitch:.1}°{att_mark}"));
                    ui.label(format!("Yaw:   {:.1}°{att_mark}", t.yaw_deg));
                    let dirs = self.direction_readout();
                    ui.horizontal(|ui| {
                        ui.colored_label(theme::COLOR_HEADING, "HEADING");
                        ui.label(fmt_angle(dirs.heading, att_mark));
                    });
                });

                // --- Flight data cards (spec §5) ---
                ui.label(theme::heading("FLIGHT DATA"));
                let dirs = self.direction_readout();

                let alt_agl = t
                    .relative_alt_m
                    .map(|a| format!("{a:.1} m"))
                    .unwrap_or_else(|| "--".into());
                widgets::telemetry_card(
                    ui,
                    "ALTITUDE (AMSL)",
                    &format!("{:.1} m", t.alt_m),
                    pos_mark,
                );
                widgets::telemetry_card(ui, "ALTITUDE (AGL)", &alt_agl, pos_mark);

                let gs = dirs
                    .ground_speed
                    .map(|s| format!("{s:.2} m/s"))
                    .unwrap_or_else(|| "--".into());
                widgets::telemetry_card(ui, "GROUND SPEED", &gs, pos_mark);

                let vs = dirs
                    .vert_speed
                    .map(|s| format!("{s:+.2} m/s"))
                    .unwrap_or_else(|| "--".into());
                widgets::telemetry_card(ui, "VERT SPEED", &vs, pos_mark);

                let track = dirs
                    .track
                    .map(|d| format!("{d:03.0}°"))
                    .unwrap_or_else(|| "--".into());
                widgets::telemetry_card(ui, "GROUND TRACK", &track, pos_mark);

                // Position: never render (0, 0) before a fix (spec §9).
                if has_fix {
                    widgets::telemetry_card(
                        ui,
                        "POSITION",
                        &format!("{:.6}, {:.6}", t.lat, t.lon),
                        pos_mark,
                    );
                    widgets::telemetry_card(ui, "GPS", "FIX", pos_mark);
                } else {
                    widgets::telemetry_card(ui, "POSITION", "--", pos_mark);
                    widgets::telemetry_card(ui, "GPS", "NO FIX", pos_mark);
                }
            });
    }
}
