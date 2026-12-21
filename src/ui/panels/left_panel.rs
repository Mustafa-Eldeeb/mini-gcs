//! Left column (spec §4): FLEET cards, MISSION status/progress/plan,
//! CONTROL (arm + safety), DIAGNOSTICS. Informational only except the
//! explicit command buttons, which go through the command service.
use super::*;
use crate::ui::theme::{COLOR_ARMED, COLOR_ERR, COLOR_MUTED, COLOR_OK, COLOR_WARN};

impl GcsApp {
    pub(crate) fn show_left(&mut self, ui: &mut egui::Ui) {
        // Link state for the selected vehicle's endpoint (enables commands).
        let endpoint = self.selected_endpoint();
        let transport = self
            .endpoints
            .get(&endpoint)
            .map(|status| status.state.clone())
            .unwrap_or(TransportState::Connecting);
        let last_heartbeat = self.vehicles.current().and_then(|veh| veh.last_heartbeat);
        let base_mode = self.vehicles.current().and_then(|veh| veh.last_base_mode);
        let custom_mode = self.vehicles.current().and_then(|veh| veh.last_custom_mode);
        let link = link_state(last_heartbeat, &transport, Instant::now());

        egui::ScrollArea::vertical()
            .id_salt("left_scroll")
            .auto_shrink([false, true])
            .show(ui, |ui| {
                // --- FLEET: one card per vehicle (spec §4.1) ---
                ui.label(theme::heading("FLEET"));
                let keys: Vec<VehicleKey> = self.vehicles.keys().collect();
                if keys.is_empty() {
                    ui.colored_label(COLOR_MUTED, "Waiting for vehicle...");
                }
                for key in keys {
                    let (name, mode, battery, online, armed, selected) = {
                        let Some(veh) = self.vehicles.get(key) else {
                            continue;
                        };
                        let t = &veh.telemetry;
                        let online = veh.last_heartbeat.is_some_and(|hb| {
                            Instant::now().duration_since(hb) < Duration::from_secs(3)
                        }) && matches!(
                            self.endpoints.get(&key.endpoint).map(|s| &s.state),
                            Some(TransportState::Up)
                        );
                        let mode = if online && let Some(cm) = veh.last_custom_mode {
                            flight_mode_label(&flight_mode_from_custom_mode(cm))
                        } else {
                            "UNKNOWN".to_string()
                        };
                        (
                            key.label(),
                            mode,
                            t.battery_remaining_pct.and_then(battery_remaining_pct),
                            online,
                            veh.last_base_mode.is_some_and(armed_from_base_mode),
                            self.vehicles.selected() == Some(key),
                        )
                    };
                    let card = widgets::VehicleCard {
                        name: &name,
                        mode: &mode,
                        battery,
                        online,
                        armed,
                        selected,
                    };
                    if widgets::vehicle_card(ui, &card) {
                        self.vehicles.select(key);
                    }
                }

                ui.separator();

                // --- MISSION: status + progress + plan controls (spec §4.2) ---
                ui.label(theme::heading("MISSION"));
                let plan_mode = self.vehicles.current().is_some_and(|veh| veh.plan_mode);
                let wp_count = self.vehicles.current().map_or(0, |veh| veh.waypoints.len());
                let cmd = self.cmd();
                let auto_running = in_auto_mission(custom_mode);
                let status = mission_status_of(plan_mode, wp_count, &cmd, auto_running);
                ui.horizontal(|ui| {
                    widgets::status_badge(ui, status.label(), status.color());
                    ui.label(theme::label_2(&format!("{wp_count} WP")));
                });
                if let Some((cur, total)) = self.direction_readout().progress {
                    widgets::progress_bar(
                        ui,
                        cur as f32 / total.max(1) as f32,
                        theme::PRIMARY,
                        Some(&format!("{cur}/{total}")),
                    );
                } else if wp_count > 0 {
                    widgets::progress_bar(ui, 0.0, theme::PRIMARY, None);
                }

                self.show_mission_ui(ui, link);

                ui.separator();

                // --- CONTROL: arm/disarm + safety (Hold/RTL) ---
                ui.label(theme::heading("CONTROL"));
                let connected = link == LinkState::Connected;
                let (armed_text, raw_bm) = armed_status(connected, base_mode);
                let armed_color = if armed_text == "ARMED" {
                    COLOR_ARMED
                } else {
                    COLOR_MUTED
                };
                let armed_label = ui.colored_label(armed_color, armed_text);
                if let Some(bm) = raw_bm {
                    armed_label.on_hover_text(format!("HEARTBEAT.base_mode = {bm} (0x{bm:02X})"));
                }
                let mode_text = match (link, custom_mode) {
                    (LinkState::Connected, Some(cm)) => {
                        format!(
                            "Mode: {}",
                            flight_mode_label(&flight_mode_from_custom_mode(cm))
                        )
                    }
                    _ => "Mode: UNKNOWN".to_string(),
                };
                let mode_label = ui.label(mode_text);
                if let Some(tip) = mode_tooltip(
                    (link == LinkState::Connected)
                        .then_some(custom_mode)
                        .flatten(),
                ) {
                    mode_label.on_hover_text(tip);
                } else if link != LinkState::Connected {
                    mode_label.on_hover_text("No heartbeat received yet");
                }

                ui.separator();
                self.show_arm_ui(ui, link);
                ui.separator();
                self.show_safety_ui(ui, link);

                ui.separator();

                // --- DIAGNOSTICS: errors, throughput, queue drops ---
                egui::CollapsingHeader::new("Diagnostics")
                    .default_open(false)
                    .show(ui, |ui| {
                        for (id, status) in &self.endpoints {
                            let prefix = if *id == endpoint {
                                String::new()
                            } else {
                                format!(" [{}]", id.0)
                            };
                            if let Some(err) = &status.error {
                                ui.colored_label(COLOR_ERR, format!("Error{prefix}: {err}"));
                            }
                            if let Some(err) = &status.tx_error {
                                ui.colored_label(COLOR_ERR, format!("TX error{prefix}: {err}"));
                            }
                        }
                        ui.label(format!("Msgs/s: {:.0}", self.msg_per_sec));
                        // Drops are discrete (critical) queue overflows only.
                        ui.label(format!(
                            "Queue drops: {} (hb {} / other {})",
                            self.stats.dropped.load(Ordering::Relaxed),
                            self.stats.dropped_heartbeat.load(Ordering::Relaxed),
                            self.stats.dropped_other.load(Ordering::Relaxed),
                        ));
                    });
            });
    }

    // HOLD / RTL safety buttons — only when Connected and armed.
    fn show_safety_ui(&mut self, ui: &mut egui::Ui, link: LinkState) {
        let armed = link == LinkState::Connected
            && self
                .vehicles
                .current()
                .is_some_and(|veh| veh.last_base_mode.is_some_and(armed_from_base_mode));
        let can_command = armed && !self.replay;
        ui.horizontal(|ui| {
            ui.add_enabled_ui(can_command, |ui| {
                if ui
                    .button("Hold")
                    .on_hover_text("MAV_CMD_DO_SET_MODE → AUTO LOITER (hold position)")
                    .clicked()
                {
                    self.send_mode_command(SafetyMode::Hold);
                }
                if ui
                    .button("RTL")
                    .on_hover_text("MAV_CMD_DO_SET_MODE → AUTO RTL (return to launch)")
                    .clicked()
                {
                    self.send_mode_command(SafetyMode::Rtl);
                }
            });
        });
        match self.cmd().mode {
            ModePhase::Waiting { mode, .. } => {
                let what = match mode {
                    SafetyMode::Hold => "HOLD",
                    SafetyMode::Rtl => "RTL",
                };
                ui.colored_label(COLOR_WARN, format!("Waiting for {what} ACK…"));
            }
            ModePhase::Result { mode, result, at } => {
                let what = match mode {
                    SafetyMode::Hold => "Hold",
                    SafetyMode::Rtl => "RTL",
                };
                let (color, text) = match result {
                    ModeResult::Accepted => (COLOR_OK, format!("{what}: accepted")),
                    ModeResult::Denied => (COLOR_ERR, format!("{what}: denied")),
                    ModeResult::Failed => (COLOR_ERR, format!("{what}: failed")),
                    ModeResult::TimedOut => (COLOR_WARN, format!("{what}: timeout")),
                };
                show_fading_result(ui, color, &text, at, Instant::now());
            }
            ModePhase::Idle => {}
        }
    }

    // Confirmation dialog + result line.
    fn show_arm_ui(&mut self, ui: &mut egui::Ui, link: LinkState) {
        let link_connected = link == LinkState::Connected;
        let armed = link_connected
            && self
                .vehicles
                .current()
                .is_some_and(|veh| veh.last_base_mode.is_some_and(armed_from_base_mode));
        let waiting = matches!(self.cmd().arm, ArmPhase::Waiting { .. });
        let (can_arm, can_disarm) = arm_buttons_enabled(
            link_connected,
            self.replay,
            self.command_target().is_some(),
            armed,
            waiting,
        );
        ui.horizontal(|ui| {
            ui.add_enabled_ui(can_arm, |ui| {
                if ui
                    .button("Arm")
                    .on_hover_text("Send MAV_CMD_COMPONENT_ARM_DISARM (arm)")
                    .clicked()
                {
                    self.set_cmd(|s| s.arm = ArmPhase::Confirm(true));
                }
            });
            ui.add_enabled_ui(can_disarm, |ui| {
                if ui
                    .button("Disarm")
                    .on_hover_text("Send MAV_CMD_COMPONENT_ARM_DISARM (disarm)")
                    .clicked()
                {
                    self.set_cmd(|s| s.arm = ArmPhase::Confirm(false));
                }
            });
        });
        if self.replay {
            ui.colored_label(COLOR_MUTED, "Commands disabled in replay");
        }

        // Result / progress line
        match self.cmd().arm {
            ArmPhase::Waiting { arm, .. } => {
                ui.colored_label(
                    COLOR_WARN,
                    format!("Waiting for {} ACK…", if arm { "ARM" } else { "DISARM" }),
                );
            }
            ArmPhase::Result { arm, result, at } => {
                let what = if arm { "Arm" } else { "Disarm" };
                let (color, text) = match result {
                    ArmResult::Accepted => (COLOR_OK, format!("{what}: accepted")),
                    ArmResult::Denied => (COLOR_ERR, format!("{what}: denied")),
                    ArmResult::Failed => (COLOR_ERR, format!("{what}: failed")),
                    ArmResult::TimedOut => (COLOR_WARN, format!("{what}: timeout")),
                };
                show_fading_result(ui, color, &text, at, Instant::now());
            }
            _ => {}
        }

        // Modal-style confirmation (egui Window on the shared context)
        if let ArmPhase::Confirm(arm) = self.cmd().arm {
            let mut open = true;
            let mut confirmed = false;
            let flying = is_flying(
                self.direction_readout().ground_speed,
                self.vehicles
                    .current()
                    .and_then(|veh| veh.telemetry.relative_alt_m),
            );
            // Stronger wording when the vehicle is airborne (esp. disarm).
            let title = match (arm, flying) {
                (true, true) => "Arm while flying?",
                (true, false) => "Arm vehicle?",
                (false, true) => "Disarm while flying?",
                (false, false) => "Disarm vehicle?",
            };
            let body = match (arm, flying) {
                (true, true) => {
                    "Vehicle reports airborne (speed/altitude). Arm MAV_CMD_COMPONENT_ARM_DISARM anyway?"
                }
                (true, false) => "Send MAV_CMD_COMPONENT_ARM_DISARM (arm)?",
                (false, true) => {
                    "VEHICLE IS AIRBORNE — disarm will cut motors in flight. Send MAV_CMD_COMPONENT_ARM_DISARM (disarm)?"
                }
                (false, false) => "Send MAV_CMD_COMPONENT_ARM_DISARM (disarm)?",
            };
            let response = egui::Window::new(title)
                .collapsible(false)
                .resizable(false)
                .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
                .show(ui.ctx(), |ui| {
                    if flying {
                        ui.colored_label(COLOR_ARMED, body);
                    } else {
                        ui.label(body);
                    }
                    ui.horizontal(|ui| {
                        if ui.button("Cancel").clicked() {
                            confirmed = false;
                            open = false;
                        }
                        let confirm_label = if arm {
                            "Confirm"
                        } else if flying {
                            "Disarm anyway"
                        } else {
                            "Confirm"
                        };
                        if ui.button(confirm_label).clicked() {
                            confirmed = true;
                            open = false;
                        }
                    });
                });
            // Window closed with the X (or Esc): treat as cancel
            if let Some(inner) = response
                && inner.response.clicked()
            {
                open = false;
            }
            if confirmed {
                self.send_arm_command(arm);
            } else if !open {
                self.set_cmd(|s| s.arm = ArmPhase::Idle);
            }
        }
    }

    // Mission plan controls: Plan toggle, waypoint count, Upload / Clear, status.
    fn show_mission_ui(&mut self, ui: &mut egui::Ui, link: LinkState) {
        let can_command = link == LinkState::Connected && !self.replay;
        let uploading = matches!(
            self.cmd().upload,
            MissionPhase::CountSent { .. } | MissionPhase::Transferring { .. }
        );
        let wire_count = self.mission_item_count();
        let can_upload = upload_enabled(can_command, false, uploading, wire_count);

        ui.horizontal(|ui| {
            let plan_mode = self.vehicles.current().is_some_and(|veh| veh.plan_mode);
            if ui
                .selectable_label(plan_mode, "Plan")
                .on_hover_text("Left-click map to add waypoint, right-click to remove")
                .clicked()
                && let Some(veh) = self.vehicles.current_mut()
            {
                veh.plan_mode = !veh.plan_mode;
            }
            let wp_count = self.vehicles.current().map_or(0, |veh| veh.waypoints.len());
            ui.label(format!("{wp_count} WP / {wire_count} items"));
        });
        if self.vehicles.current().is_some_and(|veh| veh.plan_mode) {
            ui.horizontal(|ui| {
                ui.label("Alt (m)");
                if let Some(veh) = self.vehicles.current_mut() {
                    ui.add(
                        egui::DragValue::new(&mut veh.plan_alt_m)
                            .range(1.0..=500.0)
                            .speed(1.0)
                            .suffix(" m"),
                    );
                }
            });
            ui.horizontal(|ui| {
                if let Some(veh) = self.vehicles.current_mut() {
                    ui.checkbox(&mut veh.include_takeoff, "Takeoff")
                        .on_hover_text("Prepend MAV_CMD_NAV_TAKEOFF at the first waypoint");
                    ui.checkbox(&mut veh.include_rtl, "RTL")
                        .on_hover_text("Append MAV_CMD_NAV_RETURN_TO_LAUNCH");
                }
            });
            ui.colored_label(COLOR_ARMED, "Left-click add · right-click remove");
        }

        ui.horizontal(|ui| {
            ui.add_enabled_ui(can_upload, |ui| {
                if ui
                    .button("Upload")
                    .on_hover_text(if wire_count == 0 {
                        "Add at least one waypoint before uploading"
                    } else {
                        "Send MISSION_COUNT + items to the vehicle"
                    })
                    .clicked()
                {
                    self.start_mission_upload();
                }
            });
            if ui.button("Clear plan").clicked() {
                if let Some(veh) = self.vehicles.current_mut() {
                    veh.waypoints.clear();
                }
                self.set_cmd(|s| {
                    s.upload = MissionPhase::Idle;
                    s.start = StartPhase::Idle;
                });
            }
        });

        // Start only after a successful upload of the current plan
        if can_command
            && matches!(
                self.cmd().upload,
                MissionPhase::Result {
                    result: MissionResult::Accepted,
                    ..
                }
            )
            && matches!(
                self.cmd().start,
                StartPhase::Idle | StartPhase::Result { .. }
            )
            && ui
                .button("Start mission")
                .on_hover_text("Send MAV_CMD_MISSION_START (seq 0)")
                .clicked()
        {
            self.start_mission();
        }
        if !can_command && self.replay {
            ui.colored_label(COLOR_MUTED, "Mission disabled in replay");
        }

        // Current WP only while the vehicle is actually in AUTO MISSION
        if in_auto_mission(self.vehicles.current().and_then(|veh| veh.last_custom_mode))
            && let Some(seq) = self.vehicles.current().and_then(|veh| veh.mission_current)
        {
            ui.colored_label(theme::PRIMARY, format!("Current WP: {seq}"));
        }

        match self.cmd().upload {
            MissionPhase::CountSent { .. } => {
                ui.colored_label(COLOR_WARN, "Mission: waiting for request…");
            }
            MissionPhase::Transferring { sent, .. } => {
                ui.colored_label(
                    COLOR_WARN,
                    format!(
                        "Mission: transferring {sent}/{}…",
                        self.mission_item_count()
                    ),
                );
            }
            MissionPhase::Result { result, at } => {
                let (color, text) = match result {
                    MissionResult::Accepted => (COLOR_OK, "Mission: accepted".to_string()),
                    MissionResult::Denied => (COLOR_ERR, "Mission: denied".to_string()),
                    MissionResult::Failed => (COLOR_ERR, "Mission: failed".to_string()),
                    MissionResult::TimedOut => (COLOR_WARN, "Mission: timeout".to_string()),
                };
                show_fading_result(ui, color, &text, at, Instant::now());
            }
            MissionPhase::NoPlan => {
                ui.colored_label(
                    COLOR_ERR,
                    "Mission: no waypoints — enable Plan and left-click the map",
                );
            }
            MissionPhase::Idle => {}
        }

        match self.cmd().start {
            StartPhase::Waiting { .. } => {
                ui.colored_label(COLOR_WARN, "Start: waiting for ACK…");
            }
            StartPhase::Result { result, at } => {
                let (color, text) = match result {
                    MissionResult::Accepted => (COLOR_OK, "Start: accepted".to_string()),
                    MissionResult::Denied => (COLOR_ERR, "Start: denied".to_string()),
                    MissionResult::Failed => (COLOR_ERR, "Start: failed".to_string()),
                    MissionResult::TimedOut => (COLOR_WARN, "Start: timeout".to_string()),
                };
                show_fading_result(ui, color, &text, at, Instant::now());
            }
            StartPhase::Idle => {}
        }
    }
}
