//! Central map panel: tiles, vehicle marker, trail, mission path, legend,
//! control cluster and plan-mode click editing.
use super::*;
use walkers::sources::{OpenStreetMap, OpenTopoMap, OpenTopoServer};

impl GcsApp {
    pub(super) fn show_center(&mut self, ui: &mut egui::Ui) {
        // Explicit "no vehicle" state — never a frozen empty map (spec §9).
        if self.vehicles.is_empty() {
            ui.centered_and_justified(|ui| {
                ui.vertical_centered(|ui| {
                    ui.label(theme::heading("No vehicle connected"));
                    ui.label(theme::label_2("Waiting for a heartbeat on any endpoint…"));
                });
            });
            return;
        }

        // --- Map control cluster (spec §5) ---
        ui.horizontal(|ui| {
            if ui.small_button("+").on_hover_text("Zoom in").clicked() {
                let _ = self.map_memory.zoom_in();
            }
            if ui.small_button("−").on_hover_text("Zoom out").clicked() {
                let _ = self.map_memory.zoom_out();
            }
            if ui
                .button("Recenter")
                .on_hover_text("Follow the vehicle's current position")
                .clicked()
            {
                self.map_memory.follow_my_position();
            }
            if ui
                .button("Fit mission")
                .on_hover_text("Frame all planned waypoints")
                .clicked()
            {
                self.fit_mission();
            }
            if ui
                .button("Clear trail")
                .on_hover_text("Remove the breadcrumb path drawn on the map")
                .clicked()
                && let Some(veh) = self.vehicles.current_mut()
            {
                veh.breadcrumb.clear();
            }

            ui.separator();
            ui.checkbox(&mut self.show_trail, "Trail")
                .on_hover_text("Draw the flown breadcrumb on the map");
            ui.checkbox(&mut self.show_path, "Path")
                .on_hover_text("Draw the planned mission path");

            ui.separator();
            ui.label(theme::label_2("Layer"));
            if ui
                .selectable_label(self.map_layer == MapLayer::Street, MapLayer::Street.name())
                .clicked()
            {
                self.set_map_layer(MapLayer::Street, ui.ctx().clone());
            }
            if ui
                .selectable_label(self.map_layer == MapLayer::Topo, MapLayer::Topo.name())
                .clicked()
            {
                self.set_map_layer(MapLayer::Topo, ui.ctx().clone());
            }

            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                let attribution = match self.map_layer {
                    MapLayer::Street => "© OpenStreetMap contributors",
                    MapLayer::Topo => "© OpenTopoMap, SRTM | © OpenStreetMap",
                };
                let url = match self.map_layer {
                    MapLayer::Street => "https://www.openstreetmap.org/copyright",
                    MapLayer::Topo => "https://www.opentopomap.org/about",
                };
                ui.hyperlink_to(attribution, url);
            });
        });

        // Plan-mode banner + transient waypoint feedback (spec §5).
        if self.vehicles.current().is_some_and(|veh| veh.plan_mode) {
            ui.colored_label(
                theme::WARNING,
                "PLAN MODE — left-click map: add waypoint · right-click: remove",
            );
        }
        if let Some((text, at)) = &self.plan_flash
            && at.elapsed() < Duration::from_secs(3)
        {
            ui.colored_label(theme::PRIMARY, text);
        }

        // No map until a real position arrives: never fall back to (0, 0).
        let has_fix = self
            .vehicles
            .current()
            .is_some_and(|veh| veh.telemetry.has_fix);
        if !has_fix {
            ui.centered_and_justified(|ui| {
                ui.vertical_centered(|ui| {
                    ui.label(theme::label_2("Waiting for GPS position fix…"));
                    ui.label(theme::label_2(
                        "The map centers on the vehicle once a fix arrives",
                    ));
                });
            });
            return;
        }
        let Some(veh) = self.vehicles.current() else {
            return;
        };
        let t = &veh.telemetry;
        let position = lon_lat(t.lon, t.lat);
        let map = ui.add(Map::new(
            Some(&mut self.tiles),
            &mut self.map_memory,
            position,
        ));
        // Project the real vehicle coordinates onto the map viewport so the
        // marker stays at its geographical location even when the map is panned.
        let projector = walkers::Projector::new(map.rect, &self.map_memory, position);
        let screen_pos = projector.project(position);
        let origin = egui::Pos2::new(screen_pos.x, screen_pos.y);
        let painter = ui.painter_at(map.rect);
        if self.show_trail {
            draw_breadcrumb(&painter, &projector, &veh.breadcrumb);
        }
        if self.show_path {
            // Completed waypoints green, current amber, future blue (spec §5).
            let current = in_auto_mission(veh.last_custom_mode)
                .then_some(veh.mission_current)
                .flatten();
            draw_mission(&painter, &projector, &veh.waypoints, current);
        }
        // Home marker: first valid fix (see `VehicleState::home`)
        if let Some(home) = veh.home {
            let hp = projector.project(lon_lat(home[1], home[0]));
            let home_pos = egui::Pos2::new(hp.x, hp.y);
            painter.circle_filled(home_pos, 6.0, COLOR_HOME);
            painter.circle_stroke(home_pos, 7.5, egui::Stroke::new(1.5, egui::Color32::BLACK));
            painter.text(
                home_pos + egui::vec2(10.0, -6.0),
                egui::Align2::LEFT_CENTER,
                "Home",
                egui::FontId::proportional(11.0),
                COLOR_HOME,
            );
        }

        // Three independent directions on the map (heading = aircraft marker)
        let dirs = self.direction_readout();
        let now = Instant::now();
        let att_fresh = stale_marker(t.last_attitude, now).is_empty() && t.last_attitude.is_some();
        let pos_fresh = stale_marker(t.last_position, now).is_empty() && t.last_position.is_some();
        if pos_fresh && let Some(track) = dirs.track {
            draw_bearing_ray(&painter, origin, track, 40.0, COLOR_TRACK, "GS");
        }
        if pos_fresh
            && let Some(bearing) = dirs.mission_bearing
            && in_auto_mission(veh.last_custom_mode)
        {
            draw_bearing_ray(&painter, origin, bearing, 48.0, COLOR_BEARING, "WP");
        }
        if att_fresh {
            draw_vehicle(&painter, origin, t.yaw_deg);
        } else {
            // No fresh heading: grey placeholder so the marker does not
            // freeze on a stale yaw while still showing position.
            painter.circle_filled(origin, 5.0, egui::Color32::GRAY);
        }
        draw_map_legend(
            &painter,
            map.rect,
            in_auto_mission(veh.last_custom_mode),
            self.show_trail && veh.breadcrumb.len() >= 2,
            self.show_path && !veh.waypoints.is_empty(),
            veh.home.is_some(),
        );

        // Last use of the immutable vehicle borrow above: from here on the
        // registry may be borrowed mutably for plan-mode edits.
        let plan_mode = veh.plan_mode;

        // Plan mode: primary click adds a waypoint, secondary removes the nearest
        if plan_mode {
            if map.clicked_by(egui::PointerButton::Primary)
                && let Some(pos) = map.interact_pointer_pos()
            {
                let geo = projector.unproject(pos.to_vec2());
                // walkers Position: x() = lon, y() = lat
                if valid_gps(geo.y(), geo.x())
                    && let Some(veh) = self.vehicles.current_mut()
                {
                    let alt_m = veh.plan_alt_m;
                    veh.waypoints.push(Waypoint {
                        lat: geo.y(),
                        lon: geo.x(),
                        alt_m,
                    });
                    let n = veh.waypoints.len();
                    self.plan_flash = Some((format!("Waypoint {n} added"), Instant::now()));
                }
            }
            if map.clicked_by(egui::PointerButton::Secondary)
                && let Some(pos) = map.interact_pointer_pos()
            {
                let nearest = self.vehicles.current().and_then(|veh| {
                    let projected: Vec<(f32, f32)> = veh
                        .waypoints
                        .iter()
                        .map(|wp| {
                            let v = projector.project(lon_lat(wp.lon, wp.lat));
                            (v.x, v.y)
                        })
                        .collect();
                    nearest_waypoint_screen((pos.x, pos.y), &projected, WP_REMOVE_RADIUS_PX)
                });
                if let Some(idx) = nearest
                    && let Some(veh) = self.vehicles.current_mut()
                {
                    veh.waypoints.remove(idx);
                    self.plan_flash =
                        Some((format!("Waypoint {} removed", idx + 1), Instant::now()));
                }
            }
        }
    }

    // Swap the tile source (Street ↔ Topo). HttpTiles is rebuilt because the
    // source is a type parameter baked in at construction (spec §5).
    fn set_map_layer(&mut self, layer: MapLayer, ctx: egui::Context) {
        if self.map_layer == layer {
            return;
        }
        self.map_layer = layer;
        self.tiles = match layer {
            MapLayer::Street => HttpTiles::new(OpenStreetMap, ctx),
            MapLayer::Topo => HttpTiles::new(OpenTopoMap(OpenTopoServer::A), ctx),
        };
    }

    // Frame all planned waypoints: center the map on their bbox and pick a
    // zoom that fits the span (spec §5 "Fit mission").
    fn fit_mission(&mut self) {
        let Some(veh) = self.vehicles.current() else {
            return;
        };
        if veh.waypoints.is_empty() {
            self.plan_flash = Some(("No waypoints to fit".into(), Instant::now()));
            return;
        }
        let mut min_lat = f64::MAX;
        let mut max_lat = f64::MIN;
        let mut min_lon = f64::MAX;
        let mut max_lon = f64::MIN;
        for wp in &veh.waypoints {
            min_lat = min_lat.min(wp.lat);
            max_lat = max_lat.max(wp.lat);
            min_lon = min_lon.min(wp.lon);
            max_lon = max_lon.max(wp.lon);
        }
        let mid_lat = (min_lat + max_lat) * 0.5;
        let mid_lon = (min_lon + max_lon) * 0.5;
        // Rough degrees → zoom: fit the larger span into ~80 % of the view.
        let span = (max_lat - min_lat).max(max_lon - min_lon).max(1e-6);
        let zoom = ((360.0 / span).log2() - 0.3).clamp(2.0, 20.0);
        self.map_memory.center_at(lon_lat(mid_lon, mid_lat));
        let _ = self.map_memory.set_zoom(zoom);
    }
}
