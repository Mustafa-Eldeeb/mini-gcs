//! Vehicle domain: one state struct per vehicle plus the registry that keeps
//! concurrent vehicles isolated from each other.
//!
//! Every telemetry event carries a [`Scope`]; the UI looks up the entry the
//! scope names and mutates only that entry, so a frame from vehicle A can
//! never land in vehicle B (see `VehicleRegistry::entry`).

use crate::ids::VehicleKey;

use crate::mission::Waypoint;
use crate::telemetry::Telemetry;
use std::collections::{BTreeMap, VecDeque};
use std::time::Instant;

/// Everything the operator sees for a single vehicle. Owned by the UI thread;
/// there is no lock because only the UI thread touches it.
pub struct VehicleState {
    pub telemetry: Telemetry,
    /// Arrival time of the last heartbeat, as stamped by the receiver thread.
    pub last_heartbeat: Option<Instant>,
    /// Raw `HEARTBEAT.base_mode` (None = never seen / legacy log).
    pub last_base_mode: Option<u8>,
    /// Raw `HEARTBEAT.custom_mode` (PX4 flight mode).
    pub last_custom_mode: Option<u32>,
    /// Relative-altitude plot samples `[t seconds since session start, m AGL]`.
    pub altitude: VecDeque<[f64; 2]>,
    /// Ground-speed plot samples `[t seconds since session start, m/s]`.
    pub speed_hist: VecDeque<[f64; 2]>,
    /// Battery-voltage plot samples `[t seconds since session start, V]`.
    pub battery_hist: VecDeque<[f64; 2]>,
    /// Map trail of recent fixes `[lat, lon]`, sampled by distance.
    pub breadcrumb: VecDeque<[f64; 2]>,
    /// Latched home position `[lat, lon]` from the first valid GPS fix.
    pub home: Option<[f64; 2]>,
    /// Operator mission plan for this vehicle (empty until Plan mode is used).
    pub waypoints: Vec<Waypoint>,
    /// True while left-click on the map appends a waypoint.
    pub plan_mode: bool,
    /// Default altitude for new plan-mode clicks (metres AGL).
    pub plan_alt_m: f32,
    /// Expand the uploaded mission with takeoff first / RTL last.
    pub include_takeoff: bool,
    pub include_rtl: bool,
    /// Last `MISSION_CURRENT.seq` seen from the vehicle.
    pub mission_current: Option<u16>,
    /// Instant of the last latest-value sample applied (avoid re-apply each frame).
    pub applied_att: Option<Instant>,
    pub applied_pos: Option<Instant>,
}

impl Default for VehicleState {
    fn default() -> Self {
        Self {
            telemetry: Telemetry::default(),
            last_heartbeat: None,
            last_base_mode: None,
            last_custom_mode: None,
            altitude: VecDeque::new(),
            speed_hist: VecDeque::new(),
            battery_hist: VecDeque::new(),
            breadcrumb: VecDeque::new(),
            home: None,
            waypoints: Vec::new(),
            plan_mode: false,
            plan_alt_m: crate::mission::DEFAULT_MISSION_ALT_M,
            include_takeoff: false,
            include_rtl: false,
            mission_current: None,
            applied_att: None,
            applied_pos: None,
        }
    }
}

/// All known vehicles plus the operator's current selection.
///
/// `BTreeMap` (not `HashMap`) so the vehicle selector renders in a stable
/// order instead of shuffling between frames.
#[derive(Default)]
pub struct VehicleRegistry {
    vehicles: BTreeMap<VehicleKey, VehicleState>,
    selected: Option<VehicleKey>,
}

// The registry API is wider than the UI needs today: `get`/`contains`/
// `states`/`is_empty`/`remove` are exercised by tests and by the command and
// mission services that key their state per vehicle.
#[allow(dead_code)]
impl VehicleRegistry {
    /// Returns the state for `key`, creating an empty entry on first sight.
    /// The first vehicle that appears becomes the selection.
    pub fn entry(&mut self, key: VehicleKey) -> &mut VehicleState {
        if self.selected.is_none() {
            self.selected = Some(key);
        }
        self.vehicles.entry(key).or_default()
    }

    pub fn get(&self, key: VehicleKey) -> Option<&VehicleState> {
        self.vehicles.get(&key)
    }

    pub fn get_mut(&mut self, key: VehicleKey) -> Option<&mut VehicleState> {
        self.vehicles.get_mut(&key)
    }

    pub fn contains(&self, key: VehicleKey) -> bool {
        self.vehicles.contains_key(&key)
    }

    pub fn selected(&self) -> Option<VehicleKey> {
        self.selected
    }

    /// Operator picked a vehicle in the selector.
    pub fn select(&mut self, key: VehicleKey) {
        if self.vehicles.contains_key(&key) {
            self.selected = Some(key);
        }
    }

    pub fn current(&self) -> Option<&VehicleState> {
        let key = self.selected?;
        self.vehicles.get(&key)
    }

    pub fn current_mut(&mut self) -> Option<&mut VehicleState> {
        let key = self.selected?;
        self.vehicles.get_mut(&key)
    }

    pub fn keys(&self) -> impl Iterator<Item = VehicleKey> + '_ {
        self.vehicles.keys().copied()
    }

    pub fn states(&self) -> impl Iterator<Item = (VehicleKey, &VehicleState)> + '_ {
        self.vehicles.iter().map(|(k, v)| (*k, v))
    }

    pub fn len(&self) -> usize {
        self.vehicles.len()
    }

    pub fn is_empty(&self) -> bool {
        self.vehicles.is_empty()
    }

    /// Drops a vehicle that has gone away for good; the selection moves to
    /// the first remaining vehicle (or clears).
    pub fn remove(&mut self, key: VehicleKey) -> Option<VehicleState> {
        let state = self.vehicles.remove(&key);
        if self.selected == Some(key) {
            self.selected = self.vehicles.keys().next().copied();
        }
        state
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ids::EndpointId;

    const A: VehicleKey = VehicleKey {
        endpoint: EndpointId::MAIN,
        sysid: 1,
    };
    const B: VehicleKey = VehicleKey {
        endpoint: EndpointId::MAIN,
        sysid: 2,
    };

    #[test]
    fn entries_are_isolated_per_vehicle() {
        let mut reg = VehicleRegistry::default();
        reg.entry(A).mission_current = Some(3);
        reg.entry(B).mission_current = Some(9);

        assert_eq!(reg.get(A).unwrap().mission_current, Some(3));
        assert_eq!(reg.get(B).unwrap().mission_current, Some(9));
        assert_eq!(reg.len(), 2);
    }

    #[test]
    fn first_vehicle_is_auto_selected_and_remove_reselects() {
        let mut reg = VehicleRegistry::default();
        reg.entry(A);
        assert_eq!(reg.selected(), Some(A));

        reg.entry(B);
        assert_eq!(reg.selected(), Some(A));

        reg.remove(A);
        assert_eq!(reg.selected(), Some(B));
        assert_eq!(reg.len(), 1);

        reg.remove(B);
        assert_eq!(reg.selected(), None);
        assert!(reg.current().is_none());
    }

    #[test]
    fn select_ignores_unknown_keys() {
        let mut reg = VehicleRegistry::default();
        reg.entry(A);
        reg.select(B);
        assert_eq!(reg.selected(), Some(A));
    }

    #[test]
    fn keys_and_states_iterate_in_stable_order() {
        let mut reg = VehicleRegistry::default();
        reg.entry(B);
        reg.entry(A);
        let keys: Vec<VehicleKey> = reg.keys().collect();
        assert_eq!(keys, vec![A, B]);
        assert_eq!(reg.states().count(), 2);
    }

    #[test]
    fn default_plan_altitude_comes_from_mission_defaults() {
        let state = VehicleState::default();
        assert_eq!(state.plan_alt_m, crate::mission::DEFAULT_MISSION_ALT_M);
        assert!(!state.plan_mode);
        assert!(state.waypoints.is_empty());
    }

    #[test]
    fn commandable_key_rules() {
        assert!(A.is_commandable());
        assert!(
            !VehicleKey {
                endpoint: EndpointId::MAIN,
                sysid: 0
            }
            .is_commandable()
        );
        assert!(
            !VehicleKey {
                endpoint: EndpointId::MAIN,
                sysid: 255
            }
            .is_commandable()
        );
    }
}
