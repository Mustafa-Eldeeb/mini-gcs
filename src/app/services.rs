//! Command service: owns every MAVLink command the operator can issue, the
//! ACK bookkeeping behind each flow and the timeouts that end a wait.
//!
//! The UI hands over [`Request`]s on an unbounded channel (a render frame must
//! never block on the link) and reads the shared [`State`] for display. This
//! module is the only place that builds and sends commands, so the UI carries
//! no transport dependency at all.
//!
//! The outbound link arrives as a closure instead of an `Arc<SharedConn>`:
//! that keeps this module out of `transport` (transport already depends on the
//! runtime used here for event delivery) and lets tests record messages
//! without a socket.

use crate::commands::{
    ARM_ACK_TIMEOUT_MS, ArmPhase, ArmResult, ModePhase, ModeResult, Request, SafetyMode, State,
    ack_timed_out,
};
use crate::ids::{Scope, VehicleKey};
use crate::mission::{
    MISSION_TIMEOUT_MS, MissionPhase, MissionResult, PlannedItem, StartPhase, mission_timed_out,
};
use crate::protocol::{
    arm_disarm_message, arm_result_from_ack, mission_count_message, mission_item_for_request,
    mission_result_from_ack, mission_start_message, mission_start_result_from_ack,
    mode_result_from_ack, set_mode_message,
};
use crate::runtime::forward;
use crate::telemetry::{Event, LatestStore, Stats, TelemetryEvent};
use mavlink::dialects::common::MavMessage;
use std::sync::{Arc, Mutex, mpsc};
use std::thread;
use std::time::{Duration, Instant};

// Waits for ACKs. Production defaults come from the domain constants; tests
// shorten them so no test sleeps for seconds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    pub ack: Duration,
    pub mission: Duration,
}

impl Default for Timeouts {
    fn default() -> Self {
        Self {
            ack: Duration::from_millis(ARM_ACK_TIMEOUT_MS),
            mission: Duration::from_millis(MISSION_TIMEOUT_MS),
        }
    }
}

// Anything that can put one message on the wire: the real link registry in
// production (routing by the vehicle's endpoint), a recording closure in
// tests. The target key is passed so multi-endpoint links stay addressable.
pub type Outbound = Arc<dyn Fn(VehicleKey, &MavMessage) -> Result<(), String> + Send + Sync>;

// The upload currently in flight: the items the vehicle may still pull.
struct Upload {
    key: VehicleKey,
    items: Vec<PlannedItem>,
}

// Runs the command/mission flows. One instance, one thread.
pub struct Service {
    send: Outbound,
    events: mpsc::SyncSender<Event>,
    stats: Arc<Stats>,
    latest: Arc<LatestStore>,
    state: Arc<Mutex<State>>,
    timeouts: Timeouts,
    upload: Option<Upload>,
}

impl Service {
    pub fn new(
        send: Outbound,
        events: mpsc::SyncSender<Event>,
        stats: Arc<Stats>,
        latest: Arc<LatestStore>,
        state: Arc<Mutex<State>>,
    ) -> Self {
        Self::with_timeouts(send, events, stats, latest, state, Timeouts::default())
    }

    pub fn with_timeouts(
        send: Outbound,
        events: mpsc::SyncSender<Event>,
        stats: Arc<Stats>,
        latest: Arc<LatestStore>,
        state: Arc<Mutex<State>>,
        timeouts: Timeouts,
    ) -> Self {
        Self {
            send,
            events,
            stats,
            latest,
            state,
            timeouts,
            upload: None,
        }
    }

    fn state(&self) -> State {
        *self.state.lock().unwrap_or_else(|e| e.into_inner())
    }

    fn with_state<R>(&self, f: impl FnOnce(&mut State) -> R) -> R {
        f(&mut self.state.lock().unwrap_or_else(|e| e.into_inner()))
    }

    // Puts one message on the link. On failure the error is reported on the
    // endpoint (the UI shows it) and the caller ends its flow in Failed.
    fn try_send(&self, key: VehicleKey, what: &str, msg: &MavMessage) -> bool {
        match (self.send)(key, msg) {
            Ok(()) => true,
            Err(err) => {
                let error = format!("{what}: {err}");
                let _ = forward(
                    &self.events,
                    Event::now(
                        Scope::endpoint(key.endpoint),
                        TelemetryEvent::TxError(Some(error)),
                    ),
                    &self.stats,
                    &self.latest,
                );
                false
            }
        }
    }

    // One operator request or one piece of inbound protocol traffic.
    pub fn handle(&mut self, request: Request) {
        match request {
            Request::Arm { key, arm } => self.arm(key, arm),
            Request::SetMode { key, mode } => self.set_mode(key, mode),
            Request::UploadMission { key, items } => self.begin_upload(key, items),
            Request::StartMission { key } => self.start_mission(key),
            Request::CommandAck {
                key,
                command,
                result,
            } => self.command_ack(key, command, result),
            Request::PullMissionItem { key, seq } => self.mission_request(key, seq),
            Request::MissionAck { key, result } => self.mission_ack(key, result),
        }
    }

    fn arm(&mut self, key: VehicleKey, arm: bool) {
        // No stacked commands: an ACK is already in flight.
        if matches!(self.state().arm, ArmPhase::Waiting { .. }) {
            return;
        }
        let failed = || ArmPhase::Result {
            arm,
            result: ArmResult::Failed,
            at: Instant::now(),
        };
        if !key.is_commandable() {
            self.with_state(|s| s.arm = failed());
            return;
        }
        let msg = arm_disarm_message(arm, key.sysid);
        if self.try_send(key, "command send", &msg) {
            self.with_state(|s| {
                s.arm = ArmPhase::Waiting {
                    arm,
                    key,
                    sent_at: Instant::now(),
                }
            });
        } else {
            self.with_state(|s| s.arm = failed());
        }
    }

    fn set_mode(&mut self, key: VehicleKey, mode: SafetyMode) {
        if matches!(self.state().mode, ModePhase::Waiting { .. }) {
            return;
        }
        let failed = || ModePhase::Result {
            mode,
            result: ModeResult::Failed,
            at: Instant::now(),
        };
        if !key.is_commandable() {
            self.with_state(|s| s.mode = failed());
            return;
        }
        let msg = set_mode_message(mode, key.sysid);
        if self.try_send(key, "mode send", &msg) {
            self.with_state(|s| {
                s.mode = ModePhase::Waiting {
                    mode,
                    key,
                    sent_at: Instant::now(),
                }
            });
        } else {
            self.with_state(|s| s.mode = failed());
        }
    }

    fn begin_upload(&mut self, key: VehicleKey, items: Vec<PlannedItem>) {
        if matches!(
            self.state().upload,
            MissionPhase::CountSent { .. } | MissionPhase::Transferring { .. }
        ) {
            return;
        }
        let failed = || MissionPhase::Result {
            result: MissionResult::Failed,
            at: Instant::now(),
        };
        if !key.is_commandable() {
            self.with_state(|s| s.upload = failed());
            return;
        }
        if items.is_empty() {
            // Empty plan: never send MISSION_COUNT 0 (that clears the mission).
            self.with_state(|s| s.upload = MissionPhase::NoPlan);
            return;
        }
        let count = u16::try_from(items.len()).unwrap_or(u16::MAX);
        let msg = mission_count_message(count, key.sysid);
        if self.try_send(key, "mission count send", &msg) {
            self.upload = Some(Upload { key, items });
            self.with_state(|s| {
                s.upload = MissionPhase::CountSent {
                    key,
                    sent_at: Instant::now(),
                };
                s.start = StartPhase::Idle;
            });
        } else {
            self.with_state(|s| s.upload = failed());
        }
    }

    // Vehicle pulled item `seq` during upload: answer with MISSION_ITEM_INT.
    fn mission_request(&mut self, key: VehicleKey, seq: u16) {
        // Resolve the answer while the upload borrow is scoped, then mutate.
        let answer = {
            let Some(upload) = self.upload.as_ref() else {
                return;
            };
            if upload.key != key {
                return;
            }
            if !matches!(
                self.state().upload,
                MissionPhase::CountSent { .. } | MissionPhase::Transferring { .. }
            ) {
                return;
            }
            mission_item_for_request(seq, &upload.items, key.sysid)
        };
        let Some(msg) = answer else {
            // Out-of-range request: stop rather than loop forever.
            self.upload = None;
            self.with_state(|s| {
                s.upload = MissionPhase::Result {
                    result: MissionResult::Failed,
                    at: Instant::now(),
                }
            });
            return;
        };
        if self.try_send(key, "mission item send", &msg) {
            self.with_state(|s| {
                s.upload = MissionPhase::Transferring {
                    key,
                    sent_at: Instant::now(),
                    sent: seq.saturating_add(1),
                }
            });
        } else {
            self.upload = None;
            self.with_state(|s| {
                s.upload = MissionPhase::Result {
                    result: MissionResult::Failed,
                    at: Instant::now(),
                }
            });
        }
    }

    fn mission_ack(&mut self, key: VehicleKey, result: u8) {
        if self.upload.as_ref().is_none_or(|upload| upload.key != key) {
            return;
        }
        if !matches!(
            self.state().upload,
            MissionPhase::CountSent { .. } | MissionPhase::Transferring { .. }
        ) {
            return;
        }
        self.upload = None;
        let mapped = mission_result_from_ack(result);
        self.with_state(|s| {
            s.upload = MissionPhase::Result {
                result: mapped,
                at: Instant::now(),
            }
        });
    }

    fn command_ack(&mut self, key: VehicleKey, command: u16, result: u8) {
        let now = Instant::now();
        let state = self.state();
        // Each wait only completes on an ACK from the vehicle it was sent to.
        if let ArmPhase::Waiting {
            arm, key: waiting, ..
        } = state.arm
            && waiting == key
            && let Some(arm_result) = arm_result_from_ack(command, result)
        {
            self.with_state(|s| {
                s.arm = ArmPhase::Result {
                    arm,
                    result: arm_result,
                    at: now,
                }
            });
        }
        if let StartPhase::Waiting { key: waiting, .. } = state.start
            && waiting == key
            && let Some(start_result) = mission_start_result_from_ack(command, result)
        {
            self.with_state(|s| {
                s.start = StartPhase::Result {
                    result: start_result,
                    at: now,
                }
            });
        }
        if let ModePhase::Waiting {
            mode, key: waiting, ..
        } = state.mode
            && waiting == key
            && let Some(mode_result) = mode_result_from_ack(command, result)
        {
            self.with_state(|s| {
                s.mode = ModePhase::Result {
                    mode,
                    result: mode_result,
                    at: now,
                }
            });
        }
    }

    fn start_mission(&mut self, key: VehicleKey) {
        if matches!(self.state().start, StartPhase::Waiting { .. }) {
            return;
        }
        let failed = || StartPhase::Result {
            result: MissionResult::Failed,
            at: Instant::now(),
        };
        if !key.is_commandable() {
            self.with_state(|s| s.start = failed());
            return;
        }
        let msg = mission_start_message(key.sysid, 0);
        if self.try_send(key, "mission start send", &msg) {
            self.with_state(|s| {
                s.start = StartPhase::Waiting {
                    key,
                    sent_at: Instant::now(),
                }
            });
        } else {
            self.with_state(|s| s.start = failed());
        }
    }

    // Earliest instant at which a wait must be given up (None = nothing pending).
    pub fn next_deadline(&self) -> Option<Instant> {
        let state = self.state();
        let mut deadlines: Vec<Instant> = Vec::new();
        if let ArmPhase::Waiting { sent_at, .. } = state.arm {
            deadlines.push(sent_at + self.timeouts.ack);
        }
        if let ModePhase::Waiting { sent_at, .. } = state.mode {
            deadlines.push(sent_at + self.timeouts.ack);
        }
        if let StartPhase::Waiting { sent_at, .. } = state.start {
            deadlines.push(sent_at + self.timeouts.mission);
        }
        match state.upload {
            MissionPhase::CountSent { sent_at, .. }
            | MissionPhase::Transferring { sent_at, .. } => {
                deadlines.push(sent_at + self.timeouts.mission);
            }
            _ => {}
        }
        deadlines.into_iter().min()
    }

    // Promotes every wait that ran out of time to its TimedOut result.
    pub fn expire(&mut self) {
        let now = Instant::now();
        let state = self.state();
        if let ArmPhase::Waiting { arm, sent_at, .. } = state.arm
            && ack_timed_out(sent_at, now, self.timeouts.ack)
        {
            self.with_state(|s| {
                s.arm = ArmPhase::Result {
                    arm,
                    result: ArmResult::TimedOut,
                    at: now,
                }
            });
        }
        if let ModePhase::Waiting { mode, sent_at, .. } = state.mode
            && ack_timed_out(sent_at, now, self.timeouts.ack)
        {
            self.with_state(|s| {
                s.mode = ModePhase::Result {
                    mode,
                    result: ModeResult::TimedOut,
                    at: now,
                }
            });
        }
        if let StartPhase::Waiting { sent_at, .. } = state.start
            && mission_timed_out(sent_at, now, self.timeouts.mission)
        {
            self.with_state(|s| {
                s.start = StartPhase::Result {
                    result: MissionResult::TimedOut,
                    at: now,
                }
            });
        }
        match state.upload {
            MissionPhase::CountSent { sent_at, .. }
            | MissionPhase::Transferring { sent_at, .. }
                if mission_timed_out(sent_at, now, self.timeouts.mission) =>
            {
                self.upload = None;
                self.with_state(|s| {
                    s.upload = MissionPhase::Result {
                        result: MissionResult::TimedOut,
                        at: now,
                    }
                });
            }
            _ => {}
        }
    }
}

// The service thread: wake for the next timeout, or for the next request.
pub fn spawn_service(
    send: Outbound,
    events: mpsc::SyncSender<Event>,
    stats: Arc<Stats>,
    latest: Arc<LatestStore>,
    state: Arc<Mutex<State>>,
    requests: mpsc::Receiver<Request>,
) {
    thread::spawn(move || {
        let mut service = Service::new(send, events, stats, latest, state);
        loop {
            let wait = service
                .next_deadline()
                .map(|at| at.saturating_duration_since(Instant::now()))
                .unwrap_or_else(|| Duration::from_secs(3_600));
            match requests.recv_timeout(wait) {
                Ok(request) => service.handle(request),
                Err(mpsc::RecvTimeoutError::Timeout) => service.expire(),
                Err(mpsc::RecvTimeoutError::Disconnected) => break,
            }
        }
    });
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ids::EndpointId;
    use mavlink::dialects::common::{MavCmd, MavMissionResult, MavResult};

    const KEY: VehicleKey = VehicleKey {
        endpoint: EndpointId::MAIN,
        sysid: 1,
    };
    const OTHER: VehicleKey = VehicleKey {
        endpoint: EndpointId::MAIN,
        sysid: 2,
    };

    // Records every message instead of touching a socket.
    fn rig(timeouts: Timeouts) -> (Service, Arc<Mutex<Vec<MavMessage>>>, mpsc::Receiver<Event>) {
        let sent = Arc::new(Mutex::new(Vec::new()));
        let (tx, rx) = mpsc::sync_channel(16);
        let send = {
            let sent = Arc::clone(&sent);
            Arc::new(move |_key: VehicleKey, msg: &MavMessage| {
                sent.lock().unwrap().push(msg.clone());
                Ok(())
            }) as Outbound
        };
        let state = Arc::new(Mutex::new(State::default()));
        let service = Service::with_timeouts(
            send,
            tx,
            Arc::new(Stats::default()),
            Arc::new(LatestStore::default()),
            state,
            timeouts,
        );
        (service, sent, rx)
    }

    fn fast() -> Timeouts {
        Timeouts {
            ack: Duration::from_millis(5),
            mission: Duration::from_millis(5),
        }
    }

    fn arm_command(sent: &[MavMessage]) -> Option<(u8, f32)> {
        sent.iter().find_map(|msg| match msg {
            MavMessage::COMMAND_LONG(data)
                if data.command == MavCmd::MAV_CMD_COMPONENT_ARM_DISARM =>
            {
                Some((data.target_system, data.param1))
            }
            _ => None,
        })
    }

    #[test]
    fn arm_request_sends_once_and_ack_completes_the_wait() {
        let (mut service, sent, _rx) = rig(Timeouts::default());

        service.handle(Request::Arm {
            key: KEY,
            arm: true,
        });
        assert_eq!(arm_command(&sent.lock().unwrap()), Some((1, 1.0)));
        assert!(matches!(service.state().arm, ArmPhase::Waiting { .. }));

        // A second Arm while one is in flight is ignored (no stacked commands).
        service.handle(Request::Arm {
            key: KEY,
            arm: false,
        });
        assert_eq!(sent.lock().unwrap().len(), 1);

        service.handle(Request::CommandAck {
            key: KEY,
            command: MavCmd::MAV_CMD_COMPONENT_ARM_DISARM as u16,
            result: 0, // MAV_RESULT_ACCEPTED
        });
        assert!(matches!(
            service.state().arm,
            ArmPhase::Result {
                arm: true,
                result: ArmResult::Accepted,
                ..
            }
        ));
    }

    #[test]
    fn ack_from_another_vehicle_never_completes_the_wait() {
        let (mut service, sent, _rx) = rig(Timeouts::default());
        service.handle(Request::Arm {
            key: KEY,
            arm: true,
        });
        assert_eq!(sent.lock().unwrap().len(), 1);

        service.handle(Request::CommandAck {
            key: OTHER,
            command: MavCmd::MAV_CMD_COMPONENT_ARM_DISARM as u16,
            result: 0,
        });
        assert!(matches!(service.state().arm, ArmPhase::Waiting { .. }));
    }

    #[test]
    fn waiting_arm_times_out_when_no_ack_arrives() {
        let (mut service, _sent, _rx) = rig(fast());
        service.handle(Request::Arm {
            key: KEY,
            arm: true,
        });
        assert!(service.next_deadline().is_some());

        std::thread::sleep(Duration::from_millis(15));
        service.expire();
        assert!(matches!(
            service.state().arm,
            ArmPhase::Result {
                arm: true,
                result: ArmResult::TimedOut,
                ..
            }
        ));
        assert!(service.next_deadline().is_none());
    }

    #[test]
    fn send_failure_reports_a_tx_error_and_ends_the_flow() {
        let (tx, rx) = mpsc::sync_channel(16);
        let failing: Outbound =
            Arc::new(|_key: VehicleKey, _msg: &MavMessage| Err("no connection".into()));
        let mut service = Service::with_timeouts(
            failing,
            tx,
            Arc::new(Stats::default()),
            Arc::new(LatestStore::default()),
            Arc::new(Mutex::new(State::default())),
            Timeouts::default(),
        );
        service.handle(Request::Arm {
            key: KEY,
            arm: true,
        });
        assert!(matches!(
            service.state().arm,
            ArmPhase::Result {
                arm: true,
                result: ArmResult::Failed,
                ..
            }
        ));
        let event = rx.try_recv().expect("tx error event");
        assert!(matches!(event.scope, Scope::Endpoint(EndpointId::MAIN)));
        assert!(matches!(
            event.kind,
            TelemetryEvent::TxError(Some(ref e)) if e.starts_with("command send:")
        ));
    }

    #[test]
    fn mission_upload_answers_pulls_and_accepts_the_ack() {
        let (mut service, sent, _rx) = rig(Timeouts::default());
        let plan = vec![PlannedItem::Waypoint(crate::mission::Waypoint {
            lat: 47.0,
            lon: 8.0,
            alt_m: 50.0,
        })];

        service.handle(Request::UploadMission {
            key: KEY,
            items: plan.clone(),
        });
        {
            let guard = sent.lock().unwrap();
            assert!(
                matches!(&guard[0], MavMessage::MISSION_COUNT(c) if c.count == 1 && c.target_system == 1)
            );
        }
        assert!(matches!(
            service.state().upload,
            MissionPhase::CountSent { .. }
        ));

        service.handle(Request::PullMissionItem { key: KEY, seq: 0 });
        {
            let guard = sent.lock().unwrap();
            assert!(
                matches!(&guard[1], MavMessage::MISSION_ITEM_INT(i) if i.seq == 0 && i.current == 1)
            );
        }
        assert!(matches!(
            service.state().upload,
            MissionPhase::Transferring { sent: 1, .. }
        ));

        // An out-of-range pull stops the transfer instead of looping.
        service.handle(Request::PullMissionItem { key: KEY, seq: 9 });
        assert!(matches!(
            service.state().upload,
            MissionPhase::Result {
                result: MissionResult::Failed,
                ..
            }
        ));
        assert!(service.upload.is_none());
    }

    #[test]
    fn empty_plan_never_sends_mission_count_zero() {
        let (mut service, sent, _rx) = rig(Timeouts::default());
        service.handle(Request::UploadMission {
            key: KEY,
            items: Vec::new(),
        });
        assert!(sent.lock().unwrap().is_empty());
        assert_eq!(service.state().upload, MissionPhase::NoPlan);
    }

    #[test]
    fn mission_ack_completes_the_transfer() {
        let (mut service, _sent, _rx) = rig(Timeouts::default());
        service.handle(Request::UploadMission {
            key: KEY,
            items: vec![PlannedItem::Waypoint(crate::mission::Waypoint {
                lat: 47.0,
                lon: 8.0,
                alt_m: 50.0,
            })],
        });
        service.handle(Request::PullMissionItem { key: KEY, seq: 0 });
        assert!(service.next_deadline().is_some());

        service.handle(Request::MissionAck {
            key: KEY,
            result: MavMissionResult::MAV_MISSION_ACCEPTED as u8,
        });
        assert!(matches!(
            service.state().upload,
            MissionPhase::Result {
                result: MissionResult::Accepted,
                ..
            }
        ));
        assert!(service.upload.is_none());
        assert!(service.next_deadline().is_none());
    }

    #[test]
    fn mission_ack_from_another_vehicle_is_ignored() {
        let (mut service, _sent, _rx) = rig(Timeouts::default());
        service.handle(Request::UploadMission {
            key: KEY,
            items: vec![PlannedItem::Waypoint(crate::mission::Waypoint {
                lat: 47.0,
                lon: 8.0,
                alt_m: 50.0,
            })],
        });
        service.handle(Request::MissionAck {
            key: OTHER,
            result: MavMissionResult::MAV_MISSION_ACCEPTED as u8,
        });
        assert!(matches!(
            service.state().upload,
            MissionPhase::CountSent { .. }
        ));
    }

    #[test]
    fn start_mission_ack_completes_the_wait() {
        let (mut service, _sent, _rx) = rig(Timeouts::default());
        service.handle(Request::StartMission { key: KEY });
        service.handle(Request::CommandAck {
            key: KEY,
            command: MavCmd::MAV_CMD_MISSION_START as u16,
            result: MavResult::MAV_RESULT_ACCEPTED as u8,
        });
        assert!(matches!(
            service.state().start,
            StartPhase::Result {
                result: MissionResult::Accepted,
                ..
            }
        ));
        assert!(service.next_deadline().is_none());
    }

    #[test]
    fn start_mission_waits_for_its_ack_and_times_out() {
        let (mut service, sent, _rx) = rig(fast());
        service.handle(Request::StartMission { key: KEY });
        {
            let guard = sent.lock().unwrap();
            assert!(
                matches!(&guard[0], MavMessage::COMMAND_LONG(c) if c.command == MavCmd::MAV_CMD_MISSION_START)
            );
        }
        std::thread::sleep(Duration::from_millis(15));
        service.expire();
        assert!(matches!(
            service.state().start,
            StartPhase::Result {
                result: MissionResult::TimedOut,
                ..
            }
        ));
    }

    #[test]
    fn the_thread_loop_wakes_for_requests_and_timeouts() {
        let (tx, _rx) = mpsc::sync_channel(16);
        let sent = Arc::new(Mutex::new(Vec::new()));
        let send = {
            let sent = Arc::clone(&sent);
            Arc::new(move |_key: VehicleKey, msg: &MavMessage| {
                sent.lock().unwrap().push(msg.clone());
                Ok(())
            }) as Outbound
        };
        let state = Arc::new(Mutex::new(State::default()));
        let requests = mpsc::channel();
        spawn_service(
            send,
            tx,
            Arc::new(Stats::default()),
            Arc::new(LatestStore::default()),
            Arc::clone(&state),
            requests.1,
        );
        requests
            .0
            .send(Request::Arm {
                key: KEY,
                arm: true,
            })
            .expect("service alive");
        let deadline = Instant::now() + Duration::from_secs(2);
        loop {
            if matches!(state.lock().unwrap().arm, ArmPhase::Waiting { .. }) {
                break;
            }
            assert!(
                Instant::now() < deadline,
                "service never handled the request"
            );
            thread::sleep(Duration::from_millis(5));
        }
        assert_eq!(arm_command(&sent.lock().unwrap()), Some((1, 1.0)));
    }
}
