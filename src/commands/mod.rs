//! Command domain: outcomes, safety-mode vocabulary, the per-command flows
//! (arm, safety mode) and the shared state + requests that connect the UI to
//! the command service.
//!
//! Wire encoding lives in [`crate::protocol::command`]; this module is pure
//! domain state with no MAVLink dependency, so the UI and the command service
//! can share it.

use crate::ids::VehicleKey;
use crate::mission::{MissionPhase, PlannedItem, StartPhase};
use std::time::{Duration, Instant};

// How long the UI waits for a COMMAND_ACK before declaring a timeout
pub const ARM_ACK_TIMEOUT_MS: u64 = 3_000;

// Outcome of an arm/disarm attempt, as shown in the UI
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ArmResult {
    Accepted,
    // MAV_RESULT_DENIED / TEMPORARILY_REJECTED: not allowed right now
    Denied,
    // UNSUPPORTED / FAILED / anything else non-accepted
    Failed,
    // No COMMAND_ACK within ARM_ACK_TIMEOUT_MS
    TimedOut,
}

// Safety mode change (HOLD / RTL) requested by the operator.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SafetyMode {
    // AUTO LOITER — hold position (PX4 main=4, sub=3)
    Hold,
    // AUTO RTL — return to launch (PX4 main=4, sub=5)
    Rtl,
}

// Outcome of a DO_SET_MODE attempt (same ACK vocabulary as arm).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ModeResult {
    Accepted,
    Denied,
    Failed,
    TimedOut,
}

// True when `sent_at` is old enough that we should give up waiting for an
// ACK (`timeout` comes from the runtime's ack timeout).
pub fn ack_timed_out(sent_at: Instant, now: Instant, timeout: Duration) -> bool {
    now.duration_since(sent_at) >= timeout
}

// Arm/disarm UI flow: idle → confirmation dialog → waiting for ACK → result.
// `key` records which vehicle the command went to, so another vehicle's ACK
// can never complete this wait.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub enum ArmPhase {
    #[default]
    Idle,
    // true = arm, false = disarm; dialog is open
    Confirm(bool),
    // Command sent, waiting for COMMAND_ACK
    Waiting {
        arm: bool,
        key: VehicleKey,
        sent_at: Instant,
    },
    // Terminal display until the user starts something new
    Result {
        arm: bool,
        result: ArmResult,
        at: Instant,
    },
}

// HOLD / RTL safety mode flow (MAV_CMD_DO_SET_MODE → COMMAND_ACK)
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub enum ModePhase {
    #[default]
    Idle,
    Waiting {
        mode: SafetyMode,
        key: VehicleKey,
        sent_at: Instant,
    },
    Result {
        mode: SafetyMode,
        result: ModeResult,
        at: Instant,
    },
}

// Everything the operator sees about in-flight commands. One value, written by
// the command service and read by the UI every frame.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct State {
    pub arm: ArmPhase,
    pub mode: ModePhase,
    pub upload: MissionPhase,
    pub start: StartPhase,
}

// What the UI asks the command service to do, plus the protocol traffic the
// service has to answer. The UI never builds or sends MAVLink itself.
#[derive(Debug, Clone, PartialEq)]
pub enum Request {
    // Operator pressed Arm / Disarm
    Arm {
        key: VehicleKey,
        arm: bool,
    },
    // Operator pressed Hold / RTL
    SetMode {
        key: VehicleKey,
        mode: SafetyMode,
    },
    // Operator pressed Upload (plan already expanded to wire items)
    UploadMission {
        key: VehicleKey,
        items: Vec<PlannedItem>,
    },
    // Operator pressed Start mission
    StartMission {
        key: VehicleKey,
    },
    // Inbound protocol traffic, forwarded by the UI event router
    CommandAck {
        key: VehicleKey,
        command: u16,
        result: u8,
    },
    // Vehicle pulled an item during upload (MISSION_REQUEST_INT / _HOME)
    PullMissionItem {
        key: VehicleKey,
        seq: u16,
    },
    MissionAck {
        key: VehicleKey,
        result: u8,
    },
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ack_timeout_uses_the_configured_wait() {
        let sent = Instant::now();
        let timeout = Duration::from_millis(ARM_ACK_TIMEOUT_MS);
        assert!(!ack_timed_out(sent, sent, timeout));
        assert!(!ack_timed_out(
            sent,
            sent + Duration::from_millis(2_999),
            timeout
        ));
        assert!(ack_timed_out(
            sent,
            sent + Duration::from_millis(3_000),
            timeout
        ));
    }

    #[test]
    fn default_state_is_idle() {
        let state = State::default();
        assert_eq!(state.arm, ArmPhase::Idle);
        assert_eq!(state.mode, ModePhase::Idle);
        assert_eq!(state.upload, MissionPhase::Idle);
        assert_eq!(state.start, StartPhase::Idle);
    }

    #[test]
    fn waiting_phases_record_the_target_vehicle() {
        let key = VehicleKey {
            endpoint: crate::ids::EndpointId::MAIN,
            sysid: 1,
        };
        let phase = ArmPhase::Waiting {
            arm: true,
            key,
            sent_at: Instant::now(),
        };
        assert_eq!(
            phase,
            ArmPhase::Waiting {
                arm: true,
                key,
                sent_at: phase_sent(phase)
            }
        );
    }

    fn phase_sent(phase: ArmPhase) -> Instant {
        match phase {
            ArmPhase::Waiting { sent_at, .. } => sent_at,
            _ => panic!("expected Waiting"),
        }
    }
}
