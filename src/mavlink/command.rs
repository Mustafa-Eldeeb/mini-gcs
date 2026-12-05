use mavlink::dialects::common::{COMMAND_LONG_DATA, MavCmd, MavMessage, MavResult};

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

// Builds MAV_CMD_COMPONENT_ARM_DISARM as COMMAND_LONG.
// param1: 1 = arm, 0 = disarm. Pure — no connection involved.
pub fn arm_disarm_message(arm: bool, target_system: u8) -> MavMessage {
    MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
        param1: if arm { 1.0 } else { 0.0 },
        param2: 0.0, // 0 = normal arm (not force)
        param3: 0.0,
        param4: 0.0,
        param5: 0.0,
        param6: 0.0,
        param7: 0.0,
        command: MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
        target_system,
        target_component: 0, // 0 = all components
        confirmation: 0,
    })
}

// MAV_CMD_DO_SET_MODE as COMMAND_LONG for a safety mode change.
// Observed on PX4 SITL (STUDY Q17): AUTO LOITER custom_mode=50593792
// (main=4, sub=3), AUTO RTL custom_mode=84148224 (main=4, sub=5).
// param1 = MAV_MODE_FLAG_CUSTOM_MODE_ENABLED (1)
// param2 = PX4 main mode (4 = AUTO)
// param3 = AUTO sub-mode (3 = LOITER / 5 = RTL)
pub fn set_mode_message(mode: SafetyMode, target_system: u8) -> MavMessage {
    let (main, sub) = match mode {
        SafetyMode::Hold => (4.0, 3.0),
        SafetyMode::Rtl => (4.0, 5.0),
    };
    MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
        param1: 1.0, // MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
        param2: main,
        param3: sub,
        param4: 0.0,
        param5: 0.0,
        param6: 0.0,
        param7: 0.0,
        command: MavCmd::MAV_CMD_DO_SET_MODE,
        target_system,
        target_component: 0,
        confirmation: 0,
    })
}

// Interprets a COMMAND_ACK for the arm/disarm command.
// Returns None when the ACK is for a different command (not ours to report).
pub fn arm_result_from_ack(command: u16, result: u8) -> Option<ArmResult> {
    if command != MavCmd::MAV_CMD_COMPONENT_ARM_DISARM as u16 {
        return None;
    }
    Some(match result {
        r if r == MavResult::MAV_RESULT_ACCEPTED as u8 => ArmResult::Accepted,
        r if r == MavResult::MAV_RESULT_DENIED as u8 => ArmResult::Denied,
        r if r == MavResult::MAV_RESULT_TEMPORARILY_REJECTED as u8 => ArmResult::Denied,
        _ => ArmResult::Failed,
    })
}

// Interprets a COMMAND_ACK for MAV_CMD_DO_SET_MODE (HOLD / RTL).
pub fn mode_result_from_ack(command: u16, result: u8) -> Option<ModeResult> {
    if command != MavCmd::MAV_CMD_DO_SET_MODE as u16 {
        return None;
    }
    Some(match result {
        r if r == MavResult::MAV_RESULT_ACCEPTED as u8 => ModeResult::Accepted,
        r if r == MavResult::MAV_RESULT_DENIED as u8 => ModeResult::Denied,
        r if r == MavResult::MAV_RESULT_TEMPORARILY_REJECTED as u8 => ModeResult::Denied,
        _ => ModeResult::Failed,
    })
}

// True when `sent_at` is old enough that we should give up waiting for an ACK
pub fn ack_timed_out(sent_at: std::time::Instant, now: std::time::Instant) -> bool {
    now.duration_since(sent_at) >= std::time::Duration::from_millis(ARM_ACK_TIMEOUT_MS)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn arm_message_sets_param1_and_command() {
        let MavMessage::COMMAND_LONG(msg) = arm_disarm_message(true, 1) else {
            panic!("expected COMMAND_LONG");
        };
        assert_eq!(msg.command, MavCmd::MAV_CMD_COMPONENT_ARM_DISARM);
        assert_eq!(msg.param1, 1.0);
        assert_eq!(msg.target_system, 1);
        assert_eq!(msg.target_component, 0);
        assert_eq!(msg.confirmation, 0);

        let MavMessage::COMMAND_LONG(msg) = arm_disarm_message(false, 42) else {
            panic!("expected COMMAND_LONG");
        };
        assert_eq!(msg.param1, 0.0);
        assert_eq!(msg.target_system, 42);
    }

    #[test]
    fn set_mode_hold_and_rtl_use_observed_px4_layout() {
        let MavMessage::COMMAND_LONG(msg) = set_mode_message(SafetyMode::Hold, 1) else {
            panic!("expected COMMAND_LONG");
        };
        assert_eq!(msg.command, MavCmd::MAV_CMD_DO_SET_MODE);
        assert_eq!(msg.param1, 1.0); // CUSTOM_MODE_ENABLED
        assert_eq!(msg.param2, 4.0); // AUTO main
        assert_eq!(msg.param3, 3.0); // LOITER sub
        assert_eq!(msg.target_system, 1);

        let MavMessage::COMMAND_LONG(msg) = set_mode_message(SafetyMode::Rtl, 7) else {
            panic!("expected COMMAND_LONG");
        };
        assert_eq!(msg.command, MavCmd::MAV_CMD_DO_SET_MODE);
        assert_eq!(msg.param1, 1.0);
        assert_eq!(msg.param2, 4.0);
        assert_eq!(msg.param3, 5.0); // RTL sub
        assert_eq!(msg.target_system, 7);
    }

    #[test]
    fn mode_ack_interpretation_maps_results_only_for_do_set_mode() {
        let mode_cmd = MavCmd::MAV_CMD_DO_SET_MODE as u16;
        assert_eq!(
            mode_result_from_ack(mode_cmd, MavResult::MAV_RESULT_ACCEPTED as u8),
            Some(ModeResult::Accepted)
        );
        assert_eq!(
            mode_result_from_ack(mode_cmd, MavResult::MAV_RESULT_DENIED as u8),
            Some(ModeResult::Denied)
        );
        assert_eq!(
            mode_result_from_ack(mode_cmd, MavResult::MAV_RESULT_TEMPORARILY_REJECTED as u8),
            Some(ModeResult::Denied)
        );
        assert_eq!(
            mode_result_from_ack(mode_cmd, MavResult::MAV_RESULT_FAILED as u8),
            Some(ModeResult::Failed)
        );
        // ACK for arm is not a mode result
        assert_eq!(
            mode_result_from_ack(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM as u16, 0),
            None
        );
    }

    #[test]
    fn ack_interpretation_maps_results() {
        let arm_cmd = MavCmd::MAV_CMD_COMPONENT_ARM_DISARM as u16;
        assert_eq!(
            arm_result_from_ack(arm_cmd, MavResult::MAV_RESULT_ACCEPTED as u8),
            Some(ArmResult::Accepted)
        );
        assert_eq!(
            arm_result_from_ack(arm_cmd, MavResult::MAV_RESULT_DENIED as u8),
            Some(ArmResult::Denied)
        );
        assert_eq!(
            arm_result_from_ack(arm_cmd, MavResult::MAV_RESULT_TEMPORARILY_REJECTED as u8),
            Some(ArmResult::Denied)
        );
        assert_eq!(
            arm_result_from_ack(arm_cmd, MavResult::MAV_RESULT_FAILED as u8),
            Some(ArmResult::Failed)
        );
        assert_eq!(
            arm_result_from_ack(arm_cmd, MavResult::MAV_RESULT_UNSUPPORTED as u8),
            Some(ArmResult::Failed)
        );
        // ACK for a different command is ignored
        assert_eq!(
            arm_result_from_ack(16, MavResult::MAV_RESULT_ACCEPTED as u8),
            None
        );
    }

    #[test]
    fn ack_timeout_uses_three_seconds() {
        let sent = std::time::Instant::now();
        assert!(!ack_timed_out(sent, sent));
        assert!(!ack_timed_out(
            sent,
            sent + std::time::Duration::from_millis(2_999)
        ));
        assert!(ack_timed_out(
            sent,
            sent + std::time::Duration::from_millis(3_000)
        ));
    }
}
