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
