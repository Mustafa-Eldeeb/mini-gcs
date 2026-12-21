pub mod command;
pub mod mission;

pub use command::{
    arm_disarm_message, arm_result_from_ack, mode_result_from_ack, set_mode_message,
};
pub use mission::{
    mission_count_message, mission_item_for_request, mission_result_from_ack,
    mission_start_message, mission_start_result_from_ack,
};

use mavlink::dialects::common::{
    HEARTBEAT_DATA, MavAutopilot, MavMessage, MavModeFlag, MavState, MavType,
};

// The heartbeat a ground control station broadcasts, per the MAVLink heartbeat
// protocol: MAV_TYPE_GCS with MAV_AUTOPILOT_INVALID marks a non-autopilot component.
pub fn gcs_heartbeat() -> MavMessage {
    MavMessage::HEARTBEAT(HEARTBEAT_DATA {
        custom_mode: 0,
        mavtype: MavType::MAV_TYPE_GCS,
        autopilot: MavAutopilot::MAV_AUTOPILOT_INVALID,
        base_mode: MavModeFlag::DEFAULT,
        system_status: MavState::MAV_STATE_STANDBY,
        mavlink_version: HEARTBEAT_DATA::DEFAULT.mavlink_version,
    })
}
