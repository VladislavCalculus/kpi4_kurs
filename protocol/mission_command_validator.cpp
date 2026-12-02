#include <protocol/mission_command_validator.hpp>

namespace protocol {

MissionCommandValidationResult validate_mission_item_command(
    const MissionItemInt& item) {
    if (item.command == MAV_CMD_NAV_WAYPOINT) {
        return SupportedMissionCommand::waypoint;
    }
    return MissionCommandRejection{
        item.command, MissionCommandRejectReason::unsupported_in_demo_subset};
}

}  // namespace protocol
