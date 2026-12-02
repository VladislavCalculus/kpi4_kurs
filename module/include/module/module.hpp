#pragma once

#include <mission/plan_store.hpp>
#include <mission/route_follower.hpp>
#include <state/mavlink_provider.hpp>
#include <state/validator.hpp>

#include <cstddef>
#include <cstdint>
#include <optional>

namespace module {

// Called synchronously with one serialized MAVLink frame. The buffer is valid
// only for the duration of the callback; the integration owns delivery.
using Output = void (*)(void* context, const std::uint8_t* bytes, std::size_t size);

enum class ReadingType { position_estimate, raw_gps };

struct Config {
    std::uint8_t system_id;
    std::uint8_t component_id;
    std::uint8_t target_system;
    std::uint8_t target_component;
    std::uint16_t max_mission_items;
    core::StateSource state_source;
    state::StateValidationConfig state_limits;
    core::GuidanceConfig guidance;
    ReadingType reading_type{ReadingType::position_estimate};
};

enum class Status {
    ready, mission_loaded, active, completed, invalid_frame, invalid_mission,
    invalid_state, missing_output, start_rejected, corrected, on_course,
    incomplete_frame, invalid_configuration, parameter_updated
};

// No transport, operating system, clock or global callback is owned by Module.
class Module {
public:
    Module(Config config, Output output, void* context);
    // The integration maps the measurement timestamp to the same monotonic
    // clock as now. Applies to state messages completed by this call. An
    // incomplete_frame return reports that more bytes are needed; status()
    // continues to describe the module's last complete event.
    Status feed(const std::uint8_t* bytes, std::size_t size,
                core::MonotonicMicroseconds measured_at, core::MonotonicMicroseconds now);
    Status poll(core::MonotonicMicroseconds now);
    Status start();
    Status status() const { return status_; }

private:
    void emit(const mavlink_message_t& frame);
    void transition(protocol::MissionUploadTransition event);
    void accept_state(core::MonotonicMicroseconds now);
    void parameter(const mavlink_message_t& frame);
    void send_parameter(std::size_t index);
    void parameter_error();
    Config config_;
    Output output_;
    void* context_;
    protocol::FrameReader reader_;
    protocol::MissionUploadAssembler upload_;
    mission::MissionPlanStore plans_;
    state::MavlinkStateProvider provider_;
    state::StateValidator validator_;
    std::optional<mission::RouteFollower> follower_;
    std::optional<core::MonotonicMicroseconds> last_measurement_;
    Status status_{Status::ready};
};
}  // namespace module
