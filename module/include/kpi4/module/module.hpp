#pragma once

#include <kpi4/mission/plan_store.hpp>
#include <kpi4/mission/route_follower.hpp>
#include <kpi4/state/mavlink_provider.hpp>
#include <kpi4/state/validator.hpp>

#include <cstddef>
#include <cstdint>
#include <optional>

namespace kpi4::module {

// Called synchronously with one serialized MAVLink frame. The buffer is valid
// only for the duration of the callback; the integration owns delivery.
using Output = void (*)(void* context, const std::uint8_t* bytes, std::size_t size);

struct Config {
    std::uint8_t system_id;
    std::uint8_t component_id;
    std::uint8_t target_system;
    std::uint8_t target_component;
    std::uint16_t max_mission_items;
    core::StateSource state_source;
    state::StateValidationConfig state_limits;
    core::GuidanceConfig guidance;
};

enum class Status {
    ready, mission_loaded, active, completed, invalid_frame, invalid_mission,
    invalid_state, missing_output, start_rejected, corrected, on_course
};

// No transport, operating system, clock or global callback is owned by Module.
class Module {
public:
    Module(Config config, Output output, void* context);
    // The integration maps the measurement timestamp to the same monotonic
    // clock as now. Applies to state messages completed by this call.
    Status feed(const std::uint8_t* bytes, std::size_t size,
                core::MonotonicMicroseconds measured_at, core::MonotonicMicroseconds now);
    Status poll(core::MonotonicMicroseconds now);
    Status start();
    Status status() const { return status_; }

private:
    void emit(const mavlink_message_t& frame);
    void transition(protocol::MissionUploadTransition event);
    void accept_state(const protocol::EstimatedPosition& position,
                      core::MonotonicMicroseconds measured_at, core::MonotonicMicroseconds now);
    Config config_;
    Output output_;
    void* context_;
    protocol::FrameReader reader_;
    protocol::MissionUploadAssembler upload_;
    mission::MissionPlanStore plans_;
    state::MavlinkStateProvider provider_;
    state::StateValidator validator_;
    std::optional<mission::RouteFollower> follower_;
    Status status_{Status::ready};
};
}  // namespace kpi4::module
