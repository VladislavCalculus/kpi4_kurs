#include <kpi4/module/module.hpp>

#include <array>
#include <utility>

namespace kpi4::module {
Module::Module(Config config, Output output, void* context)
    : config_(config), output_(output), context_(context),
      upload_(config.system_id, config.component_id, config.max_mission_items),
      provider_(config.state_source), validator_(config.state_limits) {}

void Module::emit(const mavlink_message_t& frame) {
    std::array<std::uint8_t, MAVLINK_MAX_PACKET_LEN> bytes{};
    const auto size = mavlink_msg_to_send_buffer(bytes.data(), &frame);
    output_(context_, bytes.data(), size);
}

void Module::transition(protocol::MissionUploadTransition event) {
    mavlink_message_t frame{};
    if (const auto* request = std::get_if<protocol::MissionUploadRequest>(&event)) {
        mavlink_msg_mission_request_int_pack(config_.system_id, config_.component_id, &frame,
            request->target.system_id, request->target.component_id, request->seq, request->mission_type);
        emit(frame);
    } else if (const auto* ack = std::get_if<protocol::MissionUploadAck>(&event)) {
        mavlink_msg_mission_ack_pack(config_.system_id, config_.component_id, &frame,
            ack->target.system_id, ack->target.component_id, ack->result, ack->mission_type, 0);
        emit(frame);
    } else if (const auto* error = std::get_if<protocol::MissionUploadRejection>(&event)) {
        status_ = Status::invalid_mission;
        if (error->ack) transition(*error->ack);
    } else if (auto* completed = std::get_if<protocol::MissionUploadCompleted>(&event)) {
        const bool accepted = std::holds_alternative<std::shared_ptr<const mission::MissionPlan>>(
            plans_.accept(std::move(completed->candidate)));
        const auto ack = upload_.finish_after_plan_decision(accepted ? MAV_MISSION_ACCEPTED : MAV_MISSION_DENIED);
        status_ = accepted ? Status::mission_loaded : Status::invalid_mission;
        if (ack) transition(*ack);
    }
}

Status Module::start() {
    if (!output_) return status_ = Status::missing_output;
    const auto plan = plans_.active();
    if (!plan || plans_.has_conflict() || plans_.started()) return status_ = Status::start_rejected;
    mission::RouteFollower follower(plan->items, config_.guidance);
    if (!follower.active_segment() || plans_.start() != mission::MissionStartResult::Started)
        return status_ = Status::start_rejected;
    follower_ = std::move(follower);
    return status_ = Status::active;
}

void Module::accept_state(const protocol::EstimatedPosition& position,
                          core::MonotonicMicroseconds measured_at, core::MonotonicMicroseconds now) {
    provider_.accept(position, {measured_at, now});
    const auto checked = validator_.validate(*provider_.take_latest(), now);
    const auto* sample = std::get_if<core::StateSample>(&checked);
    if (!sample) { status_ = Status::invalid_state; return; }
    if (!follower_) return;
    const auto step = follower_->update(*sample);
    if (step.guidance.status == core::ModuleStatus::mission_completed) {
        status_ = Status::completed;
        follower_.reset();
        return;
    }
    if (!step.guidance.target) { status_ = Status::invalid_state; return; }
    const auto* velocity = std::get_if<core::NorthEastVelocity>(&*step.guidance.target);
    if (!velocity) { status_ = Status::invalid_state; return; }
    mavlink_message_t frame{};
    mavlink_msg_set_position_target_local_ned_pack(config_.system_id, config_.component_id, &frame,
        static_cast<std::uint32_t>(now.value / 1000), config_.target_system, config_.target_component,
        MAV_FRAME_LOCAL_NED, 3527, 0, 0, 0, static_cast<float>(velocity->north.value),
        static_cast<float>(velocity->east.value), 0, 0, 0, 0, 0, 0);
    status_ = step.guidance.correction_required ? Status::corrected : Status::on_course;
    emit(frame);
}

Status Module::feed(const std::uint8_t* bytes, std::size_t size,
                    core::MonotonicMicroseconds measured_at, core::MonotonicMicroseconds now) {
    if (!output_) return status_ = Status::missing_output;
    if (!bytes && size) return status_ = Status::invalid_frame;
    for (std::size_t i = 0; i < size; ++i) {
        const auto event = reader_.consume(protocol::InputChannel::Unspecified, bytes[i]);
        if (event.rejection) status_ = Status::invalid_frame;
        if (!event.frame) continue;
        if (const auto mission = protocol::decode_mission_transfer(event)) transition(upload_.ingest(*mission, now));
        if (const auto position = protocol::decode_global_position_int(event)) {
            if (const auto* value = std::get_if<protocol::EstimatedPosition>(&*position))
                accept_state(*value, measured_at, now);
            else status_ = Status::invalid_state;
        }
    }
    return status_;
}

Status Module::poll(core::MonotonicMicroseconds now) {
    if (!output_) return status_ = Status::missing_output;
    transition(upload_.poll(now));
    return status_;
}
}  // namespace kpi4::module
