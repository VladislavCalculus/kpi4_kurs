#include <module/module.hpp>

#include <array>
#include <cmath>
#include <cstring>
#include <limits>
#include <utility>

namespace module {
namespace {
constexpr std::array<std::array<char, 16>, 12> parameter_names{{
    {"STATE_MODE"}, {"MAX_AGE_MS"}, {"MAX_DELAY_MS"}, {"MAX_HACC_M"}, {"MIN_GPS_FIX"},
    {"CRUISE_MPS"}, {"MAX_SPEED_MPS"}, {"REACH_M"}, {"DEADBAND_M"},
    {"LOOKAHEAD_M"}, {"LOOKAHEAD_S"}, {"MIN_SEG_M"}
}};

std::optional<std::size_t> parameter_index(const char* name) {
    for (std::size_t i = 0; i < parameter_names.size(); ++i)
        if (std::strncmp(name, parameter_names[i].data(), 16) == 0) return i;
    return std::nullopt;
}

bool valid_config(const Config& config) {
    const auto& limits = config.state_limits;
    bool known_source = false;
    switch (config.state_source) {
        case core::StateSource::controller_telemetry:
        case core::StateSource::direct_gnss:
        case core::StateSource::ground_station:
        case core::StateSource::simulation: known_source = true; break;
    }
    return config.system_id != 0 && config.component_id != 0 && config.max_mission_items > 0 &&
        known_source && (config.reading_type == ReadingType::position_estimate ||
                         config.reading_type == ReadingType::raw_gps) &&
        limits.max_measurement_age_us > 0 && limits.max_delivery_delay_us > 0 &&
        limits.max_delivery_delay_us <= limits.max_measurement_age_us &&
        (!limits.max_horizontal_accuracy ||
         (std::isfinite(limits.max_horizontal_accuracy->value) && limits.max_horizontal_accuracy->value >= 0)) &&
        (!limits.minimum_gps_fix || *limits.minimum_gps_fix == core::GpsFix::two_dimensional ||
         *limits.minimum_gps_fix == core::GpsFix::three_dimensional) &&
        core::valid_guidance_config(config.guidance);
}

float parameter_value(const Config& config, std::size_t i) {
    switch (i) {
        case 0: return config.reading_type == ReadingType::raw_gps ? 1.0f : 0.0f;
        case 1: return static_cast<float>(config.state_limits.max_measurement_age_us / 1000.0);
        case 2: return static_cast<float>(config.state_limits.max_delivery_delay_us / 1000.0);
        case 3: return config.state_limits.max_horizontal_accuracy ?
            static_cast<float>(config.state_limits.max_horizontal_accuracy->value) : -1.0f;
        case 4: return !config.state_limits.minimum_gps_fix ? 0.0f :
            *config.state_limits.minimum_gps_fix == core::GpsFix::three_dimensional ? 3.0f : 2.0f;
        case 5: return static_cast<float>(config.guidance.cruise_speed.value);
        case 6: return static_cast<float>(config.guidance.max_speed.value);
        case 7: return static_cast<float>(config.guidance.reach_radius.value);
        case 8: return static_cast<float>(config.guidance.correction_deadband.value);
        case 9: return static_cast<float>(config.guidance.minimum_lookahead.value);
        case 10: return static_cast<float>(config.guidance.lookahead_seconds);
        case 11: return static_cast<float>(config.guidance.minimum_segment_length.value);
    }
    return 0;
}

bool update_parameter(Config& candidate, std::size_t i, float value) {
    if (!std::isfinite(value)) return false;
    switch (i) {
        case 0:
            if (value != 0 && value != 1) return false;
            candidate.reading_type = value == 0 ? ReadingType::position_estimate : ReadingType::raw_gps;
            break;
        case 1: case 2: {
            if (value < 0.001f || static_cast<double>(value) > std::numeric_limits<std::uint32_t>::max()) return false;
            const auto us = static_cast<std::uint64_t>(std::llround(static_cast<double>(value) * 1000));
            if (i == 1) candidate.state_limits.max_measurement_age_us = us;
            else candidate.state_limits.max_delivery_delay_us = us;
            break;
        }
        case 3:
            if (value == -1) candidate.state_limits.max_horizontal_accuracy.reset();
            else if (value >= 0) candidate.state_limits.max_horizontal_accuracy = core::Meters{value};
            else return false;
            break;
        case 4:
            if (value == 0) candidate.state_limits.minimum_gps_fix.reset();
            else if (value == 2) candidate.state_limits.minimum_gps_fix = core::GpsFix::two_dimensional;
            else if (value == 3) candidate.state_limits.minimum_gps_fix = core::GpsFix::three_dimensional;
            else return false;
            break;
        case 5: candidate.guidance.cruise_speed.value = value; break;
        case 6: candidate.guidance.max_speed.value = value; break;
        case 7: candidate.guidance.reach_radius.value = value; break;
        case 8: candidate.guidance.correction_deadband.value = value; break;
        case 9: candidate.guidance.minimum_lookahead.value = value; break;
        case 10: candidate.guidance.lookahead_seconds = value; break;
        case 11: candidate.guidance.minimum_segment_length.value = value; break;
        default: return false;
    }
    return valid_config(candidate);
}
}  // namespace

Module::Module(Config config, Output output, void* context)
    : config_(config), output_(output), context_(context),
      upload_(config.system_id, config.component_id, config.max_mission_items),
      provider_(config.state_source), validator_(config.state_limits) {
    if (!valid_config(config_)) status_ = Status::invalid_configuration;
}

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
    if (!valid_config(config_)) return status_ = Status::invalid_configuration;
    const auto plan = plans_.active();
    if (!plan || plans_.has_conflict() || plans_.started()) return status_ = Status::start_rejected;
    mission::RouteFollower follower(plan->items, config_.guidance);
    if (!follower.active_segment() || plans_.start() != mission::MissionStartResult::Started)
        return status_ = Status::start_rejected;
    follower_ = std::move(follower);
    return status_ = Status::active;
}

void Module::accept_state(core::MonotonicMicroseconds now) {
    const auto checked = validator_.validate(*provider_.take_latest(), now);
    const auto* sample = std::get_if<core::StateSample>(&checked);
    if (!sample) { status_ = Status::invalid_state; return; }
    last_measurement_ = sample->measured_at;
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

void Module::send_parameter(std::size_t index) {
    mavlink_message_t frame{};
    mavlink_msg_param_value_pack(config_.system_id, config_.component_id, &frame,
        parameter_names[index].data(), parameter_value(config_, index), MAV_PARAM_TYPE_REAL32,
        static_cast<std::uint16_t>(parameter_names.size()), static_cast<std::uint16_t>(index));
    emit(frame);
}

void Module::parameter_error() {
    status_ = Status::invalid_configuration;
    const char text[50] = "Unknown parameter";
    mavlink_message_t frame{};
    mavlink_msg_statustext_pack(config_.system_id, config_.component_id, &frame,
                                MAV_SEVERITY_WARNING, text, 0, 0);
    emit(frame);
}

void Module::parameter(const mavlink_message_t& frame) {
    if (frame.msgid != MAVLINK_MSG_ID_PARAM_REQUEST_LIST &&
        frame.msgid != MAVLINK_MSG_ID_PARAM_REQUEST_READ &&
        frame.msgid != MAVLINK_MSG_ID_PARAM_SET) return;
    const auto* entry = mavlink_get_msg_entry(frame.msgid);
    if (!entry || frame.len == 0 || frame.len > entry->max_msg_len ||
        (frame.magic == MAVLINK_STX_MAVLINK1 && frame.len != entry->min_msg_len)) {
        status_ = Status::invalid_frame;
        return;
    }
    // MAVLink 2 may omit trailing zero bytes, including base fields. Pad
    // explicitly so decoding is identical on aligned and byte-swap targets.
    auto message = frame;
    std::memset(_MAV_PAYLOAD_NON_CONST(&message) + frame.len, 0,
                entry->max_msg_len - frame.len);
    message.len = entry->max_msg_len;
    const auto target_system = mavlink_msg_get_target_sysid(&message, entry);
    auto addressed = [&](std::uint32_t system, std::uint8_t component) {
        return (system == 0 || system == config_.system_id) &&
               (component == 0 || component == config_.component_id);
    };
    if (frame.msgid == MAVLINK_MSG_ID_PARAM_REQUEST_LIST) {
        mavlink_param_request_list_t request{};
        mavlink_msg_param_request_list_decode(&message, &request);
        if (addressed(target_system, request.target_component))
            for (std::size_t i = 0; i < parameter_names.size(); ++i) send_parameter(i);
    } else if (frame.msgid == MAVLINK_MSG_ID_PARAM_REQUEST_READ) {
        mavlink_param_request_read_t request{};
        mavlink_msg_param_request_read_decode(&message, &request);
        if (!addressed(target_system, request.target_component)) return;
        const auto index = request.param_index == -1 ? parameter_index(request.param_id) :
            request.param_index >= 0 && static_cast<std::size_t>(request.param_index) < parameter_names.size() ?
                std::optional<std::size_t>{static_cast<std::size_t>(request.param_index)} : std::nullopt;
        if (index) send_parameter(*index); else parameter_error();
    } else if (frame.msgid == MAVLINK_MSG_ID_PARAM_SET) {
        mavlink_param_set_t request{};
        mavlink_msg_param_set_decode(&message, &request);
        if (!addressed(target_system, request.target_component)) return;
        const auto index = parameter_index(request.param_id);
        if (!index) { parameter_error(); return; }
        auto candidate = config_;
        const bool valid = request.param_type == MAV_PARAM_TYPE_REAL32 &&
            update_parameter(candidate, *index, request.param_value) &&
            (!follower_ || *index < 5 || follower_->configure(candidate.guidance));
        if (valid) {
            const bool sensor_changed = *index < 5 &&
                parameter_value(candidate, *index) != parameter_value(config_, *index);
            validator_.configure(candidate.state_limits);
            config_ = candidate;
            // A previous observation was accepted under the old sensor
            // settings; wait for a new one without resetting replay checks.
            if (sensor_changed) last_measurement_.reset();
            status_ = Status::parameter_updated;
        } else status_ = Status::invalid_configuration;
        // The standard acknowledges rejection by returning the unchanged value.
        send_parameter(*index);
    }
}

Status Module::feed(const std::uint8_t* bytes, std::size_t size,
                    core::MonotonicMicroseconds measured_at, core::MonotonicMicroseconds now) {
    if (!output_) return status_ = Status::missing_output;
    if (!bytes && size) return status_ = Status::invalid_frame;
    bool rejected_frame = false;
    for (std::size_t i = 0; i < size; ++i) {
        const auto event = reader_.consume(protocol::InputChannel::Unspecified, bytes[i]);
        if (event.rejection) { status_ = Status::invalid_frame; rejected_frame = true; }
        if (!event.frame) continue;
        parameter(*event.frame);
        if (!valid_config(config_)) { status_ = Status::invalid_configuration; continue; }
        if (const auto mission = protocol::decode_mission_transfer(event)) transition(upload_.ingest(*mission, now));
        if (config_.reading_type == ReadingType::position_estimate) {
            if (const auto position = protocol::decode_global_position_int(event)) {
                if (const auto* value = std::get_if<protocol::EstimatedPosition>(&*position)) {
                    provider_.accept(*value, {measured_at, now});
                    accept_state(now);
                } else status_ = Status::invalid_state;
            }
        } else if (const auto gps = protocol::decode_gps_raw_int(event)) {
            if (const auto* value = std::get_if<protocol::RawGps>(&*gps)) {
                provider_.accept(*value, {measured_at, now});
                accept_state(now);
            } else status_ = Status::invalid_state;
        }
    }
    if (rejected_frame) return Status::invalid_frame;
    if (reader_.counts(protocol::InputChannel::Unspecified).incomplete)
        return Status::incomplete_frame;
    return status_;
}

Status Module::poll(core::MonotonicMicroseconds now) {
    if (!output_) return status_ = Status::missing_output;
    transition(upload_.poll(now));
    if (follower_ && (!last_measurement_ || now.value < last_measurement_->value ||
        now.value - last_measurement_->value > config_.state_limits.max_measurement_age_us))
        status_ = Status::invalid_state;
    return status_;
}
}  // namespace module
