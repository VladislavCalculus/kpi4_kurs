#include <kpi4/module/module.hpp>

#include <array>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <string>

namespace {
using namespace kpi4;
struct Output {
    protocol::FrameReader reader;
    double north = 0, east = 0;
    unsigned requests = 0, acknowledgements = 0, targets = 0;
};
void on_output(void* context, const std::uint8_t* bytes, std::size_t size) {
    auto& out = *static_cast<Output*>(context);
    for (std::size_t i = 0; i < size; ++i) {
        const auto result = out.reader.consume(protocol::InputChannel::Unspecified, bytes[i]);
        if (!result.frame) continue;
        if (result.frame->msgid == MAVLINK_MSG_ID_MISSION_REQUEST_INT) ++out.requests;
        if (result.frame->msgid == MAVLINK_MSG_ID_MISSION_ACK) ++out.acknowledgements;
        if (result.frame->msgid == MAVLINK_MSG_ID_SET_POSITION_TARGET_LOCAL_NED) {
            mavlink_set_position_target_local_ned_t target{};
            mavlink_msg_set_position_target_local_ned_decode(&*result.frame, &target);
            out.north = target.vx;
            out.east = target.vy;
            ++out.targets;
        }
    }
}
void feed(module::Module& module, const mavlink_message_t& message, std::uint64_t now) {
    std::array<std::uint8_t, MAVLINK_MAX_PACKET_LEN> bytes{};
    const auto size = mavlink_msg_to_send_buffer(bytes.data(), &message);
    module.feed(bytes.data(), size, {now}, {now});
}
}

int main() {
    using namespace kpi4;
    Output output;
    module::Config config{7, 1, 0, 0, 32, core::StateSource::simulation,
                          {200000, 200000, std::nullopt, std::nullopt}, {}};
    module::Module module(config, on_output, &output);
    const core::Wgs84Position origin{{50.0}, {30.0}};
    const auto goal = core::to_wgs84(origin, {{100.0}, {0.0}});
    if (!goal) return 1;
    mavlink_message_t frame{};
    mavlink_msg_mission_count_pack(42, 190, &frame, 7, 1, 2, 0, 0);
    feed(module, frame, 0);
    const core::Wgs84Position points[]{origin, *goal};
    for (std::uint16_t i = 0; i < 2; ++i) {
        mavlink_msg_mission_item_int_pack(42, 190, &frame, 7, 1, i,
            MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, MAV_CMD_NAV_WAYPOINT, 0, 1,
            0, 0, 0, 0, std::lround(points[i].latitude.value * 1e7),
            std::lround(points[i].longitude.value * 1e7), 10, 0);
        feed(module, frame, 0);
    }
    if (module.start() != module::Status::active) return 1;
    double north = 0, east = 0, vn = 0, ve = 0, max_error = 0;
    constexpr double dt = 0.05, wind = 2.0, response = 0.5;
    for (unsigned step = 0; step < 600; ++step) {
        const auto gps = core::to_wgs84(origin, {{east}, {north}});
        if (!gps) return 1;
        const auto now = static_cast<std::uint64_t>(step) * 50000;
        mavlink_msg_global_position_int_pack(42, 190, &frame, now / 1000,
            std::lround(gps->latitude.value * 1e7), std::lround(gps->longitude.value * 1e7),
            10000, 10000, std::lround(vn * 100), std::lround(ve * 100), 0, UINT16_MAX);
        feed(module, frame, now);
        max_error = std::max(max_error, std::abs(north));
        if (module.status() == module::Status::completed) {
            const auto distance = std::hypot(north, east - 100);
            std::cout << "A=(0,0) B=(100,0) m dt=0.05 s wind_north=2 m/s seed=none\n"
                      << "completed=1 time_s=" << step * dt << " max_deviation_m=" << max_error
                      << " final_distance_m=" << distance << " mavlink_targets=" << output.targets << '\n';
            return distance <= 3.1 && max_error <= 5 && output.requests == 2 &&
                   output.acknowledgements == 1 && output.targets ? 0 : 1;
        }
        if (module.status() != module::Status::corrected && module.status() != module::Status::on_course)
            return 1;
        const double alpha = 1 - std::exp(-dt / response);
        vn += alpha * (output.north + wind - vn);
        ve += alpha * (output.east - ve);
        north += vn * dt;
        east += ve * dt;
    }
    std::cerr << "route not completed\n";
    return 1;
}
