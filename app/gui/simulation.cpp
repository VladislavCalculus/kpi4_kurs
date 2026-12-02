#include "simulation.h"

#include <module/module.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <memory>
#include <new>
#include <random>

namespace {
constexpr double dt = 0.05;
constexpr core::Wgs84Position anchor{{50.0}, {30.0}};

class Simulation {
public:
    explicit Simulation(const SimulationConfig& config)
        : config_(config), rng_(config.seed),
          module_({7, 1, 0, 0, 2, core::StateSource::simulation,
                   {200000, 200000, std::nullopt, std::nullopt}, guidance(config)},
                  output, this) {
        state_.east = state_.measured_east = config.start_east;
        state_.north = state_.measured_north = config.start_north;
        state_.distance_to_goal = std::hypot(config.goal_east - config.start_east,
                                             config.goal_north - config.start_north);
        state_.status = 0;
    }
    bool initialize() {
        const auto start = core::to_wgs84(anchor, {{config_.start_east}, {config_.start_north}});
        const auto goal = core::to_wgs84(anchor, {{config_.goal_east}, {config_.goal_north}});
        if (!start || !goal) return false;
        mavlink_message_t frame{};
        mavlink_msg_mission_count_pack(42, 190, &frame, 7, 1, 2, 0, 0);
        feed(frame, 0);
        const core::Wgs84Position points[]{*start, *goal};
        for (std::uint16_t i = 0; i < 2; ++i) {
            mavlink_msg_mission_item_int_pack(42, 190, &frame, 7, 1, i,
                MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, MAV_CMD_NAV_WAYPOINT, 0, 1,
                0, 0, 0, 0, std::lround(points[i].latitude.value * 1e7),
                std::lround(points[i].longitude.value * 1e7), 10, 0);
            feed(frame, 0);
        }
        return requests_ == 2 && acknowledgements_ == 1 && module_.start() == module::Status::active;
    }
    bool step() {
        if (state_.status >= 3) return true;
        const auto noise = [this]() {
            return config_.gps_noise * (2.0 * static_cast<double>(rng_()) / rng_.max() - 1.0);
        };
        state_.measured_east = state_.east + noise();
        state_.measured_north = state_.north + noise();
        const auto position = core::to_wgs84(anchor, {{state_.measured_east}, {state_.measured_north}});
        if (!position) { state_.status = 4; return false; }
        mavlink_message_t frame{};
        const auto now = static_cast<std::uint64_t>(state_.steps) * 50000;
        mavlink_msg_global_position_int_pack(42, 190, &frame, static_cast<uint32_t>(now / 1000),
            std::lround(position->latitude.value * 1e7), std::lround(position->longitude.value * 1e7),
            10000, 10000, std::lround(state_.velocity_north * 100),
            std::lround(state_.velocity_east * 100), 0, UINT16_MAX);
        feed(frame, now);
        const auto status = module_.status();
        if (status == module::Status::completed) {
            state_.status = 3;
            state_.target_north = state_.target_east = 0;
            return true;
        }
        if (status != module::Status::corrected && status != module::Status::on_course) {
            state_.status = 4;
            return false;
        }
        state_.status = status == module::Status::corrected ? 2 : 1;
        const double alpha = 1 - std::exp(-dt / config_.response_seconds);
        state_.velocity_east += alpha * (state_.target_east + config_.wind_east + gust_east_ - state_.velocity_east);
        state_.velocity_north += alpha * (state_.target_north + config_.wind_north + gust_north_ - state_.velocity_north);
        state_.east += state_.velocity_east * dt;
        state_.north += state_.velocity_north * dt;
        gust_east_ *= std::exp(-dt / 2.0);
        gust_north_ *= std::exp(-dt / 2.0);
        ++state_.steps;
        state_.time_s = state_.steps * dt;
        const auto de = config_.goal_east - config_.start_east;
        const auto dn = config_.goal_north - config_.start_north;
        const auto length = std::hypot(de, dn);
        state_.cross_track = (de * (state_.north - config_.start_north) -
                              dn * (state_.east - config_.start_east)) / length;
        state_.max_cross_track = std::max(state_.max_cross_track, std::abs(state_.cross_track));
        state_.distance_to_goal = std::hypot(config_.goal_east - state_.east,
                                             config_.goal_north - state_.north);
        return true;
    }
    SimulationState state() const { return state_; }
    void set_wind(double east, double north) { config_.wind_east = east; config_.wind_north = north; }
    void gust(double east, double north) {
        gust_east_ = std::clamp(gust_east_ + east, -15.0, 15.0);
        gust_north_ = std::clamp(gust_north_ + north, -15.0, 15.0);
    }
private:
    static core::GuidanceConfig guidance(const SimulationConfig& c) {
        core::GuidanceConfig g;
        g.cruise_speed.value = c.speed;
        g.max_speed.value = c.max_speed;
        g.reach_radius.value = c.reach_radius;
        return g;
    }
    static void output(void* context, const std::uint8_t* bytes, std::size_t size) {
        auto& self = *static_cast<Simulation*>(context);
        for (std::size_t i = 0; i < size; ++i) {
            const auto event = self.reader_.consume(protocol::InputChannel::Unspecified, bytes[i]);
            if (!event.frame) continue;
            if (event.frame->msgid == MAVLINK_MSG_ID_MISSION_REQUEST_INT) ++self.requests_;
            else if (event.frame->msgid == MAVLINK_MSG_ID_MISSION_ACK) {
                mavlink_mission_ack_t ack{};
                mavlink_msg_mission_ack_decode(&*event.frame, &ack);
                if (ack.type == MAV_MISSION_ACCEPTED) ++self.acknowledgements_;
            } else if (event.frame->msgid == MAVLINK_MSG_ID_SET_POSITION_TARGET_LOCAL_NED) {
                mavlink_set_position_target_local_ned_t target{};
                mavlink_msg_set_position_target_local_ned_decode(&*event.frame, &target);
                self.state_.target_east = target.vy;
                self.state_.target_north = target.vx;
                ++self.state_.outputs;
            }
        }
    }
    void feed(const mavlink_message_t& frame, std::uint64_t now) {
        std::array<std::uint8_t, MAVLINK_MAX_PACKET_LEN> bytes{};
        const auto size = mavlink_msg_to_send_buffer(bytes.data(), &frame);
        module_.feed(bytes.data(), size, {now}, {now});
    }
    SimulationConfig config_;
    std::mt19937 rng_;
    SimulationState state_{};
    protocol::FrameReader reader_;
    module::Module module_;
    double gust_east_ = 0, gust_north_ = 0;
    unsigned requests_ = 0, acknowledgements_ = 0;
};

bool valid(const SimulationConfig& c) {
    const double values[]{c.start_east,c.start_north,c.goal_east,c.goal_north,c.speed,c.max_speed,
                          c.reach_radius,c.wind_east,c.wind_north,c.gps_noise,c.response_seconds};
    for (const auto v : values) if (!std::isfinite(v)) return false;
    return std::abs(c.start_east) <= 500 && std::abs(c.start_north) <= 500 &&
           std::abs(c.goal_east) <= 500 && std::abs(c.goal_north) <= 500 &&
           std::hypot(c.goal_east-c.start_east, c.goal_north-c.start_north) >= 5 &&
           c.speed >= 0.5 && c.speed <= 30 && c.max_speed >= c.speed && c.max_speed <= 40 &&
           c.reach_radius >= 1 && c.reach_radius <= 20 &&
           std::abs(c.wind_east) <= 15 && std::abs(c.wind_north) <= 15 &&
           c.gps_noise >= 0 && c.gps_noise <= 3 &&
           c.response_seconds >= 0.1 && c.response_seconds <= 5;
}
}

extern "C" void* simulation_create(const SimulationConfig* config) {
    if (!config || !valid(*config)) return nullptr;
    try {
        auto instance = std::make_unique<Simulation>(*config);
        if (!instance->initialize()) return nullptr;
        return instance.release();
    } catch (...) { return nullptr; }
}
extern "C" void simulation_destroy(void* simulation) { delete static_cast<Simulation*>(simulation); }
extern "C" int simulation_step(void* simulation, SimulationState* state) {
    if (!simulation || !state) return 0;
    try {
        auto* instance = static_cast<Simulation*>(simulation);
        const bool ok = instance->step();
        *state = instance->state();
        return ok ? 1 : 0;
    } catch (...) { return 0; }
}
extern "C" int simulation_state(void* simulation, SimulationState* state) {
    if (!simulation || !state) return 0;
    *state = static_cast<Simulation*>(simulation)->state();
    return 1;
}
extern "C" int simulation_set_wind(void* simulation, double east, double north) {
    if (!simulation || !std::isfinite(east) || !std::isfinite(north) ||
        std::abs(east) > 15 || std::abs(north) > 15) return 0;
    static_cast<Simulation*>(simulation)->set_wind(east, north);
    return 1;
}
extern "C" int simulation_gust(void* simulation, double east, double north) {
    if (!simulation || !std::isfinite(east) || !std::isfinite(north) ||
        std::abs(east) > 15 || std::abs(north) > 15) return 0;
    static_cast<Simulation*>(simulation)->gust(east, north);
    return 1;
}
