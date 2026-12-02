#include <module/module.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <iostream>
#include <vector>

struct Capture { std::size_t count = 0; };
void output(void* context, const std::uint8_t*, std::size_t) { ++static_cast<Capture*>(context)->count; }
void send(module::Module& module, const mavlink_message_t& frame, std::uint64_t now) {
    std::array<std::uint8_t, MAVLINK_MAX_PACKET_LEN> bytes{};
    const auto size = mavlink_msg_to_send_buffer(bytes.data(), &frame);
    module.feed(bytes.data(), size, {now}, {now});
}
int main() {
    Capture capture;
    module::Config cfg{7, 1, 0, 0, 32, core::StateSource::simulation,
                       {200000, 200000, std::nullopt, std::nullopt}, {}};
    module::Module m(cfg, output, &capture);
    mavlink_message_t msg{};
    mavlink_msg_mission_count_pack(42, 190, &msg, 7, 1, 2, 0, 0);
    send(m, msg, 0);
    for (std::uint16_t i = 0; i < 2; ++i) {
        mavlink_msg_mission_item_int_pack(42, 190, &msg, 7, 1, i,
            MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, MAV_CMD_NAV_WAYPOINT, 0, 1,
            0, 0, 0, 0, 500000000, 300000000 + i * 13950, 10, 0);
        send(m, msg, 0);
    }
    if (m.start() != module::Status::active) return 1;
    mavlink_msg_global_position_int_pack(42, 190, &msg, 0, 500000010, 300000000,
                                         10000, 10000, 0, 0, 0, UINT16_MAX);
    std::array<std::uint8_t, MAVLINK_MAX_PACKET_LEN> bytes{};
    const auto size = mavlink_msg_to_send_buffer(bytes.data(), &msg);
    constexpr std::size_t n = 100000;
    std::vector<std::uint64_t> elapsed;
    elapsed.reserve(n);
    const auto count_before = capture.count;
    for (std::size_t i = 0; i < n; ++i) {
        const auto now = static_cast<std::uint64_t>(i + 1) * 50000;
        const auto begin = std::chrono::steady_clock::now();
        const auto status = m.feed(bytes.data(), size, {now}, {now});
        const auto end = std::chrono::steady_clock::now();
        if (status != module::Status::corrected) return 2;
        elapsed.push_back(std::chrono::duration_cast<std::chrono::nanoseconds>(end - begin).count());
    }
    std::sort(elapsed.begin(), elapsed.end());
    if (capture.count - count_before != n) return 3;
    std::cout << "packets=" << n << " outputs=" << capture.count - count_before
              << " median_ns=" << elapsed[n / 2] << " p99_ns=" << elapsed[n * 99 / 100]
              << " max_ns=" << elapsed.back() << " seed=none\n";
}
