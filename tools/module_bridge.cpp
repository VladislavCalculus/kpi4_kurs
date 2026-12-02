#include <kpi4/module/module.hpp>

#include <cstdint>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace {
void output(void*, const std::uint8_t* bytes, std::size_t size) {
    std::cout << "out ";
    for (std::size_t i = 0; i < size; ++i)
        std::cout << std::hex << std::setw(2) << std::setfill('0') << unsigned(bytes[i]);
    std::cout << std::dec << '\n';
}
}
int main(int argc, char**) {
    using namespace kpi4;
    module::Config config{7, 1, 9, 2, 32, core::StateSource::simulation,
                          {200000, 200000, std::nullopt, std::nullopt}, {}};
    module::Module instance(config, argc == 1 ? output : nullptr, nullptr);
    std::string line;
    while (std::getline(std::cin, line)) {
        std::istringstream input(line);
        std::string command;
        input >> command;
        module::Status result = instance.status();
        if (command == "start") result = instance.start();
        else if (command == "poll") {
            std::uint64_t now;
            if (!(input >> now)) return 2;
            result = instance.poll({now});
        } else if (command == "feed") {
            std::uint64_t measured, now;
            std::string hex;
            if (!(input >> measured >> now >> hex) || hex.size() % 2) return 2;
            std::vector<std::uint8_t> bytes;
            for (std::size_t i = 0; i < hex.size(); i += 2) {
                const auto value = std::stoul(hex.substr(i, 2), nullptr, 16);
                bytes.push_back(static_cast<std::uint8_t>(value));
            }
            result = instance.feed(bytes.data(), bytes.size(), {measured}, {now});
        } else return 2;
        std::cout << "status " << static_cast<int>(result) << '\n';
    }
}
