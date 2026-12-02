#include <state/simulated_provider.hpp>

#include <utility>

namespace state {

void SimulatedStateProvider::publish(core::StateSample sample) {
    sample.source = core::StateSource::simulation;
    latest_ = sample;
}

std::optional<core::StateSample> SimulatedStateProvider::take_latest() {
    return std::exchange(latest_, std::nullopt);
}

}  // namespace state
