#include <mission/route_follower.hpp>

#include <utility>

namespace mission {
namespace {
core::SegmentStep status_only(core::ModuleStatus status,
                             std::optional<std::uint32_t> segment = std::nullopt) {
    return {{std::nullopt, std::nullopt, segment, false, status}, std::nullopt};
}
core::ModuleStatus check_route(const std::vector<core::MissionItem>& items,
                               core::GuidanceConfig config) {
    if (items.size() < 2) return core::ModuleStatus::invalid_mission;
    // Reject the complete route before issuing any target. Reuse the same
    // configuration/geometry checks as the segment controller.
    for (std::size_t i = 1; i < items.size(); ++i) {
        const core::StateSample probe{{0}, {0}, core::StateSource::simulation,
            items[i - 1].target, std::nullopt, core::NorthEastVelocity{{0}, {0}},
            std::nullopt, std::nullopt, std::nullopt};
        const auto checked = core::follow_segment(items[i - 1], items[i], probe, config);
        if (!checked.geometry) return checked.guidance.status;
    }
    return core::ModuleStatus::ready;
}
}  // namespace

RouteFollower::RouteFollower(std::vector<core::MissionItem> items, core::GuidanceConfig config)
    : items_(std::move(items)), config_(config), initial_status_(check_route(items_, config_)) {
}

std::optional<std::uint32_t> RouteFollower::active_segment() const {
    if (initial_status_ != core::ModuleStatus::ready || completed_ + 1 >= items_.size())
        return std::nullopt;
    return items_[completed_ + 1].sequence;
}

bool RouteFollower::configure(core::GuidanceConfig config) {
    if (check_route(items_, config) != core::ModuleStatus::ready) return false;
    config_ = config;
    return true;
}

core::SegmentStep RouteFollower::update(const core::StateSample& sample) {
    if (initial_status_ != core::ModuleStatus::ready) return status_only(initial_status_);
    if (completed_ + 1 == items_.size()) return status_only(core::ModuleStatus::mission_completed);
    while (completed_ + 1 < items_.size()) {
        auto step = core::follow_segment(items_[completed_], items_[completed_ + 1], sample, config_);
        if (step.guidance.status != core::ModuleStatus::target_reached) return step;
        ++completed_;
        if (completed_ + 1 == items_.size()) {
            step.guidance.status = core::ModuleStatus::mission_completed;
            step.guidance.active_segment.reset();
            return step;
        }
        // The same accepted sample starts the next segment, without an empty
        // command cycle at an intermediate waypoint.
    }
    return status_only(core::ModuleStatus::mission_completed);
}
}  // namespace mission
