#pragma once

#include <core/types.hpp>
#include <protocol/mission_transfer.hpp>

#include <cstdint>
#include <variant>

namespace protocol {

enum class MissionNormalizationError {
    UnsupportedFrame,
    MissingPosition,
    LatitudeOutOfRange,
    LongitudeOutOfRange,
    NonFiniteAltitude,
};

using MissionNormalizationResult =
    std::variant<core::MissionItem, MissionNormalizationError>;

// Normalizes global MISSION_ITEM_INT coordinates while preserving the
// altitude reference. Non-global frames require a separate origin/transform.
MissionNormalizationResult normalize_mission_item(const MissionItemInt& item);

}  // namespace protocol
