#pragma once

#include <cstdint>

namespace touch_click
{
// PoseGoal.pose is the contact flange pose; waypoints[0] is the pre-contact
// flange pose in the same frame and orientation. Legacy modes 0..2 are unchanged.
constexpr std::uint8_t kPlannerMode = 3;
constexpr double kStandOffMeters = 0.020;
}
