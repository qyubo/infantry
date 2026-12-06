#pragma once

#include <array>

namespace robot::chassis
{
struct velocity
{
    float vx = 0.0f; // m/s, forward positive
    float vy = 0.0f; // m/s, left positive
    float wz = 0.0f; // rad/s, counterclockwise positive viewed from above
};

struct geometry
{
    float wheel_radius_m;
    float chassis_radius_m; // chassis center to wheel center
    float max_wheel_speed; // output-shaft rad/s; zero disables output
    std::array<float, 4> wheel_direction; // LF, LB, RB, RF; each +1 or -1
};

using wheel_speeds = std::array<float, 4>;

// Square X-drive. Returns output-shaft rad/s in LF, LB, RB, RF order.
// Invalid inputs/configuration return four zeros. This function performs no I/O.
wheel_speeds calculate_wheel_speeds(const velocity& command, const geometry& config) noexcept;
} // namespace robot::chassis
