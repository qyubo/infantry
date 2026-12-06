#include "chassis.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace robot::chassis
{
wheel_speeds calculate_wheel_speeds(const velocity& command, const geometry& config) noexcept
{
    if (!std::isfinite(command.vx) || !std::isfinite(command.vy) ||
        !std::isfinite(command.wz) || !std::isfinite(config.wheel_radius_m) ||
        !std::isfinite(config.chassis_radius_m) || !std::isfinite(config.max_wheel_speed) ||
        config.wheel_radius_m <= 0.0f || config.chassis_radius_m <= 0.0f ||
        config.max_wheel_speed <= 0.0f)
    {
        return {};
    }
    for (const float direction : config.wheel_direction)
    {
        if (direction != 1.0f && direction != -1.0f)
        {
            return {};
        }
    }

    constexpr float diagonal = 0.7071067812f;
    const float x = diagonal * command.vx;
    const float y = diagonal * command.vy;
    const float rotation = config.chassis_radius_m * command.wz;
    wheel_speeds speeds{
        (-x + y + rotation) / config.wheel_radius_m,
        (-x - y + rotation) / config.wheel_radius_m,
        (x - y + rotation) / config.wheel_radius_m,
        (x + y + rotation) / config.wheel_radius_m,
    };

    float peak = 0.0f;
    for (const float speed : speeds)
    {
        if (!std::isfinite(speed))
        {
            return {};
        }
        peak = std::max(peak, std::abs(speed));
    }
    const float scale = peak > config.max_wheel_speed ? config.max_wheel_speed / peak : 1.0f;
    for (std::size_t i = 0; i < speeds.size(); ++i)
    {
        speeds[i] *= scale * config.wheel_direction[i];
    }
    return speeds;
}
} // namespace robot::chassis
