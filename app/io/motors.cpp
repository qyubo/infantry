#include "motors.hpp"

#include "../robot_config.hpp"
#include "dji_manager.hpp"

#include <array>
#include <cstddef>

namespace robot::motors
{
namespace
{
std::array<motor::dji::m3508, 4> wheels{
    motor::dji::m3508{cfg::wheel_gear_ratio},
    motor::dji::m3508{cfg::wheel_gear_ratio},
    motor::dji::m3508{cfg::wheel_gear_ratio},
    motor::dji::m3508{cfg::wheel_gear_ratio},
};
motor::dji::manager chassis_manager;
constexpr std::array<std::uint16_t, 4> feedback_ids{
    cfg::wheel_lf_id, cfg::wheel_lb_id, cfg::wheel_rb_id, cfg::wheel_rf_id};
std::size_t registered_count = 0;
} // namespace

bool register_chassis() noexcept
{
    // Resume after a partial registration without registering an existing motor twice.
    while (registered_count < wheels.size())
    {
        auto& wheel = wheels[registered_count];
        wheel.speed_pid.tune(
            cfg::wheel_speed_pid.kp, cfg::wheel_speed_pid.ki, cfg::wheel_speed_pid.kd);
        wheel.speed_pid.max_iout = cfg::wheel_speed_pid.max_iout;
        if (!chassis_manager.register_motor(
                wheel, cfg::chassis_can.instance, feedback_ids[registered_count]))
        {
            return false;
        }
        ++registered_count;
    }
    return true;
}
} // namespace robot::motors
