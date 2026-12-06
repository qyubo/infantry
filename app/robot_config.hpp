#pragma once

#include "control/chassis.hpp"
#include "bsp_can.hpp"
#include "m3508.hpp"

#include <array>
#include <cstdint>

namespace robot::cfg
{
// Wheel order: LF, LB, RB, RF.
inline constexpr bsp::can::config chassis_can{
    bsp::can::handle::fdcan2, bsp::can::id_type::standard};
inline constexpr std::uint16_t wheel_lf_id = 0x201;
inline constexpr std::uint16_t wheel_lb_id = 0x202;
inline constexpr std::uint16_t wheel_rb_id = 0x203;
inline constexpr std::uint16_t wheel_rf_id = 0x204;

inline constexpr auto wheel_gear_ratio = motor::dji::m3508::gear_ratio::xroll_gearbox;
inline constexpr std::array<float, 4> wheel_direction{1.0f, 1.0f, 1.0f, 1.0f};
inline constexpr float wheel_radius_m = 0.035f;
// Distance from the chassis center to each wheel center.
inline constexpr float chassis_radius_m = 0.2f;
// Zero keeps chassis output disabled until a safe output-shaft speed is configured.
inline constexpr float max_wheel_speed = 0.0f;
inline constexpr chassis::geometry chassis_geometry{
    wheel_radius_m, chassis_radius_m, max_wheel_speed, wheel_direction};

struct pid_params
{
    float kp;
    float ki;
    float kd;
    float max_iout;
};

// The DJI driver owns the speed PID and its output-current limit.
inline constexpr pid_params wheel_speed_pid{200.0f, 0.2f, 0.0f, 4000.0f};
inline constexpr std::uint32_t chassis_period_ticks = 1;
} // namespace robot::cfg
