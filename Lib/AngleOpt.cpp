#include "AngleOpt.hpp"

#include <cmath>

namespace steering::angle_opt
{

namespace
{

float wrap360(float angle_deg)
{
    angle_deg = std::fmod(angle_deg, 360.0f);
    if (angle_deg < 0.0f)
    {
        angle_deg += 360.0f;
    }
    return angle_deg;
}

float wrap180(float angle_deg)
{
    angle_deg = wrap360(angle_deg);
    if (angle_deg >= 180.0f)
    {
        angle_deg -= 360.0f;
    }
    return angle_deg;
}

} // namespace

Result select(float current_angle_deg,
              float target_angle_deg,
              int32_t target_erpm)
{
    const float current_norm = wrap360(current_angle_deg);
    const float target_norm = wrap360(target_angle_deg);
    const float reversed_norm = wrap360(target_norm + 180.0f);

    const float normal_error =
        std::fabs(wrap180(target_norm - current_norm));
    const float reversed_error =
        std::fabs(wrap180(reversed_norm - current_norm));

    Result result;
    if (reversed_error < normal_error)
    {
        result.target_angle_deg = reversed_norm;
        result.target_erpm = -target_erpm;
        result.reversed = 1U;
    }
    else
    {
        result.target_angle_deg = target_norm;
        result.target_erpm = target_erpm;
        result.reversed = 0U;
    }
    return result;
}

} // namespace steering::angle_opt
