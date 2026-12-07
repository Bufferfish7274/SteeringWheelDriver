#ifndef SETPOINT_RAMP_HPP
#define SETPOINT_RAMP_HPP

namespace steering
{

class SetpointRamp
{
public:
    struct Config
    {
        float max_speed_deg_s;
        float max_accel_deg_s2;
    };

    SetpointRamp() = default;
    SetpointRamp(const SetpointRamp &) = delete;
    SetpointRamp &operator=(const SetpointRamp &) = delete;

    void init(float initial_angle_deg,
              const Config &config);
    void reset(float current_angle_deg);
    void setDesired(float desired_angle_deg);
    void update(float dt_s);

    float output() const;
    float velocity() const;

    float desired_angle_deg;
    float output_angle_deg;
    float velocity_deg_s;
    float max_speed_deg_s;
    float max_accel_deg_s2;
};

} // namespace steering

#endif
