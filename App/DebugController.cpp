#include "DebugController.hpp"

#include <cmath>

#include "AppConfig.hpp"
#include "WheelApp.hpp"

#if WHEEL_BUILD_DEBUG

namespace steering
{

float DebugController::clampAbs(float value, float limit)
{
    if (limit <= 0.0f)
    {
        return 0.0f;
    }
    if (value > limit)
    {
        return limit;
    }
    if (value < -limit)
    {
        return -limit;
    }
    return value;
}

void DebugController::clearEnable(WheelApp &app)
{
    g_wheel_debug.enable = 0U;
    WheelDebug::reset(app.debug_runtime);
    app.disableActuators();
    app.angle_reversed = 0U;
    app.mapped_target_deg = 0.0f;
    app.final_target_angle_deg = 0.0f;
    app.final_target_erpm = 0;
}

void DebugController::runDrivers(WheelApp &app)
{
    app.gm6020.controlStep(app.ms);
    app.vesc.controlStep(app.ms);
}

void DebugController::stopAndRun(WheelApp &app)
{
    clearEnable(app);
    runDrivers(app);
}

void DebugController::disableGmIfNeeded(WheelApp &app)
{
    if (app.gm6020.is_enabled != 0U)
    {
        app.gm6020.disable();
    }
}

void DebugController::disableVescIfNeeded(WheelApp &app)
{
    app.vesc.setTargetErpm(0);
    if (app.vesc.is_enabled != 0U)
    {
        app.vesc.disable();
    }
}

void DebugController::applyGmForMode(
    WheelApp &app,
    WheelDebugMode mode)
{
    if ((mode == WheelDebugMode::GmPositionStep) ||
        (mode == WheelDebugMode::GmPositionSine))
    {
        app.gm6020.setControlMode(Gm6020::ControlMode::Position);
        if (app.gm6020.is_enabled == 0U)
        {
            app.gm6020.enable();
        }
        app.gm6020.setTargetAngle(
            app.debug_runtime.ramp_output_angle_deg);
        app.mapped_target_deg =
            app.debug_runtime.source_angle_deg;
        app.final_target_angle_deg =
            app.debug_runtime.angle_result.target_angle_deg;
        app.final_target_erpm =
            app.debug_runtime.angle_result.target_erpm;
        app.angle_reversed =
            app.debug_runtime.angle_result.reversed;
        return;
    }

    app.gm6020.setControlMode(Gm6020::ControlMode::Speed);
    if (app.gm6020.is_enabled == 0U)
    {
        app.gm6020.enable();
    }
    app.gm6020.setTargetSpeed(g_wheel_debug.target_speed_rpm);
    app.final_target_erpm = 0;
}

void DebugController::applyVesc(WheelApp &app)
{
    int32_t erpm_limit = g_wheel_debug.erpm_limit;
    if (erpm_limit < 0)
    {
        erpm_limit = -erpm_limit;
    }

    if (app.vesc.is_enabled == 0U)
    {
        app.vesc.enable();
    }

    const int32_t target_erpm =
        static_cast<int32_t>(clampAbs(
            static_cast<float>(g_wheel_debug.target_erpm),
            static_cast<float>(erpm_limit)));
    app.vesc.setTargetErpm(target_erpm);
    app.final_target_erpm = target_erpm;
}

void DebugController::step(WheelApp &app)
{
    app.updateOnlineState();
    WheelDebug::update(
        g_wheel_debug,
        app.debug_runtime,
        app.target_ramp,
        app.gm6020.angle_deg,
        config::ControlDtS);

    const WheelDebugMode mode = app.debug_runtime.previous_mode;
    const bool want_gm =
        WheelDebug::usesGmPosition(mode) ||
        WheelDebug::usesGmSpeed(mode);
    const bool want_vesc = WheelDebug::usesVesc(mode);
    const bool ready =
        (g_wheel_debug.enable != 0U) &&
        (!want_gm || (app.gm6020_online != 0U)) &&
        (!want_vesc || (app.vesc_online != 0U));

    if ((app.ms < WheelApp::SelfTestMs) ||
        (mode == WheelDebugMode::Disabled) ||
        !ready)
    {
        stopAndRun(app);
        return;
    }

    if (want_gm)
    {
        applyGmForMode(app, mode);
    }
    else
    {
        disableGmIfNeeded(app);
    }

    if (want_vesc)
    {
        applyVesc(app);
    }
    else
    {
        disableVescIfNeeded(app);
    }

    app.wheel_active =
        ((want_gm && (app.gm6020.is_enabled != 0U)) ||
         (want_vesc && (app.vesc.is_enabled != 0U)))
            ? 1U
            : 0U;
    runDrivers(app);
}

} // namespace steering

#endif
