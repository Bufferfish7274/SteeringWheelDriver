#include "StatusLeds.hpp"

#include "AppConfig.hpp"
#include "WheelApp.hpp"

namespace steering
{

namespace
{

constexpr uint32_t UpdateMs = 10U;
constexpr uint32_t DebugHeartbeatMs = 500U;
constexpr uint16_t AllPins =
    GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7;

uint32_t elapsedMs(uint32_t now_ms, uint32_t timestamp_ms)
{
    return static_cast<uint32_t>(now_ms - timestamp_ms);
}

} // namespace

void StatusLeds::reset()
{
    last_update_ms_ = 0U;
}

void StatusLeds::poll(WheelApp &app, uint32_t now_ms)
{
    if (elapsedMs(now_ms, last_update_ms_) <
        UpdateMs)
    {
        return;
    }
    last_update_ms_ = now_ms;
    update(app);
}

void StatusLeds::update(WheelApp &app)
{
    if (app.ms < WheelApp::SelfTestMs)
    {
        HAL_GPIO_WritePin(
            GPIOB,
            AllPins,
            GPIO_PIN_RESET);
        return;
    }

    uint8_t enabled = 0U;

#if WHEEL_BUILD_DEBUG
    const uint8_t heartbeat =
        (((app.ms / DebugHeartbeatMs) % 2U) == 0U)
            ? 1U
            : 0U;
    const WheelDebugMode mode = g_wheel_debug.mode;
    if (WheelDebug::usesVesc(mode))
    {
        enabled = app.vesc.is_enabled;
    }
    else if (WheelDebug::usesGmPosition(mode) ||
             WheelDebug::usesGmSpeed(mode))
    {
        enabled = app.gm6020.is_enabled;
    }
    HAL_GPIO_WritePin(
        GPIOB,
        GPIO_PIN_4,
        (heartbeat != 0U) ? GPIO_PIN_RESET : GPIO_PIN_SET);
#else
    enabled =
        ((app.wheel_active != 0U) &&
         (app.gm6020.is_enabled != 0U) &&
         (app.vesc.is_enabled != 0U))
            ? 1U
            : 0U;
    HAL_GPIO_WritePin(
        GPIOB,
        GPIO_PIN_4,
        (app.master.link_valid != 0U)
            ? GPIO_PIN_RESET
            : GPIO_PIN_SET);
#endif

    HAL_GPIO_WritePin(
        GPIOB,
        GPIO_PIN_5,
        (app.vesc_online != 0U)
            ? GPIO_PIN_RESET
            : GPIO_PIN_SET);
    HAL_GPIO_WritePin(
        GPIOB,
        GPIO_PIN_6,
        (enabled != 0U) ? GPIO_PIN_RESET : GPIO_PIN_SET);
    HAL_GPIO_WritePin(
        GPIOB,
        GPIO_PIN_7,
        (app.gm6020_online != 0U)
            ? GPIO_PIN_RESET
            : GPIO_PIN_SET);
}

} // namespace steering
