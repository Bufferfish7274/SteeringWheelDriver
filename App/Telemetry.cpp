#include "Telemetry.hpp"

#include <cstdio>

#include "AppConfig.hpp"
#include "WheelApp.hpp"

namespace steering
{

namespace
{

uint32_t elapsedMs(uint32_t now_ms, uint32_t timestamp_ms)
{
    return static_cast<uint32_t>(now_ms - timestamp_ms);
}

} // namespace

void Telemetry::reset()
{
    busy_ = 0U;
    last_send_ms_ = 0U;
    buffer_[0] = '\0';
}

void Telemetry::onTxComplete()
{
    busy_ = 0U;
}

void Telemetry::poll(WheelApp &app, uint32_t now_ms)
{
    if ((busy_ != 0U) ||
        (elapsedMs(now_ms, last_send_ms_) <
         PollPeriodMs))
    {
        return;
    }

    last_send_ms_ = now_ms;
    send(app);
}

void Telemetry::send(WheelApp &app)
{
    int master_erpm = 0;
    unsigned master_angle_code = 0U;
    int master_target_angle_x100 = 0;
    int source_angle_x100 = 0;

#if !WHEEL_BUILD_DEBUG
    master_erpm = app.master.drive_erpm;
    master_angle_code = app.master.angle_code;
    master_target_angle_x100 =
        static_cast<int>(app.master.target_angle_deg * 100.0f);
#else
    source_angle_x100 =
        static_cast<int>(app.debug_runtime.source_angle_deg * 100.0f);
#endif

    int length = std::snprintf(
        buffer_,
        sizeof(buffer_),
        "%u,%u,%d,%u,%d,%d,%d,%d,%d,%d,%d,%d,%d\r\n",
        static_cast<unsigned>(app.ms),
        static_cast<unsigned>(app.faultFlags()),
        master_erpm,
        master_angle_code,
        master_target_angle_x100,
        static_cast<int>(app.mapped_target_deg * 100.0f),
        static_cast<int>(app.final_target_angle_deg * 100.0f),
        static_cast<int>(app.final_target_erpm),
        static_cast<int>(app.gm6020.angle_deg * 100.0f),
        static_cast<int>(app.gm6020.speed_rpm),
        static_cast<int>(app.gm6020.target_voltage),
        static_cast<int>(app.vesc.actual_erpm),
        source_angle_x100);

    if ((length > 0) &&
        (static_cast<uint32_t>(length) < sizeof(buffer_)))
    {
        if (HAL_UART_Transmit_IT(
                app.huart1,
                reinterpret_cast<uint8_t *>(buffer_),
                static_cast<uint16_t>(length)) == HAL_OK)
        {
            busy_ = 1U;
        }
    }
}

} // namespace steering
