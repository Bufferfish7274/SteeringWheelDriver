# 舵轮驱动调试模式

调试固件与正式固件使用相同的 App、GM6020、VESC 和 CAN 驱动，只替换控制
输入和安全门控。调试固件不启动 CAN2，不要求主控心跳或控制帧，但执行器
在线超时、显式使能、电压/RPM 限幅和失能零输出始终有效。

## 构建与上电

把 `App/AppConfig.hpp` 中的 `WHEEL_BUILD_DEBUG` 改为 1，重新编译并烧录；
改回 0 即恢复正式固件。

正式固件是否使用位置斜坡由 `WHEEL_PRODUCTION_USE_RAMP` 决定：1 启用，
0 禁用。该宏只影响正式构建；调参构建始终保留 `g_app.target_ramp`，
并使用 `g_wheel_debug.use_ramp` 在运行时选择是否经过斜坡。

上电后的 500 ms 自检期间四个 LED 常亮，两个执行器保持失能。

Watch 中首先展开：

```text
g_wheel_debug
g_app
```

`g_wheel_debug.mode` 的取值：

|   值 | 模式                 | 使用设备       | 目标变量                                  |
| --: | ------------------ | ---------- | ------------------------------------- |
|   0 | `DISABLED`         | 无          | 无                                     |
|   1 | `GM_POSITION_STEP` | GM6020 位置环 | `target_angle_deg`                    |
|   2 | `GM_POSITION_SINE` | GM6020 位置环 | `wave_amplitude_deg`、`wave_period_ms` |
|   3 | `GM_SPEED`         | GM6020 速度环 | `target_speed_rpm`                    |
|   4 | `VESC_SPEED`       | VESC       | `target_erpm`                         |

选择模式后，必须单独设置：

```text
g_wheel_debug.enable = 1
```

模式变化、设备反馈超时或切换回 `DISABLED` 都会把 `enable` 清零。恢复
设备后必须重新使能，不会自动继续旧目标。

## GM6020 位置阶跃

示例配置
```text
g_wheel_debug.mode = 1
g_wheel_debug.target_angle_deg = 30
g_wheel_debug.direction_erpm = 100
g_wheel_debug.use_ramp = 1
g_wheel_debug.enable = 1
```

- `target_angle_deg` 是舵轮本地坐标角；
- `direction_erpm` 只参与 `AngleOpt` 的 180° 等价方向选择，不驱动 VESC；
- `direction_erpm=0` 时仍选择距离当前舵向更近的物理候选，可能把目标角
  改到反向朝向；
- `use_ramp=1` 时目标先经过位置斜坡，0 时直接进入位置环；
- 调参构建始终保留 `g_app.target_ramp`，不受
  `WHEEL_PRODUCTION_USE_RAMP` 影响；
- 斜坡参数只来自 `RampMaxSpeedDegS` 和 `RampMaxAccelDegS2`。

## GM6020 正弦

正弦模式默认从使能时的实际位置起相。
示例配置：

```text
g_wheel_debug.mode = 2
g_wheel_debug.wave_amplitude_deg = 30
g_wheel_debug.wave_period_ms = 4000
g_wheel_debug.direction_erpm = 100
g_wheel_debug.use_ramp = 1
g_wheel_debug.enable = 1
```
- 正弦模式下 `wave_amplitude_deg` 限制到 `DebugMaxAmplitudeDeg`，周期不小于 `DebugMinPeriodMs`。

## GM6020 速度阶跃

示例配置：

```text
g_wheel_debug.mode = 3
g_wheel_debug.target_speed_rpm = 50
g_wheel_debug.enable = 1
```

实际速度目标限制到 `g_app.gm6020.max_speed_rpm`，最终电压限制到
`g_app.gm6020.voltage_limit_raw`。

## VESC 速度

示例配置

```text
g_wheel_debug.mode = 4
g_wheel_debug.target_erpm = 100
g_wheel_debug.enable = 1
```

目标 ERPM 在 VESC 最终下发层按 `VescMaxErpm` 限幅。GM6020 在该模式下
保持失能零输出。

## 调参

位置和速度 PID 参数在 Watch 中直接修改：

```text
g_app.gm6020.position_pid.kp
g_app.gm6020.position_pid.ki
g_app.gm6020.position_pid.kd
g_app.gm6020.speed_pid.kp
g_app.gm6020.speed_pid.ki
g_app.gm6020.speed_pid.kd
```

运行时限幅：

```text
g_app.gm6020.max_speed_rpm
g_app.gm6020.voltage_limit_raw
g_app.vesc.max_erpm
```

找到合适参数后，必须停机并回填 [AppConfig.hpp](../App/AppConfig.hpp)，重新
把宏改回 0 并重新编译正式固件。Watch 修改不会写入 Flash。

## 串口

正式和调试固件统一输出 13 列 FireWater CSV：

|  通道 | 内容                 |
| --: | ------------------ |
|   0 | 时间，ms              |
|   1 | 故障标志               |
|   2 | 主控 ERPM            |
|   3 | 主控角度码              |
|   4 | 主控目标角×100          |
|   5 | 坐标映射后目标角×100       |
|   6 | AngleOpt 最终舵向角×100 |
|   7 | AngleOpt 最终 ERPM   |
|   8 | GM6020 实际角×100     |
|   9 | GM6020 转速，RPM      |
|  10 | GM6020 目标电压 raw    |
|  11 | VESC 实际 ERPM       |
|  12 | 波形源角×100           |

角度按100倍缩放。调试参数通过 Keil Watch 查看，不进入串口。
断开 GM6020 后应看到目标电压归零；恢复反馈后必须重新设置 `enable=1`。
