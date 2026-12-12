# 舵轮分控板驱动

基于 STM32F405RGT6 的单舵轮控制固件。分控板通过 CAN2 接收主控目标，
通过 CAN1 控制 GM6020 舵向电机和 VESC 轮向驱动，并输出 UART 调试遥测。

4.0 设计思路、功能范围和版本边界见[Docs/Design-v4.0.md](Docs/Design-v4.0.md)。
1.0 历史设计见[Docs/Design-v1.0.md](Docs/Design-v1.0.md)。

## 系统结构

```text
主控板
  │ CAN2：0x101/0x102 组控制 / 0x111/0x112 组心跳
  ▼
舵轮分控板
  ├─ App：组合对象、安全状态机、构建模式调度
  ├─ MasterCan：协议解码、控制可用、链路超时
  ├─ AngleOpt：选择最短物理等效舵向，并决定 ERPM 符号
  ├─ SetpointRamp：限制 GM6020 目标角速度和角加速度
  ├─ GM6020：舵向位置环
  └─ VESC：轮向速度环
        │ CAN1：本地电机总线
        ├─ GM6020 反馈/电压指令
        └─ VESC 状态/ERPM 指令
```

## 硬件连接

| 接口     | 引脚        | 用途                   |
| ------ | --------- | -------------------- |
| CAN1   | PA11/PA12 | GM6020 与 VESC，本地电机总线 |
| CAN2   | PB12/PB13 | 主控总线                 |
| USART1 | PA9/PA10  | 115200、8N1 调试遥测      |
| LED    | PB4～PB7   | 低电平点亮                |

两路 CAN 均为经典 CAN，波特率 `1 Mbps`。总线两端应各有 `120 Ω`
终端电阻，所有节点必须共地，且 CAN_H/CAN_L 不得反接。

## 固定配置

| 项目             | 当前值                   |
| -------------- | --------------------- |
| 主控轮号           | 1                     |
| GM6020 ID      | 1                     |
| GM6020 机械零位原始角 | 1386                  |
| GM6020 角度方向    | `+1`                  |
| GM6020 电压方向    | `+1`                  |
| GM6020 传动比     | 1.0                   |
| VESC 控制器 ID    | 67                    |
| 主控角度映射         | `sign=+1`、`offset=0°` |

配置集中在 [AppConfig.hpp](App/AppConfig.hpp)。修改机械零位、设备 ID、
PID、斜坡或安全限幅时，应优先修改这些宏，不要在业务函数中写死。

正式版是否使用位置斜坡由 `WHEEL_PRODUCTION_USE_RAMP` 控制：

- `WHEEL_PRODUCTION_USE_RAMP=1`：GM6020 目标角经过位置斜坡，默认值；
- `WHEEL_PRODUCTION_USE_RAMP=0`：正式版裁掉 `target_ramp` 和斜坡参数，
  `AngleOpt` 最终目标角直接进入 GM6020 位置环。

该宏只影响 `WHEEL_BUILD_DEBUG=0` 的正式构建。调参构建始终保留
`g_wheel_debug.use_ramp` 运行时开关。

## 模块文档

各生产模块的接口、算法和约束见 [Lib/Docs/README.md](Lib/Docs/README.md)。

## 启动顺序

`main.c` 只保留外设初始化和 App 调用。启动顺序为：

1. 初始化 GPIO、CAN1、CAN2、TIM6 和 USART1；
2. `WheelApp_Init()` 初始化 GM6020、VESC、按宏启用的位置斜坡和构建对应的输入层；
3. `WheelApp_Start()` 启动 CAN1，正式版继续启动 CAN2，并只接收本轮所属组的控制和心跳 ID；
4. 最后启动 TIM6 1 kHz 中断；
5. 主循环只调用 `WheelApp_Loop()`，由 App 调度 LED 和串口遥测。

上电后前 500 ms 四个 LED 常亮，同时禁止两个执行器使能。

## 运行时行为

```text
BOOT / 自检
    │ 500 ms 且链路正常
    ▼
WAIT_COMMAND ──收到新控制帧──▶ ACTIVE
    ▲                             │
    │                         任一故障
    │                             ▼
    └──── 全部恢复且收到新控制帧 ── FAULT
```

- `WAIT_COMMAND`：主控心跳可能正常，但尚未收到控制目标，整轮保持失能。
- `ACTIVE`：GM6020 和 VESC 同时使能，目标持续有效。
- `FAULT`：主控、GM6020 或 VESC 任一失效，整轮立即失能。
- 故障期间收到的控制帧会被丢弃；恢复后必须重新收到控制帧。

控制命令的数据流：

```text
主控目标角
  → 坐标映射
  → AngleOpt 选择最终舵向与 ERPM 符号
  → GM6020 可选位置斜坡 + 位置环
  → VESC 内置速度环
```

角度候选只在收到新控制帧时计算一次，避免当前角变化导致候选方向在
1 kHz 循环中反复切换。

## 主控 CAN 协议

### 控制帧

- 标准数据帧；
- ID：`0x100 + group`，其中 `group = (wheel_id + 1) / 2`；
- DLC：8；
- 主控在组内任一轮目标变化时发送，帧内同时携带同组两个轮的当前目标。

| 舵轮 | 控制 ID | 帧内槽位 |
|---:|---:|---|
| 1 | `0x101` | `Data[0..3]` |
| 2 | `0x101` | `Data[4..7]` |
| 3 | `0x102` | `Data[0..3]` |
| 4 | `0x102` | `Data[4..7]` |

每个槽位内为大端 `int16 ERPM + uint16 角度码`：

| 槽内字节                        | 内容                                 |
| --------------------------- | ---------------------------------- |
| `Data[0..1]` 或 `Data[4..5]` | 大端 `int16 ERPM`，范围 `-32768..32767` |
| `Data[2..3]` 或 `Data[6..7]` | 大端角度码，范围 `0..16383`                |

### 心跳帧

- 标准数据帧；
- ID：`0x110 + group`；
- 轮 1/2 使用 `0x111`，轮 3/4 使用 `0x112`；
- DLC：8，负载全 0；
- 建议主控每 80 ms 发送一次。

任一有效的本组控制帧都会刷新同组两个轮的控制可用状态。控制目标在链路
正常期间持续有效；链路超过 500 ms 无本组控制帧或心跳后，分控板清除
`control_seen` 并进入整轮故障状态。

## 本地 CAN 设备

### GM6020

- 当前使用旧版固件默认电压控制模式；
- ID 1 的控制帧为 `0x1FF`；
- 反馈帧为 `0x204 + ID`，ID 1 对应 `0x205`；
- 反馈为 1 kHz；
- 机械角范围 `0..8191`；
- 软件零位为 `1386`，在该位置换算后的舵轮角约为 `0°`。

### VESC

- 扩展帧；
- `SET_RPM`：`(3 << 8) | 67 = 0x343`；
- `STATUS`：`(9 << 8) | 67 = 0x943`；
- VESC 状态建议 50 Hz；
- 驱动超时为 100 ms；
- ERPM 下发绝对限幅为 `20000`；
- 分控板每 1 ms 更新一次 ERPM 指令。

## 角度与斜坡

`AngleOpt` 在两个物理等价方向中选择距离当前舵向更近的方案：

```text
A: (target_angle,  target_erpm)
B: (target_angle + 180°, -target_erpm)
```

例如当前 `0°`、目标 `100°`、ERPM 为正时，方案 B 只需转到 `280°`
并反转 ERPM，因此会选择 B。

该比较使用最短角距离，等价于同时考虑候选角的 `±360°` 副本。ERPM 为 0
时两个方案仍参与比较；选择 B 后舵向目标取 180° 等价朝向，ERPM 保持 0。

`WHEEL_PRODUCTION_USE_RAMP=1` 时，GM6020 目标角经过位置斜坡：

- 最大角速度：`790 °/s`；
- 最大角加速度：`4000 °/s²`。

斜坡只作用于 GM6020 目标角。VESC ERPM 在最终下发层统一限幅到
`±VescMaxErpm`，正式和调试模式共用这一限制。`WHEEL_PRODUCTION_USE_RAMP=0`
时不创建斜坡对象，也不执行斜坡限速，`AngleOpt` 最终目标角会在下一个
1 ms 控制周期直接送入位置环。

## 机械零位校准

GM6020 原始角范围为 `0..8191`。修改
`steering::config::Gm6020ZeroRaw` 后，反馈角和目标角会同时以新位置为 `0°`。

推荐流程：

1. 给分控板供电，但不连接主控，确保电机失能；
2. 将舵轮转到机械零位；
3. 在 Keil Watch 中读取 `g_app.gm6020.raw_angle`；
4. 将 [AppConfig.hpp](App/AppConfig.hpp) 中 `steering::config::Gm6020ZeroRaw` 改为该值；
5. 重新编译、烧录；
6. 保持主控断开，确认 GM6020 实际角显示接近 `0°`；
7. 正反旋转舵轮，确认角度变化方向正确。

如果串口只能显示 GM6020 实际角×100，而当前零位为 `old_zero`：

```text
delta_raw = round(displayed_angle_deg × 8192 / 360)
new_zero  = (old_zero + delta_raw) mod 8192
```

## 安全策略

以下任一条件不满足时，GM6020 和 VESC 都失能并持续发送零输出：

- 主控 `link_valid=1`；
- 主控 `control_seen=1`；
- GM6020 在 20 ms 超时窗口内在线；
- VESC 在 100 ms 超时窗口内在线。

故障后的恢复要求：

1. 主控链路和执行器全部恢复在线；
2. 收到一帧新的有效控制命令；
3. 角度候选重新选择后，两个执行器再次同时使能。

## LED

所有 LED 均为低电平点亮。

| LED | 含义        |
| --- | --------- |
| PB4 | 主控链路有效    |
| PB5 | VESC 在线   |
| PB6 | 整轮已使能     |
| PB7 | GM6020 在线 |

任一执行器或主控失效时，对应在线灯熄灭，同时 PB6 熄灭。

## UART 遥测

USART1 使用 `115200、8N1`，每 20 ms 尝试发送一次，即 50 Hz。
串口为非阻塞发送；若上一帧尚未完成，则跳过本次遥测。

输出为 FireWater 兼容的 27 列 CSV：

|  通道 | 内容                 |
| --: | ------------------ |
|   0 | 时间，ms              |
|   1 | 主控 `link_valid`    |
|   2 | 主控 `control_seen`  |
|   3 | GM6020 在线          |
|   4 | VESC 在线            |
|   5 | 整轮活动               |
|   6 | 方向反转标志             |
|   7 | 需要新控制帧             |
|   8 | 主控 ERPM            |
|   9 | 主控角度码              |
|  10 | 主控目标角×100          |
|  11 | 坐标映射后目标角×100       |
|  12 | AngleOpt 最终舵向角×100 |
|  13 | AngleOpt 最终 ERPM   |
|  14 | GM6020 实际角×100     |
|  15 | GM6020 转速，RPM      |
|  16 | GM6020 转矩电流 raw    |
|  17 | GM6020 温度          |
|  18 | GM6020 目标电压 raw    |
|  19 | VESC 实际 ERPM       |
|  20 | VESC 实际电流，mA       |
|  21 | VESC 占空比×1000      |
|  22 | 位置斜坡输出角×100        |
|  23 | 位置斜坡速度，°/s         |
|  24 | 距上一控制帧的时间，ms       |
|  25 | 距上一心跳帧的时间，ms       |
|  26 | 故障标志               |
|     |                    |

调试固件保持以上 27 列不变，并在末尾追加调试模式、使能、位置源角、
方向 ERPM、GM 目标 RPM、PID 中间项、CAN1 状态和 ERPM 上限。字段定义见
[调试模式说明](Docs/DebugMode.md)。

### 故障标志

| 位 | 值 | 含义 |
|---:|---:|---|
| bit0 | 1 | 主控链路无效 |
| bit1 | 2 | 尚未收到控制目标 |
| bit2 | 4 | GM6020 离线 |
| bit3 | 8 | VESC 离线 |
| bit4 | 16 | 需要新控制帧 |
| bit5 | 32 | GM6020 CAN 发送状态异常 |
| bit6 | 64 | VESC CAN 发送状态异常 |

## 编译与烧录

Keil 工程：

```text
MDK-ARM/SteeringWheelDriver.uvprojx
```

工程只有一个构建目标 `SteeringWheelDriver`。正式和调试固件通过
[AppConfig.hpp](App/AppConfig.hpp) 顶部的 `WHEEL_BUILD_DEBUG` 切换：

- `WHEEL_BUILD_DEBUG=0`：正式主控链路；
- `WHEEL_BUILD_DEBUG=1`：只启动 CAN1，通过 Watch 中的
  `g_wheel_debug` 选择调试模式。

正式构建通过 `WHEEL_PRODUCTION_USE_RAMP` 选择是否保留位置斜坡；该宏只能
为 `0` 或 `1`。调参构建不受该宏影响，仍由 `g_wheel_debug.use_ramp`
逐次选择是否使用斜坡。

修改宏后重新编译并烧录同一个目标。不要在 Keil 的 Preprocessor Symbols
中重复定义这些宏。

测试和烧录步骤见 [调试模式说明](Docs/DebugMode.md)。板级测试不再使用
独立测试壳；CAN、TIM6、USART1 回调统一由 `main.c` 转发给 App。

## 主机端测试

```powershell
powershell -ExecutionPolicy Bypass -File .\Tests\App\host\run.ps1
powershell -ExecutionPolicy Bypass -File .\Tests\MasterCan\host\run.ps1
powershell -ExecutionPolicy Bypass -File .\Tests\AngleOpt\host\run.ps1
powershell -ExecutionPolicy Bypass -File .\Tests\SetpointRamp\host\run.ps1
powershell -ExecutionPolicy Bypass -File .\Tests\GM6020\host\run.ps1
powershell -ExecutionPolicy Bypass -File .\Tests\VESC\host\run.ps1
powershell -ExecutionPolicy Bypass -File .\Tests\WheelDebug\host\run.ps1
```

各模块的协议和主机测试见对应目录下的 README；实机调参统一按
[调试模式说明](Docs/DebugMode.md) 执行。

## 常见故障

- 主控链路灯不亮：检查 CAN2 接线、1 Mbps、120 Ω 和主控心跳。
- GM6020 灯不亮：检查 CAN1、GM6020 ID、供电和反馈帧。
- VESC 灯不亮：检查 VESC ID、CAN1、状态帧频率和 VESC 通讯超时设置。
- 整轮不使能：需要同时满足主控控制可用、GM6020 在线和 VESC 在线。
- 角度方向错误：先检查 GM6020 `angle_sign`，不要通过修改机械零位掩盖方向问题。
- 主控断联恢复后不动：这是安全行为，必须重新下发控制帧。
