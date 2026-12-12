# SteeringWheelDriver Agent Guide

## 1. 项目定位

本项目是 STM32F405RGT6 单舵轮分控固件。

- CAN2 接收主控的组控制帧和组心跳帧。
- CAN1 连接 GM6020 舵向电机和 VESC 轮向驱动。
- USART1 输出 13 列 FireWater CSV 遥测。
- 业务层为 C++17，CubeMX/HAL 层保持 C11。
- Keil MDK 是唯一目标机工程。

当前实现以根 `README.md`、各模块文档和 `Tests/` 为准。
`Docs/Design-v1.0.md`、`v2.0.md` 等历史设计文档只用于了解演进，
不能作为当前接口或行为依据。

## 2. 开始修改前

1. 先阅读根 `README.md`、相关模块文档和对应主机测试。
2. 执行 `git status`，不要覆盖或回退用户已有改动。
3. 一次聚焦一个模块，先确认职责边界再改代码。
4. 修改行为、接口、协议或配置归属时，同时更新测试和现行文档。
5. 不要直接把 `Tests/` 加入 Keil 工程。

推荐阅读顺序：

```text
README.md
AGENTS.md
App/ 与 Lib/ 中对应模块
Tests/<Module>/README.md
Tests/<Module>/host/test_*.cpp
```

## 3. 目录职责

```text
App/        业务状态机、正式/调试控制、遥测、LED、App 配置
Lib/        GM6020、VESC、MasterCan、PID、AngleOpt、SetpointRamp、BSP_CAN
Core/       CubeMX 外设初始化、中断入口和 HAL
Drivers/    STM32 HAL/CMSIS，避免无关修改
MDK-ARM/    Keil 正式工程和构建产物
Tests/      主机端测试和 HAL 桩，不进入固件
Docs/       当前调试说明和历史设计文档
```

未经明确要求，不修改 CubeMX 生成的 HAL 驱动。
`Core/` 中的用户代码应尽量只出现在 `USER CODE` 区域。

## 4. 构建开关

开关位于 `App/AppConfig.hpp`：

```text
WHEEL_BUILD_DEBUG=0        正式主控控制
WHEEL_BUILD_DEBUG=1        调试固件，只启动 CAN1
WHEEL_PRODUCTION_USE_RAMP  正式构建是否保留 GM6020 位置斜坡
```

约束：

- `WHEEL_BUILD_DEBUG` 只能是 `0` 或 `1`。
- `WHEEL_PRODUCTION_USE_RAMP` 只能是 `0` 或 `1`。
- 调试构建始终保留运行时斜坡开关行为。
- 不要在 Keil Preprocessor Symbols 中重复定义这些宏。
- App 主机测试必须覆盖两个宏的四种组合。

## 5. 配置归属

- 产品参数、设备 ID、机械参数、PID、斜坡和安全限幅放 `AppConfig.hpp`。
- 每个模块在 `init()` 中检查自己的 `Config`。
- 非法配置调用 `Error_Handler()`，不能依赖上层重复验证。
- 配置结构体放在对应类内并命名为 `Config`。
- LED、自检周期、串口周期、故障位和非正弦调试默认值由各自模块维护。
- 正式和调试模式共用一个 VESC ERPM 上限，不在上层重复 clamp。

## 6. 安全不变量

以下行为属于安全关键行为，修改前必须明确说明原因并补充测试。

### 主控链路

- 控制帧和心跳帧共用一个 `last_rx_ms` 和一个 `link_valid`。
- 500 ms 内收到任一有效本组帧即保持主控在线。
- CAN 回调只解码报文和置 `control_pending`，不执行角度选择或使能。
- 心跳恢复只能恢复链路，不能恢复旧控制目标。
- 主控恢复后必须收到新的控制帧才能重新使能。

### 控制周期

- TIM6 周期为 1 ms。
- 新控制帧到达时执行一次坐标映射和 `AngleOpt`。
- 斜坡和驱动 `controlStep()` 每 1 ms 执行。
- 不要在周期循环中反复执行 `AngleOpt` 或重设控制帧目标。

### 故障与失能

- 主控、GM6020、VESC 任一失效时整轮失能。
- 失能时 GM6020 和 VESC 都必须持续输出零。
- 故障状态下的控制帧被丢弃。
- 恢复要求：链路和执行器在线，并且收到新的有效控制帧。

### 调试模式

调试模式绕过主控链路授权，但不绕过执行器保护：

- 500 ms 自检
- GM6020/VESC 反馈超时
- 模式切换清除使能
- GM6020 速度和电压限幅
- VESC 最终 ERPM 下发限幅
- 失能零输出

调试模式编号：

```text
0  Disabled
1  GM position step
2  GM position sine
3  GM speed
4  VESC speed
```

## 7. 协议与外部接口

### 主控 CAN

- CAN2，经典 CAN，1 Mbps。
- 组控制帧：`0x100 + group`。
- 组心跳帧：`0x110 + group`。
- `group = (wheel_id + 1) / 2`。
- 控制帧 DLC 8，同组两个舵轮各占 4 字节。
- ERPM：大端 `int16`。
- 角度码：大端 `uint16`，合法范围 `0..8191`。
- 8192 个码值表示一圈，`4096 = 180°`。
- 修改协议时，必须同时说明主控端兼容要求。

### 本地 CAN

- CAN1，经典 CAN，1 Mbps。
- GM6020：ID 1 反馈 `0x205`，ID 1-4 控制帧 `0x1FF`。
- VESC：`SET_RPM=(3<<8)|67=0x343`，`STATUS=(9<<8)|67=0x943`。
- VESC 最终发送目标统一限制到 `±VescMaxErpm`，当前为 20000。

### UART

- USART1，115200，8N1。
- 目标周期 20 ms，即 50 Hz。
- 正式和调试固件使用相同的 13 列：

```text
0  时间，ms
1  故障标志
2  主控 ERPM
3  主控角度码
4  主控目标角×100
5  坐标映射后目标角×100
6  AngleOpt 最终舵向角×100
7  AngleOpt 最终 ERPM
8  GM6020 实际角×100
9  GM6020 转速
10 GM6020 目标电压 raw
11 VESC 实际 ERPM
12 波形源角×100
```

不要未经明确要求改变列数、顺序或缩放系数，外部 FireWater 接收端依赖该格式。

### LED

GPIOB，低电平点亮：

```text
PB4  正式：主控链路；调试：1 Hz 心跳
PB5  VESC 在线
PB6  整轮/所选执行器已使能
PB7  GM6020 在线
```

## 8. 代码约定

- 手写 C++ 文件使用 C++17，不使用异常、RTTI、堆分配和动态初始化。
- 模块不得包含无关的 App 层头文件；配置通过 `Config` 注入。
- 模块内部辅助函数放 `.cpp` 匿名命名空间，不暴露到头文件。
- 为 Keil Watch 保留的调参和诊断字段可以保持 public。
- 类配置结构体命名统一为 `Config`。
- 角度统一归一化到 `0..360°`；角差使用最短角误差。
- 数学限幅只保留一个职责明确的实现点，避免上下层重复。
- 不在业务代码中新增散落的魔法数；产品参数放 `AppConfig`，模块常量放模块自身。

## 9. 主机测试

测试目录：

```text
Tests/App
Tests/GM6020
Tests/VESC
Tests/MasterCan
Tests/WheelDebug
Tests/AngleOpt
Tests/SetpointRamp
```

运行示例：

```powershell
powershell -ExecutionPolicy Bypass -File .\Tests\App\host\run.ps1
powershell -ExecutionPolicy Bypass -File .\Tests\GM6020\host\run.ps1
powershell -ExecutionPolicy Bypass -File .\Tests\VESC\host\run.ps1
powershell -ExecutionPolicy Bypass -File .\Tests\MasterCan\host\run.ps1
powershell -ExecutionPolicy Bypass -File .\Tests\WheelDebug\host\run.ps1
powershell -ExecutionPolicy Bypass -File .\Tests\AngleOpt\host\run.ps1
powershell -ExecutionPolicy Bypass -File .\Tests\SetpointRamp\host\run.ps1
```

要求：

- `Tests/App/host/run.ps1` 覆盖正式/调试和斜坡宏的四种组合。
- 修改模块接口时同步更新测试桩和测试。
- 不在正式源码中加入大量 `#ifdef HOST_TEST` 分支。
- 测试代码只放在 `Tests/`，不加入 Keil 工程。
- 测试生成物应放在临时目录或忽略目录。

本机若出现 `as.exe` 缺少 `libwinpthread-1.dll`，这是主机 MinGW
工具链问题，不是固件代码问题。可在等价 `g++` 命令中加入：

```text
-B D:/mingw64/bin
```

## 10. Keil 构建

工程：

```text
MDK-ARM/SteeringWheelDriver.uvprojx
```

推荐用显式等待方式构建并读取日志：

```powershell
$log = Join-Path $env:TEMP 'steeringwheel_build.log'
$process = Start-Process `
    -FilePath 'D:\keil5\UV4\UV4.exe' `
    -ArgumentList @('-b', 'MDK-ARM\SteeringWheelDriver.uvprojx', '-j0', '-o', $log) `
    -Wait -PassThru -WindowStyle Hidden
Get-Content -LiteralPath $log | Select-String 'Error|Warning|Program Size'
exit $process.ExitCode
```

验收：

- `0 Error`
- `0 Warning`
- 正式和调试目标行为符合当前宏配置

Keil 可能自动改写 `uvoptx/uvprojx` 中的调试器或构建元数据。
提交前检查差异，不要混入无关工程元数据 churn。

## 11. 修改完成检查

- 对应主机测试通过。
- Keil 构建 `0 Error / 0 Warning`。
- `git diff --check` 通过。
- 没有覆盖用户已有改动。
- 没有把测试文件加入 Keil 工程。
- 遥测仍为约定的 13 列。
- 协议常量、调试模式编号、LED 语义和文档一致。
- 新增配置由正确模块负责检查。
- 安全路径仍满足“故障零输出、恢复需新控制帧”。
