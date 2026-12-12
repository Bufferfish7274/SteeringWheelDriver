# 舵轮分控板驱动主机端测试

## 测试目标

主机测试验证模块算法、协议解码、App 集成、正式/调试构建切换和串口格式，
不替代真实 CAN、电机、功率桥和机械台架验收。


## 工具链

- 目标机构建：Arm Compiler 6.22；
- C 语言：GNU11；
- C++ 语言：C++17；
- 主机编译器：`g++ -std=c++17`；
- 主机告警：`-Wall -Wextra -Werror`；
- 主机禁用异常和 RTTI：`-fno-exceptions -fno-rtti`。

## 主机测试矩阵

| 目录 | 主要覆盖 |
| --- | --- |
| `Tests/App` | 正式/调试和斜坡宏组合、CAN1/CAN2、整轮安全、13 列遥测、恢复 |
| `Tests/GM6020` | 角度换算、Pid、位置/速度控制模式、CAN 打包、配置校验 |
| `Tests/VESC` | 状态解码、ERPM 下发限幅、在线超时和非法配置 |
| `Tests/MasterCan` | 控制/心跳解析、持久目标、链路超时和时间回绕 |
| `Tests/WheelDebug` | Watch 模式、阶跃/正弦、AngleOpt 和共享斜坡 |
| `Tests/AngleOpt` | 最近物理等价方向和最大 90° 选择位移 |
| `Tests/SetpointRamp` | 速度/加速度限制、跨零路径和目标切换 |

## 运行全部主机测试

```powershell
powershell -ExecutionPolicy Bypass -File .\Tests\App\host\run.ps1
powershell -ExecutionPolicy Bypass -File .\Tests\GM6020\host\run.ps1
powershell -ExecutionPolicy Bypass -File .\Tests\VESC\host\run.ps1
powershell -ExecutionPolicy Bypass -File .\Tests\MasterCan\host\run.ps1
powershell -ExecutionPolicy Bypass -File .\Tests\WheelDebug\host\run.ps1
powershell -ExecutionPolicy Bypass -File .\Tests\AngleOpt\host\run.ps1
powershell -ExecutionPolicy Bypass -File .\Tests\SetpointRamp\host\run.ps1
```

`Tests/App/host/run.ps1` 会覆盖
`WHEEL_BUILD_DEBUG=0/1` 与 `WHEEL_PRODUCTION_USE_RAMP=0/1` 的四种组合。

## 目标机验收

使用：

```powershell
D:\keil5\UV4\UV4.exe -b MDK-ARM\SteeringWheelDriver.uvprojx -j0 -o build.log
```

验收条件：

- 0 Error、0 Warning；
- C/C++ 文件分别使用 GNU11/C++17；
- `g_app` 和 `g_wheel_debug` 位于 `.bss`；
- 正式版使用 `0x101`/`0x102` 组控制、`0x111`/`0x112` 组心跳、
  DLC 8 和每轮 4 字节槽位；
- 正式版和调试版统一输出 13 列遥测；
- 无堆分配和非必要动态初始化；
- RAM 总量不超过 2.0 AC5 基线的合理范围。

## 台架测试

完整调零、方向检查、GM6020 调参、VESC 测试和正式联调步骤见
[调试模式](../Docs/DebugMode.md)。3.0 架构和测试边界见
[3.0 设计说明](../Docs/Design-v3.0.md)。

## 最近验证记录

验证日期：2026-12-12。

| 项目 | 结果 |
| --- | --- |
| 7 组主机测试 | 各模块脚本可独立运行；App 脚本覆盖四种宏组合 |
| 当前默认构建 | 0 Error，0 Warning；Code 17344，RO 620，RW 12，ZI 2508 |
| Watch 对象 | `g_app` 和 `g_wheel_debug` 位于 `.bss` |
| 2.0 AC5 参照 | RO 21536 bytes，RAM 2832 bytes |
