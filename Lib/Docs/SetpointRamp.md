# SetpointRamp

## 目标

把阶跃目标角转换为满足速度上限和加速度上限的连续移动目标，
用于减小 GM6020 位置环的启动冲击。

本模块输出参考角，不直接控制电机，也不替代 PID。

## 状态

```text
desired_angle_deg  最终目标角
output_angle_deg   当前送给位置环的移动目标角
velocity_deg_s     当前参考角速度
max_speed_deg_s    速度上限
max_accel_deg_s2   加速度上限
```

## 单周期算法

1. 计算当前输出到最终目标的最短角误差；
2. 计算制动速度包络 `sqrt(2*A*|error|)`；
3. 用最大速度限制包络；
4. 让当前参考速度按 `A*dt` 接近目标速度；
5. 按 `velocity*dt` 推进输出角。

因此输出同时满足速度和加速度限制，并能在目标附近主动减速。

## 轨迹形状

- 小角度、达不到速度上限：三角形轨迹；
- 大角度：加速、匀速、减速的梯形轨迹；
- 到达角度和速度阈值后直接吸附到最终目标，避免浮点残差。

## 参数来源

斜坡模块不提供产品默认参数。`AppConfig.h` 定义当前最大角速度和最大
角加速度，`WheelApp.cpp` 将它们组装为 `SetpointRamp::Config` 后传入
`SetpointRamp::init()`。正式控制和调试位置模式共用同一个斜坡对象。
最大角速度和最大角加速度必须为有限正数，否则初始化进入
`Error_Handler()`。

## API 生命周期

- `Init`：使用显式配置初始化参数和起点；
- `Reset`：把目标和输出同步到当前实际角，适合首次使能或故障恢复；
- `SetDesired`：接收新目标，不重置当前速度；
- `Update`：按固定 `dt` 推进一次；
- `GetOutput/GetVelocity`：供控制与遥测读取。

正式应用调用 `Update(..., APP_CONTROL_DT_S)`，该周期必须与 TIM6
1 kHz 一致。

## 测试

```powershell
powershell -ExecutionPolicy Bypass -File .\Tests\SetpointRamp\host\run.ps1
```

测试覆盖边界角、速度上限、加速度上限、跨 0°、重置和非法配置拒绝。
