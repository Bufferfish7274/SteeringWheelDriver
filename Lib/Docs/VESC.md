# VESC

## 目标

通过扩展 CAN 帧向 VESC 发送 ERPM 指令，并解码 VESC 状态反馈。
VESC 内部已经完成速度闭环，分控板只负责给出目标。

## 协议
VESC 的CAN通信ID是状态码+控制器ID的形式。状态码位于高21位，控制器ID为低8位。本项目控制帧使用模式3下发，状态帧按照模式9下发。关于通信协议，详情参考[Github官方文档](https://github.com/vedderb/bldc/blob/master/documentation/comm_can.md)

```text
ExtId = (CAN_PACKET_SET_RPM << 8) | controller_id
      = (3 << 8) | controller_id
```

当前 `controller_id=67`，因此控制 ID 为 `0x343`。

- 扩展数据帧；
- DLC 8；
- `Data[0..3]`：大端 `int32 ERPM`；
- `Data[4..7]`：0。

### 状态帧

```text
ExtId = (CAN_PACKET_STATUS << 8) | controller_id
      = (9 << 8) | controller_id
```

当前状态 ID 为 `0x943`。

| 字节 | 内容 | 换算 |
|---|---|---|
| `Data[0..3]` | 实际 ERPM | 大端 `int32` |
| `Data[4..5]` | 电流 | 大端 `int16 / 10 A` |
| `Data[6..7]` | 占空比 | 大端 `int16 / 1000` |

## 运行状态

`Vesc::controlStep()` 应每 1 ms 调用：

- 状态帧超过配置的 `online_timeout_ms` 未更新：标记离线；
- 离线或失能：发送 0 ERPM；
- 在线且使能：发送当前 `target_erpm`。

`Vesc::enable()` 从 0 目标开始；`Vesc::disable()` 立即发送 0 ERPM。
控制器 ID、在线超时和 ERPM 绝对上限由 `Vesc::Config` 在初始化时一次注入。
`Vesc::sendErpm()` 在最终编码前统一执行 `±max_erpm` 限幅。

## 发送诊断

驱动只保存最近一次 HAL 发送状态，用于故障标志。发送 ID、ERPM、负载和
成功/忙/错误计数已删除；该状态不代表 VESC 已经执行或应答。

## 单位

控制单位是电气转速 ERPM，不是机械 RPM。机械转速换算需要电机极对数，
本驱动不承担该换算。

## 测试
主机测试可在项目根目录运行
```powershell
powershell -ExecutionPolicy Bypass -File .\Tests\VESC\host\run.ps1
```

板级配置和测试说明见 `Tests/VESC/README.md`。
