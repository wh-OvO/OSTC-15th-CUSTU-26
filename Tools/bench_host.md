# 台架 PC 指令编排器（仅离线）

`bench_host.py` 是把“PC 端应该先发什么、后发什么”单独写清楚的原创轻量原型。它复用现有协议库的打包与 UART 解析做往返核对，**不打开任何端口、不发送字节、不写固件、不修改下级状态**。真实台架仍未因此推进到上电或点动。

## 为什么单独写

下位机当前要求：STOP、软急停、CLEAR、失速等之后，新的**纯 ENABLE 零速帧**先在更早一个 `Task_Comm_Rx` 接收批次武装到零目标；运动帧须在更后一批到达。下位机一次接收排空里的全部帧属于同一批。主机侧若连续写多条命令，它们可能在同一排空里被读走。

仓库原有 `mock_host_tester.py` 的串口交互默认 `ENABLE|YAW_LOCK`，其离线虚拟从站还是简化模型。本模块不修改旧工具，只提供一个顺序约束明确、可单测的主机侧参考。真正接入串口时还需要独立的发送节拍、反馈确认和现场试验。

## 状态与动作

```text
SAFE --arm_zero()--> ARMED --motion()--> ARMED
  ^                     | stop()/note_lower_fault()/soft_estop()
  |                     v
  +--clear_fault()-- NEEDS_CLEAR <-- stop() -- SOFT_LOCKED
```

- `arm_zero()`：仅一帧 `0x101`，三轴速度 0，`ctrl_flags == 0x01`；不加航向锁、推棋限矩或软急停位。
- `motion(...)`：只能在 `arm_zero()` 之后的另一次调用中生成；默认仅 `ENABLE`，可显式带 `YAW_LOCK`/`PUSH_TORQUE_LIM`，不可夹 `SOFT_ESTOP`。每次调用都是后一批；在真实发送端，调用之间至少按 `batch_gap_ms` 隔开，默认主机侧保守值 50 ms，不是下位机实测保证。
- `stop()`：规范停令，三轴 0、`ctrl_flags == 0`。
- `soft_estop()`：仅 `SOFT_ESTOP` 位、三轴 0。之后 `arm_zero()` 会被编排器拒绝；必须先由后续批 `stop()` 撤源、`clear_fault()` 清除，再重新握手。
- `clear_fault()`：独立一帧 `0x103`，只表示发送顺序。真实条件是否消失、下位机是否心跳新鲜、是否已接受，仍由操作者与反馈确认。
- `heartbeat()` 与 `set_limits(...)`：生成相应帧，不用于代替反馈；增益不在这些协议帧内，仍要改宏、构建、烧录。

编排器只保存“PC 已经要求了什么”的期望。下位机真实状态可能因上电、超时、失速、心跳、接线或通信丢失而不同；正式主机接上后必须根据真实 `0x204` 等反馈处理，不能仅凭本机 `phase` 判断车已停稳或已解除故障。

## 本机自测

```powershell
python Tools/bench_host.py --demo
python -m unittest discover -s Tools/tests -p "test_bench_host.py" -v
```

测试验证编码/解析往返、纯握手标志、批次编号、先握手后运动、停止/软急停后拒动、清除后的重新握手及序号回绕。它们是主机侧协议与顺序测试，不是实板、RTOS 批次时序、电机或安全验收。
