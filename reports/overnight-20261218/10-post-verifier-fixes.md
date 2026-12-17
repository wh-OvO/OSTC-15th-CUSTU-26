# 10 独立验证发现后的修补记录（Lead，2026-12-18）

审查基线：`verifier-alt` 报告 `09-independent-verifier.md` 审的是 HEAD `0a227ab`（代码同 `773c34c`）。其发现按严重度处置如下。

## 1. 高：`ENABLE|YAW_LOCK` 零速帧可被当作纯 ENABLE 握手并驱动航向环——已修

- **问题**：`cmd_base_vel_is_pure_enable()` 原先只查三轴速度为 0、ENABLE 置位、无 SOFT_ESTOP，允许 `YAW_LOCK` 等位混入。STOP/上电/失速/CLEAR 后发零速 `ENABLE|YAW_LOCK`，会清除 `stop_latched` 进入 `ARMED_RUN`，并用旧 `0x103.target_yaw` 起航向环生成角速度目标、写真实 PWM（审查临时探针已复现连续 12 个 Control 拍非零，末拍约 ±11.29 rpm / ±6.35% PWM）。
- **修复**：`App/app_shared_state.c` 的 `cmd_base_vel_is_pure_enable()` 改为 **`ctrl_flags == PROTO_CTRL_ENABLE` 恰好相等**且三轴速度全 0；禁止夹带 `YAW_LOCK`、`PUSH_TORQUE_LIM`、未知位。`App/app_shared_state.h`、`App/README.md`、`docs/04` 相关文案同步为精确条件。
- **回归**：
  - T12 新增“STOP 后收到零速 `ENABLE|YAW_LOCK` 不得清除 `stop_latched`/不得进 ARMED_RUN/不得驱动；泵 20 ms 仍全轮 BRAKE；随后纯 ENABLE 握手才可武装”（新增 9 checks，T12 86→95）。
  - T10 的 PUSH 模式测试原先把 `ENABLE|PUSH_TORQUE_LIM` 当握手，现按新契约拆为“纯 ENABLE 握手批 → 后一批 ENABLE|PUSH 运动”；未改变协议/实际 PUSH 控力行为。
  - 修复前由 verifier-alt 临时探针实跑复现（`logs/verifier-alt.log` 第 [4] 段，`PROBE_EXIT=42`）；本修复后的全新功能回归实跑 WIT 13 组 **742/742**、SPI2 **768/768**；Control 525/525、protocol 32、mock loopback、tuning 17、stubs 全过，详见 `logs/verify-all-final/**`、`logs/lead-verify-all-final.log`。
- **提交**：`fix(safety): require exact-ENABLE zero-speed arming handshake`（代码/测试/文档一个提交，见 `git log`，紧随 `0a227ab`）。

## 2. 中：CAN HAL `State=ERROR` 二次恢复缺失 / Safety 恢复位置——记录，未在本轮扩大修改

- `bsp_can1_recover_bus_off()` 正常 `LISTENING/READY` 路径正确（报告 09 §3.2 复核）。若 `HAL_CAN_Start/Stop` 超时置 `State=HAL_CAN_STATE_ERROR`（`stm32f4xx_hal_can.c:1061/1110`），当前下一次重试会早退并永久失败；且 `app_task_safety_step()` 在 FSM/制动兜底前调用恢复，最坏 10–20 ms 自旋推迟安全刹车。
- 本轮**未改**：涉及真实 HAL 重新初始化/滤波器重配/中断清理与 Safety 时序重排，需上板注入验证；已在 `09-independent-verifier.md` §1/§3.2 详细给修法。列为醒来后优先的 CAN 可靠性任务，不与 YAW 握手热修混提交。

## 3. 低：`docs/04` 残留旧“20%/自动恢复/非锁存”验收与排障文字——已清

- 已更新 `docs/04-装车联调与验收手册.md`：
  - 轻阻轮验收表：“□自动回2 / ___%”改为“保持 state3 锁存 / 四轮 BRAKE+ENABLE=0”；
  - Stage 2 放行项从“自动恢复”改为“保持锁存 + 主动 brake + 旧指令不复动 + CLEAR+握手恢复”；
  - Stage 6 顶墙堵转、故障排查段、安全/恢复与电流/堵转/保护规格速查表（重复表）统一为新锁存主动制动语义与精确 ENABLE-only 握手；
  - §2.5/§6.1 的纯 ENABLE 握手也补“不得夹 YAW_LOCK/PUSH_TORQUE_LIM”。

## 4. 其余验证结论（未改）

- uint32 `rx_batch_id` 回绕只造成至多一个批次失败关闭；当前 `STALL_PROTECT && mask==0 → ARMED_RUN` 防御分支不可达但方向不保守，作为未来清理项。
- `ARMED_RUN` 零目标仍 COAST（`set_duty(0)`）；普通 STOP 后仍允许纯 ENABLE 握手 + 后批运动；`APP_ENABLE_UART1_BACKUP=ON`；均为 `04-safety-hardening.md` 已披露待用户确认，不冒充已解决。
- 仍未上板、未烧录、未带载、未标定；所有阈值仍台架初值。
