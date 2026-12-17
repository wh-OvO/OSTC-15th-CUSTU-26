# 09 独立验证 / 对抗审查报告（verifier-alt）

- 日期：2026-12-18（Asia/Shanghai）
- 审查对象：分支 `work/overnight-20261218`，基线 `f5cd0da`，审查时 HEAD `0a227ab`（`0a227abebe867ef6472b835008c6da6aabe09666`）
- 审计方式：未参与此前实现；只读审查 + 独立实跑 + `%TEMP%` 最小对抗探针。未修改业务代码/测试/配置，未做任何 git 写操作，未安装依赖，未派子代理；临时目录已清理。
- 说明：审查期间 HEAD 由 `45343d8` 前进到 `3826b4c` 再到 `0a227ab`。已核对 `git diff --stat 6a4534b..HEAD -- App Control BSP f407vet6 Protocol` 为空，`3826b4c..0a227ab` 只新增 Lead 证据日志；故代码状态与 `773c34c` 后完全一致。原始命令输出见 `logs/verifier-alt.log`。
- 后续状态（截至停笔）：向 Lead 回报发现 1 后，Lead 已表示将把 `cmd_base_vel_is_pure_enable` 收紧为仅 `ctrl_flags == PROTO_CTRL_ENABLE` 并补回归。该修复由 Lead 实施，**本审查未等待、未重跑、未验证该新代码**；本报告全部结论、测试数字与建议对应上述已审 HEAD `0a227ab`。

---

## 1. 摘要（按严重度）

| 级别 | 结论 | 位置 | 处置建议 |
|---|---|---|---|
| **高 / 需修（安全契约绕过，主机已复现）** | `app_shared_apply_cmd_base_vel()` 的“纯 ENABLE / 零目标”判据只看三轴速度为 0、ENABLE=1、无 SOFT_ESTOP，**允许 YAW_LOCK 等其余位随握手进入**。带 `ENABLE|YAW_LOCK` 的零速度帧会被当作握手接受并清除 `stop_latched`，下一 Control 拍起航向环用旧 `0x103.target_yaw` 生成角速度目标并实际写 PWM。**不需要任何后续“运动帧”**，与 `STOP` 后“只武装到零目标、运动帧须更后一批”的契约矛盾。已在临时全栈探针中实跑复现：12 个连续 Control 拍 PWM 非零，末拍四轮目标约 −11.29/+11.29 rpm，PWM −6.352%/+6.352%。 | `App/app_shared_state.c:60-65,153-167`；`App/app_tasks.c:349-362,368,456`；`Control/pid/cascade_chassis_ctrl.c:281,308-314,443-444` | **不必整体回滚 `773c34c`**（跨批锁存/失速主动制动本身有效），但需在签收前做小补丁：握手判据收紧为 `ctrl_flags == PROTO_CTRL_ENABLE`（至少排除 `PROTO_CTRL_YAW_LOCK`），并加“STOP 后 0x103 目标航向≠当前航向，再发 `ENABLE|YAW_LOCK` 零速度帧”回归断言。 |
| **中 / 建议修（源级确认，未上板复现）** | CAN Bus-Off 恢复仍可能在**一次 HAL 调用超时后永久卡死**：`HAL_CAN_Stop/Start` 超时会把 `hcan->State` 置为 `HAL_CAN_STATE_ERROR`；BSP 重试函数只接受 `LISTENING` 或 `READY`，其余状态直接 `HAL_ERROR`，没有 `HAL_CAN_Init()`/状态回收路径，此后 100 ms 重试永远失败，直到复位。另：恢复调用位于 Safety 任务 FSM/刹车之前，最坏可占住最高优先级 Safety 约 10–20 ms（Start 超时 10 ms，Stop 理论再 10 ms），期间低优先级 Control 无法运行、本次 FSM 刹车被推迟。 | `BSP/comm_hal/bsp_can1.c:317-347`；`App/app_tasks.c:168-201,203-207`；HAL `f407vet6/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_can.c:237,1040,1061,1092,1110` | `007fe8b` 方向正确、正常路径（总线能恢复到 10 ms 内）较基线是修复；建议：`State==ERROR` 时走 `HAL_CAN_Init()`（复用既有 `MspInit` 配置）或受控重建；把恢复放到 FSM 步与刹车兜底之后；新增“Start 超时→State=ERROR→总线恢复→仍可重试成功”的假 HAL 用例。 |
| **低 / 文档残留矛盾** | `docs/04` 只改了 §2.5 引言/步骤与 §6.1 第 2 条，**验收勾选表与故障排查表仍写旧语义**：“自动回2”“20%限幅观察”“20%限流是否正常”“STALL_ANY动态非锁存”。这些与新锁存主动制动/需 CLEAR 直接冲突，现场会按旧表误验收。 | `docs/04-装车联调与验收手册.md:268,272,277,643,740,758,760`（对照已改的 263-268、635） | 逐条改为“保持 BRAKE/不回自动/仅 CLEAR+握手恢复”；将 `20%` 观察列表头改为“锁存保持/四轮 BRAKE/ENABLE 清零”。 |
| **低 / 理论，不构成安全绕过** | `uint32_t rx_batch_id` 回绕为 ABA 等值：连续运行至回绕时，`rx_batch_id == arm_batch_id` 会让至多一个批次的运动帧被拒；`== stop_batch_id` / `== soft_estop_batch_id` 会让至多一个批次的握手/撤源被拒。全部**失败关闭**，不产生误放行。按 200 批/s 约 287.7 天才回绕。 | `App/app_shared_state.c:67-72,153-173` | 可不改；若要严格，可用有符号批次年龄 `(int32_t)(rx-arm) > 0` 或在握手/停令时重置相对代号。 |
| **低 / 理论，当前 API 不可达** | FSM 防御分支 `new_state==STALL_PROTECT && s_stall_mask==0` 时回退到 `ARMED_RUN`。方向不保守：若未来有路径使 `s_stall_fault=1` 而 mask 丢位，会从故障直接允许驱动。当前 `app_shared_latch_stall()` 对 0 mask 直接返回、非零 mask 仅保留 `PROTO_STALL_ALL` 位，`s_stall_fault` 只在同拍 OR 入非零 mask 后置位，故**现状不可达，不是实 bug**。 | `App/app_safety_fsm.c:256-261,314-317,352-356` | 顺手改为 `SAFE_IDLE` 或维持锁存到 CLEAR，避免未来回归。 |
| **设计待确认（非缺陷，已披露）** | `ARMED_RUN` 零目标仍走 `set_duty(0)` → COAST，不是 BRAKE；普通 STOP 后仍允许“后续批纯 ENABLE 握手 + 更后批运动”再武装，无需 CLEAR；`STALL_PROTECT` 实际进入前有一个 Control 拍（最坏约 5 ms 任务相位 + 下一 Safety 10 ms 拍）的延迟；`APP_ENABLE_UART1_BACKUP` 仍为 ON。 | 报告 04 §8–§9；`cmake/user_app.cmake:29`；`build/arm-cubemx-debug/CMakeCache.txt` | 均已被 `04-safety-hardening.md` 明确列为待用户确认/未做项，**未发现隐瞒**；上车前需书面决策。 |

**总体判断：** 主路径的跨批锁存、失速主动制动、CAN 正常恢复、故障入口刹车、零上限遥测均有真实改进且测试充分；但“纯 ENABLE 握手 = 零目标武装”存在一个**已复现的安全逻辑缺口（YAW_LOCK 混入握手即可在握手批次内产生转向驱动）**，属于需修项，不能把 `773c34c` 当作“零目标握手已闭环”。没有发现需要整体回滚的提交。

---

## 2. 发现 1（高）：YAW_LOCK 随“纯 ENABLE 握手”带入即可驱动

### 2.1 根因链（四段代码闭合）

1. `App/app_shared_state.c:60-65`：`cmd_base_vel_is_pure_enable()` 仅要求 `vx==vy==wz==0`、`ENABLE` 置位、`SOFT_ESTOP` 为 0，**对其余 `ctrl_flags` 位不做限制**。
2. `App/app_shared_state.c:153-167`：处于 `stop_latched` 时，上述帧只要来自严格后续批，即被接受：存下原始 `ctrl_flags`、刷新 `last_cmd_vel_ms`、清 `stop_latched`、记 `arm_batch_id`。随后同批的普通运动帧因 `rx_batch_id==arm_batch_id` 被拒（`171-174`），看起来“只武装到零目标”。
3. 但 `App/app_tasks.c:349-362` 把三轴速度（此时全 0）之外，还直接把 `host.cmd_base_vel.ctrl_flags`（含 YAW_LOCK）和 `host.yaw_param.target_yaw_mrad` 送入控制器；FSM 的 `enable_req`（`app_safety_fsm.c:134-137`）也只看 `ENABLE` 位，于是同拍/下一拍即 `ARMED_RUN`。
4. `Control/pid/cascade_chassis_ctrl.c:281,308-314`：`YAW_LOCK` 置位时 `target_yaw_rate = pid_step_angle(heading_pid, target_yaw, meas_yaw)`，**覆盖**了零前馈 `wz_cmd=0`；默认航向环 `KP=4.0`、输出限幅 `6.0 rad/s`（`Control/control_config.h:80,83`），产生非零轮目标 → 速度 PI 输出 → `App/app_tasks.c:456` 写真实占空比。无需任何后续运动帧。

### 2.2 最小复现序列（临时全栈探针，真实 App/Control/BSP/Protocol + `hal_fake.c`，主机单线程）

前置：正常上电 `12000 mV`、Safety 步进至 `SAFE_IDLE`；`0x103(target_yaw=1570 mrad, max_pwm=100, accel=0, cmd_flags=0)`；`0x101(vx=vy=wz=0, flags=ENABLE, seq=2)` 普通握手进入 `ARMED_RUN`。

1. 批 N：`0x101(0,0,0, flags=0)` 普通 STOP → `stop_latched=1`，`SAFE_IDLE`，四轮目标/PWM=0。
2. 批 N+1：`0x101(vx=0, vy=0, wz=0, flags=ENABLE|YAW_LOCK = 0x03, seq=4)`，调用 `app_task_comm_rx_step`、`app_task_safety_step`。
3. 观测：同一 Safety 拍后 `fsm_state=2(ARMED_RUN)`、`stop_latched=0`、`cmd.ctrl_flags=0x03`、三轴速度仍全 0；**未再发送任何 0x101/运动帧**。
4. 继续仅调用 `app_task_control_step`（t=15…70 ms，每拍 5 ms，探针用 `motion.rpm_target` 作被控轮速回灌）：**连续 12 拍非零 PWM**。t=15 ms 首拍 `rpm_target[FL]=-1.88 rpm, pwm_out=-0.866%`；末拍四轮 `rpm_target=-11.294/+11.294/-11.294/+11.294 rpm`、`pwm_out=-6.352/+6.352/-6.352/+6.352 %`、`pwm_duty=∓0.0635`、`control_active=1`、`stall_mask=0`、`stall_latched=0`。
5. 探针退出码 42（约定表示“握手后零运动帧却出现 PWM”成立）。输出全文见 `logs/verifier-alt.log` 第 [4] 段。

### 2.3 影响与边界

- 属**安全契约绕过**：`04-safety-hardening.md:11,90` 与 `docs/04:263,268` 均写“握手只武装到零目标/之后运动帧才恢复驱动”；实际该握手帧自身即可驱动。最现实触发是比赛/调试中已有非零 `target_yaw`，操作者发“速度为 0 但保留 YAW_LOCK 的使能帧”试图安全使能或 STOP 后复位，车会原地转向目标航向；并非任意平移/高速失控（仅航向环输出，受航向限幅与速度环斜坡/PWM 上限约束），也需 `YAW_LOCK` 位与目标航向偏差非零。
- 触发面包括上电、普通 STOP、软急停/CLEAR、超时、失速/CLEAR 后的首次握手（都是同一个 `cmd_base_vel_is_pure_enable` 入口），非单一状态。
- 修复建议（本次审查未改代码）：在 `cmd_base_vel_is_pure_enable()` 中要求 `ctrl_flags == (uint8_t)PROTO_CTRL_ENABLE`（若未来想允许无害位，也应显式白名单并排除任何会生成目标的位）；或握手接受时 `host_store_zeroed_cmd_locked(cmd, PROTO_CTRL_ENABLE)`，并在 Control 侧对“刚武装零目标批”强制 `yaw_lock=0`。补两条回归：STOP 后 `ENABLE|YAW_LOCK` 零速度帧必须仍 `stop_latched=1/SAFE_IDLE/制动`；普通纯 ENABLE 握手后更后一批才允许 `ENABLE|YAW_LOCK` 正常定向。

---

## 3. 其余重点项的独立核对结论

### 3.1 跨批锁存 / 软急停 / CLEAR / 抢占（除发现 1 外，未发现真 bug）

- `stop_latched=0` 的唯一代码写点在 `app_shared_state.c:162`，受“纯 ENABLE + 严格后续批”约束；上电默认 1（`:45`）；STOP/超时/CLEAR/失速全部经 `host_disarm_locked()`（`:84-90`）置锁存并 `brake_gen++`。未发现第二条解除路径或同批 `[STOP/握手 → 运动]` 被接受（`arm_batch_id` 检查 `:171-174`）。
- 软急停：`SOFT_ESTOP` 分支（`:114-127`）先于一切覆盖写；源锁存只能被严格后续批的规范停令（三速 0 且 `ctrl_flags==0`，`:54-57,129-140`）撤销；同批规范停令不能撤；`app_shared_ack_soft_estop_pending()` 只清证据位（`:287-296`），FSM 在置位/锁存 ESTOP 之后才 ack（`app_safety_fsm.c:178-206,232-254`）。`soft_estop_pending` 在 Safety 尚未运行就收到后续批撤源时仍保留，Safety 首次运行会锁存 ESTOP，不存在静默丢故障。
- CLEAR：仅接受 `hb_fresh && !hw_estop && !soft_estop`（`app_safety_fsm.c:293-295`）；接受后清失速本地态/宿主位并 `force_disable_control()`（`:314-329`，该函数 `app_shared_state.c:364-375` 清三轴、flags=0、置 stop_latched、bump gen）。同帧/同批后再来纯 ENABLE 不会被当作新的跨批握手。`last_fault_bits` 含 `STALL_ANY`（`:296-297,319`）。小瑕疵：`clear_fault_pending` 在 `BOOT_CHECK` 分支前即被取出消费（`:125`），BOOT 中的 CLEAR 不计 `clear_rejected_count`；不影响安全。
- Task_Control 相位抢占：入口（`app_tasks.c:308-344`）与末端提交（`:421-472`）均在短临界区外计算、临界区内重读 host/safety；`host_now.brake_gen != gen0`、host 锁存、FSM 非 `ARMED_RUN`、ENABLE/SOFT 任一不满足即不写 duty 并 `bsp_motor_brake_all()` + `control_publish_inactive()` 复位。静态推演了“入口读 ARMED 后被 Safety 以欠压/CAN/失速切走（host 字段未变）”“Comm_Rx 在计算中处理 STOP/SOFT”“Safety 在批中途超时→读当前 rx_batch_id 为停批→同批握手被拒”等交错，均失败关闭。`taskENTER_CRITICAL`/`bsp_enter_critical` 均支持嵌套（后者保存/恢复 PRIMASK），Critical 内再调 `app_shared_get_*`/`bsp_motor_set_duty` 不自锁。上述为源码/主机单线程推演，未在真实 FreeRTOS 上测量抢占时序。
- 失速：`cascade_chassis_ctrl.c:431-441` 确认即 `stall_mask=mask`、`stall_latched=1`、清目标/积分/PWM/斜坡/外环。App `app_tasks.c:402-416` 用非零 mask 调 `app_shared_latch_stall()`（`app_shared_state.c:298-316`：OR 入锁存、清速度与 ENABLE、bump gen、置 stop_latched）并四轮 `bsp_motor_brake_all()`，本拍不写 duty；下一拍因 host 锁存/stop 走 inactive，`chassis_ctrl_reset()` 清控制器本地锁存但宿主位保持（host mask 非零），`g_motion.stall_mask/stall_latched` 继续可见。CLEAR 后宿主 mask 清 0，Control 下一次进入先 `chassis_ctrl_reset`（`app_tasks.c:311-317`）再因 stop_latched 保持制动，直至新握手。未发现轮速恢复自动复动或 `stall_latched` 被提前清除的路径。
- `max_pwm<=0`：`cascade_chassis_ctrl.c:390-394` 调 `chassis_clear_drive_state()`（`:140-167`）清外环 PID、斜坡、速度/电流 PI、堵转检测器、四轮目标/PWM/三轴 eff；因每拍都清检测器，长时零上限不累计误报；不清 `stall_latched`（已锁存者前面 `:263-268` 已早退），符合 README。零上限与失速锁存交互未发现漏洞。

### 3.2 CAN Bus-Off / 滤波器与 HAL 源码对照

- **滤波器（`007fe8b` 修复正确）**：HAL `HAL_CAN_ConfigFilter()` 对 32-bit 模式写 `FR1 = (IdHigh<<16)|IdLow`、`FR2 = (MaskHigh<<16)|MaskLow`。新值得到 `ID=0x2000_0000`（STID=0x100）、`MASK=0xFE00_0006`（STID 掩码 0x7F0、IDE/RTR 各 1 位、EXID 无关），与参考手册 32-bit 过滤器布局一致。旧值把 `0x6` 放在高半字（OR 到 EXID 位），IDE/RTR 反而未掩码，属真实位域错误；BSP 软件 `rx.IDE/RTR` 复核只能兜底、会放大接收中断。新代码正确。
- **恢复顺序（正常路径正确）**：HAL 源码确认 `HAL_CAN_ResetError()` 只在 READY/LISTENING 时清 `ErrorCode`；`HAL_CAN_Start()` 只接受 READY（`can.c:1040`），非 READY 直接返回 `HAL_ERROR|NOT_READY`；`HAL_CAN_Stop()` 只接受 LISTENING（`:1092`），写 INRQ 等 INAK、回 READY。因此“Stop→ResetError→Start→ActivateNotification”是必要且正确的正常恢复链，且把阻塞调用移出 PRIMASK 避免了基线中“关中断后 HAL 超时依赖 HAL_GetTick 前进”的卡死风险；`CAN_TIMEOUT_VALUE=10`（`:237`），1 Mbps 下 128×11 位 ≈1.41 ms，正常可完成。
- **残留缺陷（中）**：`can.c:1061`（Start 超时）与 `:1110`（Stop 超时）会把 `State` 置 ERROR；总线持续受扰/断线/无 ACK 时 Start 很容易超过 10 ms。`bsp_can1.c:317-321` 对既非 LISTENING 也非 READY 的状态直接 `hal=HAL_ERROR`，`:347` 只返回错误，没有恢复 State 的路径 → 后续所有重试早退失败。`HAL_CAN_Init()` 可从 ERROR 重新初始化（建议二次恢复）；假 HAL 的 T11 未覆盖超时/ERROR 路径。
- **Safety 阻塞（中低）**：`app_task_safety_step()` 在 `app_safety_fsm_step()` 与制动兜底（`app_tasks.c:201,203-207`）**之前**调用 `bsp_can1_recover_bus_off()`（`:183`）。Safety 为最高优先级 5，HAL_CAN_Start 的 10 ms 超时自旋期间不阻塞其他任务（它忙等而非让出），Control(4) 无法运行，本次 Safety 也不能先走 FSM/刹车。首次 Bus-Off 往往发生在带载行驶时，最坏把主动刹车推迟约 10–20 ms。建议把恢复移到 FSM 与硬兜底之后。
- **Safety 状态更新（补充）**：CAN 事件仅由 `app_task_safety_step` 缓存 `g_saf_can_events` 并与黑板 `health.can_busoff_events` 比较后置 CAN_ERR；该 health 10 ms 更新一次；ISR 仅置 `g_can_stats.bus_off_latched`。不是新的回归，但 CAN 故障响应仍为任务级（≥10 ms + Control 相位），报告 04 未声称 ISR 直刹，表述一致。

### 3.3 CPU 故障入口刹车（`8708ca5`）

- 对**本次独立干净构建**的 ELF 反汇编：`HardFault_Handler(0x08000c86)`、`MemManage_Handler(0x08000c8e)`、`BusFault_Handler(0x08000c96)`、`UsageFault_Handler(0x08000c9e)` 均 `push {r3,lr}; bl bsp_motor_brake_all; b.n .`，符号真实链接。`bsp_motor_brake()` 用整数路径写两通道 `CCR=full_ccr`（AT8236 IN1=IN2=1 BRAKE），不依赖 float/HAL tick/动态内存；临界区保存/恢复 PRIMASK。未见与 `773c34c` 冲突。
- 边界：若在 `bsp_motor_init()` 完成前故障，`g_motor[].initialized=0`，调用为 no-op（此时 PWM 通道尚未由 BSP 启动，CCR 复位值 0）；若故障源于严重栈破坏/总线锁死，刹车调用自身仍可能失败。这是故障末端保护的固有限制，不列为缺陷。

### 3.4 文档 / 报告声明核对

- **过度声明 1（P1）**：`04-safety-hardening.md:11,90` 的“握手只武装到零目标”“纯 ENABLE 握手后零目标/运动帧须后批”在语义上不完整，受发现 1 影响；`docs/04` 同段 `:263,268` 同样。其余范围均正确写为主机替身/编译证据、未上板。
- **残留错误 2（P2）**：`docs/04` 旧 `20%限流/自动回2/非锁存/非刹车` 残留（见摘要表行号）。`04` 报告只声称改了 §2.5/§6.1 的失速段，字面上没说“全文件无旧语义”，但交付给操作者的验收表/排障表仍会误导，应清理。
- **`docs/05` errata**：`3826b4c` 后顶部修订块第 2、3、5 条已从“仅指出旧问题”改为“早期基线…夜间 773c34c 已补…”并保留完整 V1+/实车限制，与主体旧文有明确“冲突时以本块为准”的优先级；不再构成过时结论。正文仍保留旧“已修复并验证/20%”历史推导，属显式存档，可接受。
- **数字核对**：报告 04 的 `checks=525`、WIT `13/13,733/0`、SPI2 `13/13,759/0`、T12=86、T13=71、T06=85 与我的实跑逐项一致；`110,804 B Flash / 61,208 B RAM / CCMRAM 0`、`text 110,684 + data 112` 与独立干净构建一致；根 README 同数字正确。报告 04 的“相对本批前 +464 B Flash/+24 B RAM”我未重翻中间提交构建，仅作报告引用、未独立确认。
- **保留/待确认项披露**：`04` §8–§10 与根 README 均明确：未烧录、未上实车、无波形/时延/停距数据；`APP_ENABLE_UART1_BACKUP=ON`（`cmake/user_app.cmake:29` 与 `build/arm-cubemx-debug/CMakeCache.txt` 实查一致）；0x102 默认仍接受改里程、0x103 无时效/范围门、无序号/队列年龄/零速许可/T_param/CAN-only、`ARMED_RUN` 零目标 COAST、STOP 后无需 CLEAR、失速阈值 45%/0.80×C_eff、65%、15 rpm、120 ms 全未标定。无隐藏“已标定/已上车”表述。
- **02/03 报告**：02 为只读上游调研，结论以“早期 V1+ 未达标/未来提案”限定，未参与本轮安全代码声明；03 的合成示例/非实车、工具仅离线候选均明确，17 个单测实测通过。未发现需上报的夸大（其引用旧源码行号属 f5cd0da 快照，正常）。

---

## 4. 独立实跑结果（全部本机实际执行）

执行环境：当前仓库，`pwsh -NoProfile -File Tools/verify_all.ps1 -LogDir %TEMP%\verifier-alt-logs`；另做独立 out-of-tree 全量固件构建与临时探针。逐项原始输出摘要已归档到 `logs/verifier-alt.log`。

| 检查 | 实际命令 | 退出码 | 精确结果 |
|---|---|---:|---|
| 一键门禁总表 | `pwsh -NoProfile -File Tools/verify_all.ps1 -LogDir %TEMP%\verifier-alt-logs` | **0** | 11/11 步 PASS，`ALL GATES PASSED` |
| 固件（预设增量） | `cmake --build --preset arm-cubemx-debug`（经门禁） | **0** | `ninja: no work to do`（仓库 build 目录已是 773c34c 产物，无重新编译，单列不计为独立编译证据） |
| 固件（独立干净构建） | `%TEMP%` 新建 build 目录，同预设全部 cache 变量，`cmake -S . -B %TEMP%\verifier-alt-fwbuild ...` + `cmake --build` | **0 / 0** | 62 条编译 + 链接（63/63）；**0 warning / 0 error**；RAM **61,208 B / 128 KB = 46.70%**；CCMRAM **0 B**；FLASH **110,804 B / 512 KB = 21.13%**；`text=110,684 data=112 bss=61,104 dec=171,900` |
| Control 主机单测 | `pwsh -NoProfile -File Control/tests/run_host_tests.ps1`（经门禁） | **0** | `checks=525 failures=0 (pre-Mahony failures=0)`；`ALL TESTS PASS`；9 个 `[TEST]` 段 |
| App 集成 WIT | `pwsh -NoProfile -File App/tests/run_host_integration.ps1 -Backend WIT_UART`（经门禁） | **0** | `groups=13 passed=13 failed_groups=0 checks=733 failed_checks=0`；`RESULT: PASS`（T01 49、T02 90、T03 48、T04 30、T05 25、T06 85、T07 96、T08 24、T09 34、T10 60、T11 35、T12 86、T13 71） |
| App 集成 SPI2 | 同上 `-Backend SPI2_ICM42688` | **0** | `groups=13 passed=13 failed_groups=0 checks=759 failed_checks=0`；`RESULT: PASS`（T02 89、T08 51，其余同上） |
| 协议 Python | `python -B Tools/test_protocol.py`（经门禁） | **0** | `Ran 32 tests in 0.908s`；`OK` |
| mock 主机 loopback | `python -B Tools/mock_host_tester.py --mode loopback`（经门禁） | **0** | `[PASS] 离线闭环通过：合法帧 172，CRC 错 0，丢弃字节 0`；`0x201=61,0x202=61,0x203=31,0x204=19` |
| tuning unittest | `python -B -m unittest discover -s Tools\tuning\tests -v`（经门禁） | **0** | `Ran 17 tests in 1.071s`；`OK` |
| ARM stub WIT / SPI2 | `cmake --preset ...` + `cmake --build --preset ...`（经门禁） | **0** | 4 步均 PASS；两 build 为 `ninja: no work to do`（未强制重编 stub，如实记录） |
| 故障入口反汇编 | `arm-none-eabi-objdump -d %TEMP%\verifier-alt-fwbuild\firmware\f407vet6.elf` | 0 | 四入口均 `bl bsp_motor_brake_all`（见 §3.3） |
| 工作树洁净度 | `git status --short`（审查前及运行全部测试后） | — | 输出为空；仅本报告与本日志写入后出现这两个文件 |

---

## 5. 各夜间提交的保留 / 修复建议

| 提交 | 内容 | 建议 |
|---|---|---|
| `007fe8b` | CAN Bus-Off 恢复 + 滤波器掩码 | **保留**；正常路径正确且必要。跟进 P2：HAL `State=ERROR` 永久卡死的二次恢复 + 恢复位置移到 Safety FSM/刹车之后。 |
| `8708ca5` | 四入口刹车 | **保留**；独立 ELF 反汇编确认。 |
| `8c53730` | `max_pwm<=0` 零需求遥测 | **保留**；Control 525 checks 与源码核对一致。 |
| `773c34c` | 跨批锁存 + 纯 ENABLE 握手 + 失速主动制动锁存 | **不整体回滚**；绝大部分有效且有对抗测试。但含发现 1（高，已复现）与 `docs/04` 残留；**建议在签收前追加小修复提交**：`cmd_base_vel_is_pure_enable()` 收紧 flags、补 YAW_LOCK 握手回归；如无条件修复，则应把“可驱动状态可经握手帧同帧生成转向目标”列为未关闭 P1，审慎对外表述为已完成零目标握手。 |
| `b7d5349`、`1b5fdc7`、`3ced011`、`fcb6e95`、`87f6f39`、`6a4534b`、`45343d8`、`3826b4c`、`0a227ab` | 调参原型/研究/计划/报告/门禁/文档勘误 | **保留**；文档项按 §3.4 修正旧表即可；不阻止保留。本次未对 `Tools/tuning` 的模型/候选准确性做独立审查，仅确认其 17 项单测通过。 |

---

## 6. 未验证项与限制

- 未烧录、未上板、无任何实车带载/电流/温升/停距/示波器/逻辑分析仪证据；失速阈值（45%、0.80×C_eff、65%、15 rpm、120 ms）与启动/推棋误报漏报率、`T_cmd=250 ms` 均未标定。
- 未在真实 FreeRTOS 上测量任务相位、栈/堆水位、DWT 周期、最坏响应；本报告关于奇偶拍抢占的“失败关闭”结论来自源码推演与现有主机单线程测试，不替代实机时序验收。
- CAN HAL 行为对照了仓库内 STM32CubeF4 HAL 源码；发现 2 的 ERROR 卡死为源级推演，未在真实 bxCAN 上注入超时验证；也未验证 `HAL_CAN_Init` 二次初始化的板级副作用。
- 未对 `Protocol/` 未改动范围、上游算法仓、调参工具数学正确性做超出本次夜间 diff 的独立验证。
- 未重跑基线 `f5cd0da` 对比（时间用于当前 HEAD 独立验证与探针）；所有“较基线/较前一批”的增量数字为核对报告所载，除非本报告明确实跑。
- 未执行 git commit/push/revert/reset；未改任何业务文件。
