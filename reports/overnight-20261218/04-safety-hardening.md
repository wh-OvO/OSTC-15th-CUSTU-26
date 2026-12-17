# 04 P0 安全加固批次：跨批停止/急停锁存 + 失速主动制动锁存

> **后续修补（2026-12-18）**：独立审查发现本批的“纯 ENABLE 握手”未排除 `YAW_LOCK` 等其他位；提交 `c1d7732` 已收紧为 `ctrl_flags == PROTO_CTRL_ENABLE` 恰好相等，并补 T12 回归。本报告是当时实现/审计记录，最终状态以 `05-lead-summary.md`、`09-independent-verifier.md`、`10-post-verifier-fixes.md` 为准。

> 执行：ds-safety-hardening（夜间第二棒）；日期：2026-12-18；分支 `work/overnight-20261218`。
> 代码提交：`773c34c60f605fc4fe9e181c29e85543603c0f42`（`fix(safety): latch stops across batches and brake on confirmed stall`），父提交 `b7d5349`（其他代理的 tuning 文档提交，与本批无文件重叠；本批未改动其文件）。本报告与最终日志随后单独一个 docs 提交。
> 范围：只改 App/Control/tests/README 与 `docs/04` 受影响的两处；**未改 `Protocol/` 任何字节/ID/位域、未改 0x105/0x205、未碰调参工具/算法仓/HAL 库/其他代理未跟踪文件**。全部验证为**主机替身测试 + ARM 交叉编译**，没有任何实车/上板带载结论。

## 1. 摘要

1. **跨批锁存（已实现）**：`0x101` 接收从“单 bit pending + 单次 `batch_had_stop` 局部量”改为共享黑板中的持久状态：`soft_estop_source`、`soft_estop_pending`（待 Safety 锁存证据）、`stop_latched`、`rx_batch_id/stop_batch_id/arm_batch_id/soft_estop_batch_id`。
   - 软急停：任一带 `SOFT_ESTOP` 的合法 0x101 恒置源锁存；同批/后续批的普通 ENABLE、速度帧、非规范停令都只是心跳，不覆盖命令/源；只有**严格后续批**的规范停令（`vx=vy=wz=0 && ctrl_flags==0`）清源；故障位仍需新鲜心跳 + `CLEAR_FAULT`；接受 CLEAR 强制 `flags=0`、`stop_latched=1`。
   - 普通 STOP：`ENABLE=0` 立即清零速度 + 置 `stop_latched`；解除只能靠**严格后续批的纯 ENABLE 握手**（`ENABLE=1`、三轴速度全 0、无 `SOFT_ESTOP`），上电也默认 `stop_latched=1`。握手只武装到零目标，同批 `[握手, 运动]` 的运动被拒；运动帧只在更后一批接受。因此 `[STOP] → 下一批 ENABLE+速度`、`[STOP] → 持续旧流`、CLEAR 后重放旧 ENABLE+速度帧均不能驱动；CLEAR 与纯 ENABLE 同批时 CLEAR 的 force-disable 胜出，仍需后续批握手。正常合法流程变为“STOP/SOFT/CLEAR/超时故障后：新批纯 ENABLE 握手 → 后一批运动/参数”，不再允许“单帧 ENABLE+速度直接起转”。
   - 跨 Task 拍：锁存全部在 `app_shared_*` 临界区内持久化；`Task_Control` 入口与末端提交守卫直接检查这些锁存，奇数 5 ms 拍（未跑 Safety）也会被 `control_publish_inactive()` 主动 BRAKE 并 `chassis_ctrl_reset()`；Safety 的 ack 只清 `soft_estop_pending`，绝不碰源/停止锁存。UART1 备用通道与 CAN1 共用同一 dispatch，同样受锁存约束。
2. **失速确认 → 主动制动 + 撤权 + 清目标 + 锁存（已实现）**：Control 层确认任一失速即硬跳闸（`stall_latched=1`）：`chassis_ctrl_step` 当拍清零 `omega_target/rpm_target/pwm_raw/pwm_out`、三轴有效速度、外环 PID/斜坡/PI/电流环积分，返回后保持零输出，直到 `chassis_ctrl_reset()`。**没有 20% 驱动/限矩路径**（默认即唯一策略；原 `CTRL_DEFAULT_STALL_DERATE_PCT`、`stall_derate_pwm_pct`、`APP_SAFETY_STALL_DERATE` 已移除；`app_motion_snapshot_t.stall_derated` 仅为兼容字段恒 0）。
   - `Task_Control` 检测到 `g_ctrl.stall_latched` 当拍调 `app_shared_latch_stall(mask)`（临界区内：`stall_latched_mask |= mask`、清速度/ENABLE/fresh、`stop_latched=1`、`brake_gen++`）并 `bsp_motor_brake_all()`（AT8236 BRAKE，IN1=IN2=1；不写 set_duty，故绝不会落入 set_duty(0) 的 COAST）；`motion.control_active=0`、`stall_mask/stall_latched` 持续可见。
   - FSM 从持久 `host.stall_latched_mask` 置独立 `s_stall_fault`：`STALL_PROTECT` 成为**锁存主动制动态**（`task_motion_state_allows_drive()` 仅 `ARMED_RUN`；`brake=1`、`motor_brake_commanded=1`、`fault_bits|=STALL_ANY`、`stall_mask`）。轮速恢复、释放负载、旧 ENABLE/速度流继续到来都不自动解除；只有合法 `CLEAR_FAULT`（新鲜心跳、无 hw/sw 急停）清 `s_stall_fault`/`host.stall_latched_mask`，强制 flags=0 并回 `SAFE_IDLE`，之后仍需纯 ENABLE 握手 + 后批运动帧。`CLEAR_FAULT` 的 `last_fault_bits` 现在包含 `STALL_ANY`。
3. **文档/注释**：更新 `App/README.md`、`Control/README.md`、`App/app_safety_fsm.h`、`Control/pid/pid_controller.h`、`app_shared_state.h/.c` 注释、`docs/04-装车联调与验收手册.md` §2.5/§6.1 的失速段。`docs/05` 的 errata 见 §7；未大改 docs/05/07/08。

## 2. 真实根因（源码核实）

- `app_shared_state.c`（旧）：`soft_estop_pending/stop_req_pending` 由 `app_shared_take_*_pending()` 读出即清；`batch_had_stop` 是 `app_task_comm_rx_step()` 的局部变量。Safety 只要跑过一次，下一批普通 ENABLE=1 就能覆写 `host.cmd_base_vel`（连同 `SOFT_ESTOP` 位一起覆盖）并刷新 `last_cmd_vel_ms`；于是 `CLEAR_FAULT` 的 `soft_estop` 判据变 0 而接受清除，旧/新 ENABLE+速度单帧即可让车 `ARMED_RUN` 驱动。普通 STOP 后在 pending 被取走后，下一批 ENABLE 同样直接 ARM；没有批次隔离/新鲜撤权/新鲜使能概念。
- `app_safety_fsm.c`（旧）：`STALL_PROTECT` 仅在 `motion.control_active && motion.stall_mask!=0` 时进入，`brake=0`，随后 `motion.stall_mask` 清 0 即自动回 `ARMED_RUN`；`stall_mask` 未进入 `s_latched`，轮恢复即可自动解除。
- `cascade_chassis_ctrl.c`（旧）：触发后 `final_limit=20%`，下一拍 `base_limit=20%` 继续限矩驱动；`stall_detector_update_adaptive()` 在 `|rpm|>=15` 时自行清 triggered，`stall_mask` 随之清零 → 自动复动。`app_tasks.c` 还在 `STALL_PROTECT` 里做 ±0.20 duty 的二次限幅；`set_duty(0)` 的模式是 `COAST`，不是主动刹车（`bsp_motor_at8236.c`）。
- 自适应阈值可达性（45%/0.80、65%/0.80、`max_pwm<=65%`、PUSH 45%）本身有效，保留为未标定台架检测初值；本批只改失速后的安全语义。

## 3. 改动文件与关键行号（最终代码 `773c34c`）

| 文件 | 关键位置（行号为该提交中行号） | 内容 |
|---|---|---|
| `App/app_shared_state.h` | 27-53（host 新字段 L35-52）、75-88（motion：`stall_derated` 弃用 L84、`stall_latched` L87）、247（`APP_DIAG_STALL_BRAKE_LATCH`）、262+（API 注释） | 持久锁存字段；新 API `app_shared_begin_rx_batch/ack_soft_estop_pending/latch_stall/clear_stall_latch`；删除 `take_soft_estop_pending/take_stop_req_pending/_ex` 声明 |
| `App/app_shared_state.c` | `cmd_base_vel_is_canonical_stop` L54、`cmd_base_vel_is_pure_enable` L60、`begin_rx_batch` L67、`host_disarm_locked` L84、`apply_cmd_base_vel` L92-~220、`ack_soft_estop_pending` L287、`latch_stall` L298、`clear_stall_latch` L318、`clear_motion_enable` L350、`force_disable_control` L364 | 批次状态机、软源锁存/撤权、STOP/纯 ENABLE 握手、失速撤权、`stop_latched` 复位入口 |
| `App/app_safety_fsm.c` | `s_stall_fault` L21/80、soft 判据 L130-137、enable_req L136、ack L205/L253、失速 latch L258-261、CLEAR 清失速 L314-318、`last_fault_bits` L296-297、优先级 L337-346、`brake` L364 | 持久锁存驱动 FSM；`STALL_PROTECT` 锁存主动制动；CLEAR 语义 |
| `App/app_tasks.c` | `task_motion_state_allows_drive` L100、`control_publish_inactive` L236-267、CLEAR 后复位本地 trip L311-314、`host_allows_drive` L316-323、失速 App 分支 L402-414、末端守卫 L436-441、`app_shared_begin_rx_batch()` L781、`comm_rx_dispatch` L716-731 | Control 入口/提交双检锁存、失速当拍 `latch_stall` + `brake_all`、Comm_Rx 批次计数 |
| `Control/pid/cascade_chassis_ctrl.c` | reset L134、`chassis_clear_drive_state` L140-172、latched 早退 L263-268、`max_pwm<=0` 分支 L390-395、失速硬跳闸 L431-441 | 严格失速跳闸，零目标/零输出，保持锁存直到 reset；`stall_latched` 期间 ENABLE/轮速恢复均无效；`max_pwm<=0` 使用同一清状态helper，长时零上限不误报 |
| `Control/pid/cascade_chassis_ctrl.h` | 顶部信号路径注释、config 字段（移除 `stall_derate_pwm_pct`）、结构体（移除 `stall_derate_pwm_pct`，`pwm_raw/pwm_out` 注释，`stall_latched` L141） | 接口对齐严格策略 |
| `Control/control_config.h` | 93-98 | 删除 `CTRL_DEFAULT_STALL_DERATE_PCT`; 注释说明失速为锁存跳闸、阈值未标定 |
| `Control/pid/pid_controller.h` | adaptive 检测器注释补充 | 明确原语 triggered 仍会随 rpm 恢复清零，但串级层不再据此复动；阈值未标定 |
| `App/app_config.h` | 92-94 | 删除 `APP_SAFETY_STALL_DERATE` |
| `App/app_safety_fsm.h` | 顶部注释 | 声明 `STALL_PROTECT` 为锁存主动制动态；状态码未变 |
| `App/tests/test_app_integration.c` | 新 `test12_safety_latch_hardening` L2232、`test13_stall_brake_latch` L2457；改 T02/T05/T06(L1135)/T07/T10(L1863)/T11 的合法序列与语义 | 新增 86+71=157 checks；旧 T06 20% 限矩/自动恢复断言改为主动制动锁存+CLEAR+握手恢复；旧流程中“单帧 ENABLE+速度直接起转”改为显式纯 ENABLE 握手，然后后批运动帧 |
| `Control/tests/test_control.c` | `test_stall_brake_latch` L1034；`test_chassis` 相应更新 | 新增 105 checks（含严格失速、轮速恢复不复动、reset 后恢复、零上限长时不误报） |
| `App/README.md`、`Control/README.md`、`docs/04-装车联调与验收手册.md` §2.5/§6.1 | 见各文件 | 行为/注释纠错回写 |

## 4. 修复前失败证据（先写回归，旧代码实测）

探针只使用旧代码已有字段（可编译），在旧代码上运行并保存原始日志：

- `reports/overnight-20261218/logs/safety-prefix-control.log`：**exit 1**，`checks=455 failures=31 (pre-Mahony failures=31)`。新 `test_stall_brake_latch` 在旧 Control 上失败：确认失速后 `ctrl.pwm_out[i] == 0`、`pwm_raw==0`、`rpm_target==0`、`omega_target==0`、`wheel_pi.output==0`、`vx_eff/vy_eff/wz_eff==0` 均失败（旧值仍为 20% 限幅输出/非零目标）；给回轮速 100 rpm 后 `stall_mask == PROTO_STALL_ALL` 与零输出检查继续失败（旧检测器/rpm 恢复自动清 mask）。
- `reports/overnight-20261218/logs/safety-prefix-wit.log`：**exit 1**，`SUMMARY: groups=13 passed=11 failed_groups=2 checks=650 failed_checks=79`，`RESULT: FAIL`；原有 11 组（493 checks）仍全过，新组：
  - `T12 ... checks=86 failed=36`：软急停后下一批 ENABLE+速度帧把 host 覆盖成 `ENABLE`（旧日志 L2101/L2102/L2103 等失败）；未撤源就 CLEAR 却被接受（`clear_rejected_count` 未增、`fsm_state` 离开 `ESTOP_FAULT`）；CLEAR 后旧运动帧导致 `ARMED_RUN` 且开驱动（L2145-2147 等）；同批 `[SOFT, 规范停令]`/非规范停令即可让 CLEAR 通过（L2171-2173、L2184-2186）；普通 STOP 跨批 ENABLE+速度直接驱动（L2145 段、L2099 段同类断言）。
  - `T13 ... checks=71 failed=43`：旧失速后 host `ENABLE` 未清、`motion.control_active==1`、`pwm_duty/rpm_target` 非零（L2340/L2341 等）、四轮不是 BRAKE、`motor_brake_commanded==0`；释放轮 + 旧流继续时旧代码自动回 `ARMED_RUN` 并驱动，CLEAR 后 `last_fault_bits` 无 `STALL_ANY`。
- 说明：以上为**主机替身**行为回归证据，不等同于实机时序/电流/停距证据。

## 5. 修复后结果（最终代码，全部日志在 `reports/overnight-20261218/logs/safety-*.log`）

| 检查 | 命令 | 退出码 | 精确结果 | 日志 |
|---|---|---:|---|---|
| Control 主机单测 | `pwsh -NoProfile -File Control/tests/run_host_tests.ps1` | **0** | `checks=525 failures=0 (pre-Mahony failures=0)`，`ALL TESTS PASS`（基线 420/420，+105 新检查；旧断言按严格语义更新） | `safety-control.log` |
| App 集成 WIT | `pwsh -NoProfile -File App/tests/run_host_integration.ps1` | **0** | `groups=13 passed=13 failed_groups=0 checks=733 failed_checks=0`，`RESULT: PASS`（基线 11 组/493 checks；+2 组/+240 checks；T12 86/0、T13 71/0、T06 85/0） | `safety-wit.log` |
| App 集成 SPI2 | `pwsh -NoProfile -File App/tests/run_host_integration.ps1 -Backend SPI2_ICM42688` | **0** | `groups=13 passed=13 failed_groups=0 checks=759 failed_checks=0`，`RESULT: PASS`（基线 11 组/519 checks；+2 组/+240 checks） | `safety-spi2.log` |
| 固件 CubeMX 构建 | `cmake --build --preset arm-cubemx-debug` | **0** | `RAM: 61,208 B / 128 KB = 46.70%`；`CCMRAM: 0 B`；`FLASH: 110,804 B / 512 KB = 21.13%`；text 110,684 + data 112。相对本批前 `repo-build-final-firmware.log` 的 110,340 B Flash / 61,184 B RAM：**+464 B Flash / +24 B RAM**（链接静态账，非运行水位） | `safety-build-firmware.log` |
| ARM stub WIT | `cmake --build --preset arm-stub-debug` | **0** | `libchess_ec_firmware.a` 链接成功 | `safety-build-stub-wit.log` |
| ARM stub SPI2 | `cmake --build --preset arm-stub-spi2` | **0** | `libchess_ec_firmware.a` 链接成功 | `safety-build-stub-spi2.log` |
| 协议黄金测试 | `python Tools/test_protocol.py` | **0** | `Ran 32 tests ... OK`（`Protocol/` 未改） | `safety-protocol.log` |
| mock 主机 loopback | `python Tools/mock_host_tester.py --mode loopback` | **0** | `[PASS] 离线闭环通过：合法帧 172，CRC 错 0，丢弃字节 0`；帧计数 0x201=61/0x202=61/0x203=31/0x204=19 | `safety-mock-loopback.log` |

其它证据：`safety-hardening.log` 为汇总时间线；`safety-prefix-*.log` 为修复前失败原始输出（未删除/未改数字）。日志中的相对路径与临时目录为测试运行器原始输出。

## 6. 提交与回滚

- 代码/测试/文档：`773c34c60f605fc4fe9e181c29e85543603c0f42`（15 files，+1111/−257）。`git show --stat 773c34c` 可核对；`git revert 773c34c` 可整体回滚（无 Protocol/生成物/其他代理文件）。
- 说明：两个主题同时落在 `App/app_tasks.c`、`App/app_shared_state.h`、`App/tests/test_app_integration.c` 的相邻 hunk，拆成两个中间提交会出现无法编译/旧 T06 断言失败的中间态，因此合成一个已验证的代码提交，主题在报告与本说明中分立记录；未 amend/rebase/reset，未 push。
- 本报告与 `logs/safety-*.log` 为随后独立 docs 提交（见 `git log` 最新一条）。
- 未改未跟踪的 `docs/07`、`docs/08`、`Tools/tuning/**` 等；`git status` 中其他未跟踪项仍属其他代理。

## 7. `docs/05` 纠错 / errata 清单（Lead 收口用；本批不改 docs/05 正文）

1. **“P0-2 已修复并验证 / pending 粘性”**：旧实现只是同批有效；跨批 `[STOP]→ENABLE`、`[SOFT]→ENABLE` 可覆写 host/源并复动。本批已改为持久锁存 + 后续批规范停令撤软源 + 纯 ENABLE 握手（并新增 T12 对抗回归）；但**仍不是完整 V1+**（无零速许可、序号/队列年龄、`T_param`、CAN-only 等，见 §8）。
2. **“P0-3 已修复并验证 / STALL_PROTECT 20% 限矩”**：20% 是持续驱动、不是主动制动，也不是用户要求的安全语义；本批已改为确认失速→零目标/零输出+四轮 AT8236 BRAKE+撤权+故障锁存，需 `CLEAR_FAULT`+纯 ENABLE 握手。阈值 45%/0.80、65%/0.80、15 rpm、120 ms 仍是**未标定台架初值**，不得写成实车定值或“已标定”。
3. **四轮零空间公式**：`docs/05` 的 `ωFL−ωFR−ωRL+ωRR=0` 数学错误；对当前 TOP_X 逆解它等于 `−4·vy/R`，直推时恒过、恰好漏检。正确残差为 `ωFL+ωFR−ωRL−ωRR=0`，只可做诊断且须先标定（本批未实现/未改）。
4. **`0x105/0x205`/“V1.2 新帧完全兼容、一步补齐 E1”**：未获批准/未冻结，当前 `Protocol/` 没有这些帧；本批一个 ID/位域/保留位都未动，后续仍属未来提案，不与 V1+ 并发。
5. **资源数字**：旧文的 110,196 B Flash / 61,184 B SRAM / ~66.8 KB 剩余等口径混用且过时（任务栈在 48 KiB 堆内，不能与堆重复相加；链接静态余量不是运行水位）。以本批实测链接账为准：Flash 110,804 B、RAM 61,208 B、CCMRAM 0；CPU/栈/堆/CAN 峰值仍无运行实测。
6. **`APP_ENABLE_UART1_BACKUP` 仍为 ON、UART1 与 CAN1 共入口**：本批未关闭（正式构建要求 OFF/CAN-only 仍未完成；UART1 注入的帧同样受本批锁存约束，但入口仍开放）。
7. **`0x102` 仍在默认构建接受并改里程；`0x103` 参数无时效/范围门；`APP_CMD_VEL_TIMEOUT_MS=0` 未编译报错**：本批未改。
8. **失速阈值/检测器只能识别“给定 PWM 下轮反馈不足”**：不能识别轮打滑/车或棋无进展；F4 仍需 RK 视觉/K10/K11 互补。`stall_derated` 仅兼容保留恒 0，不应再被读作“降额有效”。
9. **“失速/急停响应 <0.2 ms”“CAN RX 中断直刹”等**：本批未实现 ISR 直刹，仍是任务路径；本批未做任何时延实测/波形验收。

## 8. 残留风险与未覆盖（本批明确未做）

- **未实现完整 V1+ 门**：编码器零速许可 `ZERO_RPM/T_zero`、0x101/0x103 序号/队列年龄门、`T_param` 与参数范围门、`CAN-only`（关闭 UART1 运动入口）、`0x102` 正式忽略、`CLEAR/RESET` 上升沿+代际+单消费者、统一停止原语单次 `brake_gen`、`APP_CMD_VEL_TIMEOUT_MS=0` 编译期报错、Control 存活/IWDG/传感有效性兜底——全部留给后续批次与双端联调。
- **新增的纯 ENABLE 握手是主机可见的语义变化**（字节布局不变）：真实 RK K02 需在 boot/STOP/SOFT_ESTOP/CLEAR/超时/故障/失速后先发一条 `ENABLE=1、vx=vy=wz=0、无 SOFT_ESTOP` 的 0x101（新批），再在后续批恢复 0x103/运动帧；若主机只发 ENABLE+速度流，会被安全地拒收（保持制动），需要与 RK 侧同步确认/改模拟器。`Tools/mock_host_tester.py` 的 loopback 仍通过（其序列含可用握手路径），但不代表真实 RK 固件已改。
- **STOP 后仍允许“纯 ENABLE 握手 + 新运动”重启**（保留现有闭环“新显式 ENABLE 可重启”的务实口径，但加了批次顺序/零目标/纯使能限制）；未要求 STOP 也必须 `CLEAR_FAULT`。若用户/上游希望普通 STOP 也进锁存故障并要求 CLEAR，需确认后追加（会再次改变宿主序列）。
- **失速触发到主动刹车的最后一跳仍是任务级**：Task_Control 当拍先清目标/写 BRAKE，Safety 下一 10 ms 拍更新 FSM/0x204；无 ISR 直刹、无硬件看门狗；Control 死循环时依赖后续 P0-4。
- **阈值未标定/无误报漏报数据**：45%/0.80、65%/0.80、15 rpm、120 ms 只是初值；正常起步/推棋负载/斜向打滑/悬空等实载误报率未知；零速/滑行（COAST）概念的完整策略未做。
- **ARM 已开纯 ENABLE 握手后零目标在 ARMED_RUN 仍通过 `set_duty(0)` 输出 COAST**（既有行为）：本批只保证非 ARMED_RUN 与失速锁存路径主动 BRAKE；若要求“ARMED 零目标也保持 BRAKE”需另行确认。
- **其他代理/后续项**：docs/05 其余纠错（跨批/失速已在本报告 §7 列）、UART1/参数门/IWDG、P1 传感/CAN 通知等未动。
- 未做 `git push`；未改 `Protocol`；未做任何真实硬件/带载试验，未给出任何分数或艺术/物理验收结论。

## 9. 待用户确认项（醒来后）

1. 是否接受**纯 ENABLE 握手**作为正式主机契约（上电/STOP/SOFT_ESTOP/CLEAR/超时/故障/失速后都必须先发零目标 ENABLE，且同批不能带运动；之后才收运动帧）？还是要改为仅 `SAFE_IDLE` 下的更强零速许可（编码器四轮 |rpm|<ZERO_RPM 持续 T_zero）？两者可叠加，但都会要求 RK K02/模拟器同步。
2. 普通 `STOP`（ENABLE=0）是否也要像软急停一样要求 `CLEAR_FAULT` 才允许重新武装（当前保留“新批纯 ENABLE 握手可重启”）？
3. `ARMED_RUN` 零目标是否要改成主动 BRAKE 而不是 `set_duty(0)`（COAST）？
4. 软急停“新鲜撤权”是否要叠加序号/队列年龄/规范三零之外的限制（当前仅“后续批 + 三轴速度 0 + flags==0 + 合法 CRC/解包”）？
5. 失速阈值与 `T_cmd`（250 ms）等实载标定目标、以及误报/漏报可接受边界。

## 10. 上板待验证项（全部未做，上板前须知）

- 在 D0 断驱 / D1 架空限流工装下，用逻辑分析仪/示波器实测：PE0/软急停/普通 STOP/失速各自到 AT8236 IN1/IN2=11 的延迟、到 PWM 输出为零的时刻、Release 后是否保持 BRAKE；不得用 `0x204`/轮速为零替代物理停稳。
- 失速：空载、推 1–3 枚棋、正常慢速、起步、单轮轻阻/卡死、斜向打滑、悬空等分别采集 PWM/电流/轮速/编码器波形，标定 `S_pwm/T_stall/ZERO_RPM/T_zero`、检测时延、停距、误报/漏报；确认 120 ms 初值不会在正常推棋起步误触发。
- 真实 FreeRTOS 任务相位/优先级抢占下：Comm_Rx 被 Safety/Control 抢占的批窗口、Control 奇偶 5 ms 拍、UART1 帧与 CAN 帧交错、DWT 影响，复测 T12/T13 的同类序列；确认 DWT/栈/堆水位、WCET 余量。
- 验证真实 RK K02 是否按新握手/规范停令发帧；若不兼容，只可在 D0/D1 架空台架验证，正式运行前需双端同步。
- 逐项完成 docs/07 的 P0-4（IWDG、Control 存活、传感/编码器有效性、上电分压常量）及 CAN-only/参数时效等门槛后，才谈带动力放行。
