# 夜间代码巡检、缺陷修复与可测性加固报告（ds-repo-surgeon）

- 日期：2026-12-18（Asia/Shanghai）
- 分支：`work/overnight-20261218`，基线：`f5cd0da`
- 本轮代码提交（按顺序，均为小步本地提交，未 push/amend/rebase）：`007fe8b`、`8708ca5`、`8c53730`
- 范围：真实固件工程 `f407vet6/Core`、`BSP/`、`Control/`、其主机测试与必要说明；未改 `Protocol/` 线上编解码、未改 `f407vet6/Drivers` 厂商库、未改外部 `../算法`、未触碰其他夜间代理的 `docs/07*`、`docs/08*`、`Tools/tuning/**`、`reports/.../02-*`、`03-*`。

---

## 1. 结论摘要

本轮以“证据优先、小修高收益、不为重构而重构”为原则，落地 **3 个缺陷修复 + 1 个可重复测试入口**，没有进行大范围重写：

| 主题 | 提交 | 实质改动 | 实证结果 |
|---|---|---|---|
| CAN Bus-Off 恢复链失效 + 硬件滤波 IDE/RTR 位域错位 | `007fe8b` `fix(bsp-can): recover Bus-Off via READY and correct filter mask` | 恢复改为 `Stop(READY) → ResetError → Start → Activate`，移出 PRIMASK；用 `ESR.BOFF`/HAL 错误位确认后才清锁存；32-bit 滤波器 IDE/RTR 掩码放低半字 | 新 T11 修复前 WIT 失败 8 checks；修复后 T11 32/32、WIT **493/493**、SPI2 **519/519** |
| CPU 异常入口未主动刹车 | `8708ca5` `fix(firmware): brake motors on CPU fault entries` | HardFault / MemManage / BusFault / UsageFault 入口先调用 `bsp_motor_brake_all()` | ARM ELF 反汇编确认 4 个入口均 `BL bsp_motor_brake_all`（见 `logs/repo-fault-handlers-disasm.log`） |
| `max_pwm_pct=0` 时发布陈旧非零目标/有效速度 | `8c53730` `fix(control): zero demand telemetry at zero PWM ceiling` | 零上限分支同时清零四轮 `omega_target/rpm_target` 与 `vx/vy/wz_eff` | Control 新检查修复前 9 failures，修复后 **420/420** |
| Control 独立单测缺一键入口 | 含在 `8c53730` | 新增 `Control/tests/run_host_tests.ps1`，ASCII 临时目录编译运行并自动清理；README 记录命令 | 主机实跑基线 **403/403** → 最终 **420/420** |

### 1.1 基线 → 最终实测数字（全部真实执行，未编分）

| 套件 / 命令 | 基线（f5cd0da 实测/领队基线） | 最终（本轮提交后实测） | 退出码与日志 |
|---|---|---|---|
| Control 独立单测：`pwsh -NoProfile -File Control/tests/run_host_tests.ps1` | **403 checks / 0 failures**（本轮新增运行器后实跑基线） | **8 组测试段，420 checks / 0 failures** | 0；`logs/repo-final-control.log` |
| 主机集成 WIT：`pwsh -NoProfile -File App/tests/run_host_integration.ps1 -Backend WIT_UART` | 10 组 / **461 checks** / 0 failures | **11 组 / 493 checks / 0 failures**（T01 49、T02 87、T03 48、T04 30、T05 23、T06 41、T07 92、T08 24、T09 34、T10 33、T11 32） | 0；`logs/repo-final-wit.log` |
| 主机集成 SPI2：`... -Backend SPI2_ICM42688` | 10 组 / **487 checks** / 0 failures | **11 组 / 519 checks / 0 failures**（T02 86、T08 51，其余同 WIT；T11 32） | 0；`logs/repo-final-spi2.log` |
| 协议 Python：`python Tools/test_protocol.py -v` | 32 tests OK | **32 tests OK**（0.833 s） | 0；`logs/repo-final-protocol.log` |
| 模拟上位机：`python Tools/mock_host_tester.py --mode loopback` | PASS：合法帧 172、CRC 错 0、丢字节 0；`0x201=61,0x202=61,0x203=31,0x204=19` | 同左，**PASS** | 0；`logs/repo-final-mock.log` |
| 真实固件：`cmake --build --preset arm-cubemx-debug` | Exit 0；FLASH 110196 B / RAM 61184 B | **Exit 0，0 warning / 0 error**；`text=110220 data=112 bss=61080`；链接报告 **FLASH 110340 B (21.05%) / RAM 61184 B (46.68%) / CCMRAM 0 B** | 0；`logs/repo-build-final-firmware.log` |
| ARM 静态归档：`cmake --preset arm-stub-debug && cmake --build --preset arm-stub-debug` | configure/build 成功 | **configure Exit 0 / build Exit 0**，最终日志未见 warning/error | `logs/repo-final-arm-stub-debug-*.log` |
| ARM 静态归档：`cmake --preset arm-stub-spi2 && cmake --build --preset arm-stub-spi2` | configure/build 成功 | **configure Exit 0 / build Exit 0**，最终日志未见 warning/error | `logs/repo-final-arm-stub-spi2-*.log` |

说明：以上均为 PC 主机（真实 Protocol/Control/BSP/App 源码 + HAL 边界替身）或 arm-none-eabi 交叉编译/链接证据；**没有 SWD 烧录、没有实车运行**。完整固件相对基线 FLASH +144 B，RAM 不变。

---

## 2. 代码地图、模块边界与“石山/死战”判断

### 2.1 模块边界实测概览

| 模块 | 规模/现状 | 判断 |
|---|---|---|
| `Protocol/` | 8 帧显式小端编解码、CRC16、UART 流解析、VOFA；32 项 Python/C 黄金向量 | **健康**。边界干净、已有字节级验证；本轮零改动，避免协议兼容回归。 |
| `Control/` | `mecanum_kinematics`（IK/FK/里程计）、`pid_controller`、`cascade_chassis_ctrl`、`attitude_mahony` | **大体健康**。纯 C99/FPU、无 HAL/RTOS、单步纯数据流，独立单测 420 checks；只需补零上限快照一致性，不需要拆成更多层。 |
| `BSP/` | 电机/编码器/IMU/ADC/CAN/UART/HMI/I2C/DWT，统一 `bsp_hal_port.h` | **边界总体正确**，但硬件相关边界风险集中：本轮在 CAN 恢复、CPU 异常兜底发现实际缺陷；旧主机 fake 过于宽松是测试盲区之一。 |
| `App/` | 黑板 `app_shared_state` + 安全 FSM + 1335 行 `app_tasks.c`（7 个任务 step 与私有静态状态） | **能工作，但 `app_tasks.c` 是主要“杂货铺”热点**；暂不重写。P0 刚稳定，任务顺序、静态状态、跨任务快照语义强耦合，过夜大拆风险大于收益。 |
| `App/tests/` | 端到端调度仿真 + `hal_fake.c` 可观测 HAL 替身 | 价值高；本轮把 CAN HAL fake 从“永远成功”修正为更贴近官方 HAL 状态机，立即抓出真缺陷。 |
| `f407vet6/Core` | CubeMX 生成 + USER CODE 集成 | 真实入口已正确调用 `App_Init/App_StartRTOS`、`App_FatalAlarm`；但四个 CPU fault handler 原本是空死循环，本轮已补刹车。 |

### 2.2 哪些健康、哪些是真正“石山”、为何本轮动/不动

1. **不需要重写的部分**
   - `Protocol/`、`Control/` 的算法核心、`bsp_shared_state` 的整快照临界区读写本身清晰；Control 与 Protocol 仍有独立单测/黄金向量，重构收益低。
   - `BSP/comm_hal/bsp_can1.c` 虽 435 行，但 RX SPSC 环、TX 队列、位时序校验、Bus-Off 统计职责集中；问题是恢复顺序与 HAL 状态机理解错误，不是结构不可维护。本轮局部修复即可。
   - 上轮 P0-1/2/3、EXTRA-COAST、制动代际修复经本轮 T10 与全套回归保持通过；本轮没有回退这些安全修复。

2. **真正的复杂度热点（本轮只做局部修复/测试，不盲目拆）**
   - **`App/app_tasks.c`（1335 行）**：7 个任务 step、私有静态上下文、初始化全在一个翻译单元。优点是 RTOS 调度入口直观；缺点是后续“单测某任务”只能依赖整套全局初值，状态所有权靠约定。
     - 最有价值的下一步封装是把“上位机命令仲裁/锁存”从任务文件中抽成独立模块：`app_host_snapshot_t` 由 CommRx applier、Safety clear/刹车代际、Control 末端复核三处读写，事件 pending（soft estop/stop/vision/reset/clear）是分离的 latch。建议未来提供“一次临界区读取 host + 原子消费事件”的窄 API，减少 Safety 先 `get_host` 再 `take_*` 的两段式窗口。当前已有 T10/T11 与 Control 末端守护，没有证据显示可被实际利用，且刚改完 P0，**本轮不冒进改跨任务语义**。
     - 其余任务可逐步拆为 `app_task_comm.c`、`app_task_motion.c`，但应等接口与测试先行，估计 L 工作量、M 风险，属于 P2/P3 维护性收益，不是当前比赛阻塞。
   - **SPI2 IMU 1 kHz 生产 / 5 ms 消费的采样丢失**：`BSP/imu/bsp_imu_spi2_raw.c` 在 1 kHz 外部中断里只保留“最新一个样本”，`app_task_imu_odom_step()` 每 5 ms 取一次并对最新样本做一次 `mahony_update(dt=0.005)`。这会在实板把约 5 个角增量样本压成 1 个，属于**真实架构缺口**（docs/05 §5 已列为下一步），不是包一层就能解决。需要 BSP 提供累加角增量/样本队列或合理预积分，再上板校时。**本轮未改**，列为 P1 待确认项。
   - **WIT 首样本绝对航向对齐**：`odom_init()` 的 `imu_yaw_offset=0`，首次有效 `imu_yaw` 直接令里程计航向跳到模块绝对值；`odom_reset()` 在已收到 IMU 后会重对齐，但首次上电/IMU 首次有效没有。现有 Control 测试（约 lines 330-338）明确期待“reset 后首帧 0.2 rad 直接输出”，是否改成首样本自动对齐取决于 WT901C/HWT101 实际是否配置为相对/上电归零输出。**语义需用户确认，本轮未改**，列为 P1。
   - **安全监控闭环仍缺独立看门狗**：CPU fault handler 已改为先刹车，但 MCU 锁死/时钟失效/复位期间仍需 IWDG 或硬件急停/使能链兜底。属于硬件与启动时序相关工作，需上板确认，列为 P1。

3. **测试基础设施判断**
   - 旧 CAN fake 的 `HAL_CAN_Start` 无条件成功、`HAL_CAN_ResetError` 在总线仍 active 时直接返回错误，与官方 HAL 语义不同，导致“旧恢复永远失败”的问题被掩盖。本轮在 `App/tests/hal_fake.c` 中按官方源码建立 READY/LISTENING 状态迁移、ErrorCode/ESR.BOFF 模型，并让测试能读取实际写入的滤波器配置。该 fake 改进是发现和防止回归的关键，而非测试凑数。

---

## 3. 逐项缺陷/优化详情

### 3.1 [P1，可用性/安全相关] CAN Bus-Off 自动恢复永远失败，且旧实现在 PRIMASK 内调用可能阻塞的 HAL

- **位置**：`BSP/comm_hal/bsp_can1.c:302-348`（修复后），涉及 `bsp_can1_is_bus_off()` `:284-300`；`BSP/bsp_hal_port.h:544-555`（stub 补充 HAL 状态/BOF 定义）。
- **根因（源码 + 厂商 HAL 交叉确认）**
  - 旧实现：`HAL_CAN_ResetError(g_can_hcan)` → `HAL_CAN_ActivateNotification(...)` → `HAL_CAN_Start(g_can_hcan)` → 重新激活通知。
  - 官方 HAL：`HAL_CAN_Start()` 仅在 `hcan->State == HAL_CAN_STATE_READY` 时执行（`f407vet6/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_can.c:1040-1071`）；`HAL_CAN_ResetError()` 只清 `ErrorCode`，不改 `State`（同文件 `:2430-2434`）；只有 `HAL_CAN_Stop()` 会把 LISTENING 置回 READY（`:1092-1120`）。正常初始化后的 CAN 句柄处于 LISTENING，所以旧恢复第一步 `Start` 必返回 `HAL_ERROR` 并置 `NOT_READY`。`bus_off_latched` 永不清除，`bsp_can1_is_bus_off()` 长期为 1，`Task_Safety` 每 100 ms 重试仍失败，FSM 锁存 `CAN_ERR` 后一直停在 `SAFE_IDLE`，即使物理总线早已恢复。
  - 次生问题：旧恢复把整个 HAL 调用序列包在 `bsp_enter_critical()`（PRIMASK 关中断）内；真实 HAL 的 `Start/Stop` 会轮询 `HAL_GetTick()` 等待 INAK，而本工程 `HAL_GetTick()` 依赖 TIM6 中断推进，关中断期间超时循环可能失去时基，安全任务也被不必要地关中断数毫秒。
  - 另一个隐蔽点：`HAL_CAN_Start()` 成功返回时会清空软件 `ErrorCode`，仅凭其 OK 不能证明 bxCAN 的 `ESR.BOFF` 已恢复；若此时清 BSP latch，会误报恢复成功。
- **修复**
  - 恢复序列在临界区外执行：`State==LISTENING` 先 `HAL_CAN_Stop()` 回 READY（已 READY 则跳过 Stop），再 `ResetError → Start → ActivateNotification`。
  - `bsp_can1_is_bus_off()` 同时检查 BSP latch、HAL `ErrorCode` BOF、bxCAN `ESR.BOFF`（`__HAL_CAN_GET_FLAG(hcan, CAN_FLAG_BOF)`）。
  - 仅在 HAL 全链成功且 `ESR.BOFF/ErrorCode BOF` 都不存在时清 `bus_off_latched`；否则保留锁存返回 `BSP_ERR_HAL`，让 Safety 按 100 ms 节拍继续重试。统计变量更新仍用短临界区保护。
- **修复前证据**：新增 T11（`App/tests/test_app_integration.c:1946-2033`）在旧代码上实跑，`checks=493 failed_checks=8`，包括恢复成功数、失败计数、`can_bus_off` 健康位、清除故障后仍在故障态、重使能不能回到 ARMED_RUN/驱动；日志 `logs/repo-can-recovery-before.log`。此外基线只读源码显示旧恢复函数无 Stop 步骤、HAL 调用位于 `bsp_enter_critical` 内。
- **修复后证据**：T11 32/32 通过；WIT 11 组 493/493，SPI2 11 组 519/519；真固件 `arm-cubemx-debug` 重新编译链接 Exit 0。T11 覆盖：驱动中 Bus-Off → 立即 `SAFE_IDLE` + `CAN_ERR` latch + 四轮 BRAKE；物理总线释放后第 2 次尝试成功、`can_bus_off=0` 但故障仍锁存；显式 `CLEAR_FAULT` 后重新发 `ENABLE` 可重新进入 `ARMED_RUN` 并四轮正向驱动。
- **风险/边界**
  - Host 的 fake 是按官方 HAL 源码建模，不代表真实收发器/总线电气；**需上板用 CAN 分析仪/断总线注入确认实际 INAK 超时、ABOM 自动恢复、计数与重入行为**。
  - `HAL_CAN_Stop/Start` 现在不在临界区内；当前仅 Safety 任务调用该恢复接口，CAN ISR 可能并行更新 stats，短临界区保护统计与 latch，但 HAL 句柄自身无重入保护。需确认单调用者约束（当前 App 满足）。
  - 若一次 Stop/Start 真超时留下 `HAL_CAN_STATE_ERROR`，当前重试分支不接 ERROR 状态（只接 LISTENING/READY）；见 §5 剩余项，需板级异常注入后再决定是否做 `HAL_CAN_Init` 重建路径。

### 3.2 [P2，硬件过滤/可观测性] 32-bit CAN 滤波器把 IDE/RTR 掩码写到高半字，实际屏蔽了 EXID 位

- **位置**：`BSP/comm_hal/bsp_can1.c:18-26,161-164`；说明同步更新 `BSP/README.md:131-134`、`BSP/comm_hal/bsp_can1.h:98`。
- **根因**：bxCAN 32-bit 滤波寄存器布局为 `HIGH = STID[10:0]<<5 | EXID[17:15]`，`LOW = EXID[14:0]<<3 | IDE<<2 | RTR<<1`（厂商 CMSIS `stm32f407xx.h` `CAN_RI0R_RTR_Pos=1`、`CAN_RI0R_IDE_Pos=2`）。旧代码令 `FilterMaskIdHigh=(mask<<5)|0x6=0xFE06`、`FilterIdLow=0`、`FilterMaskIdLow=0`，`0x6` 落在高半字对应 EXID[17:16] 位，未约束 IDE/RTR。硬件仍按 STID 范围放行标准帧，但扩展帧/远程帧会进入中断，再被软件复核丢弃；软件防护在，所以不是协议解析错误，但硬件过滤声明不成立，并浪费 ISR 预算。
- **修复**：`FilterMaskIdHigh=0xFE00`、`FilterIdLow=0x0000`、`FilterMaskIdLow=0x0006`、`FilterIdHigh=0x2000`；保持同一 Bank0/FIFO0/32bit mask，8 帧协议 ID 与线布局不变。
- **证据**：`fake_can_get_last_filter()`（`App/tests/hal_fake.c:654-661`）记录 HAL 实际收到的配置；T11 在修复前报 `FilterMaskIdHigh == 0xFE00`、`FilterMaskIdLow == 0x0006` 两项 FAIL（`logs/repo-can-recovery-before.log`），修复后通过。ARM 真 HAL 配置路径重新编译通过。
- **风险**：改动只影响硬件预过滤。软件还保留 `IDE/RTR/ID range/DLC` 二次复核，所以即便硬件配置与预期有差也不会放宽到解码；最终仍建议上板用标准/扩展/远程帧各注入一次确认滤波命中统计。

### 3.3 [P1，安全兜底] HardFault/MemManage/BusFault/UsageFault 原本只死循环，PWM 会保持最后占空比

- **位置**：`f407vet6/Core/Src/stm32f4xx_it.c:26`（include），四个入口 `:96-150`，刹车调用在 `:100,115,130,145`。
- **根因（基线证据）**：`git show HEAD:f407vet6/Core/Src/stm32f4xx_it.c`（当时 HEAD=f5cd0da）中四个 handler 的 USER CODE 0 为空，随后 `while(1)`。此前仅 `configASSERT`（`App_AssertBrakeHook`）、`DebugMon_Handler`（DWT watchpoint）与 `Error_Handler/vApplicationStackOverflowHook/vApplicationMallocFailedHook`（`App_FatalAlarm`）会刹车；CPU 异常/非法内存访问/总线错误/未定义指令一旦发生，定时器 PWM 仍继续输出最后占空比。没有 IWDG 时车辆不会自行停。
- **修复**：在四个异常入口先 `(void)bsp_motor_brake_all();` 再进原死循环；USER CODE 块内修改，CubeMX 重生成可保留。刹车函数只写 8 个 PWM CCR 比较值并进入临界区，无 printf/动态内存/阻塞等待，适合高优先级异常入口。
- **修复前证据**：`logs/repo-fault-handlers-before-source.txt`（基线源码摘录，四入口均无刹车调用）。
- **修复后证据**：`arm-cubemx-debug` 重新链接成功；`arm-none-eabi-objdump -d --disassemble=<handler>` 对最终 ELF 实查，四个 handler 首条可执行指令均为 `BL bsp_motor_brake_all`：
  `HardFault_Handler 08000c86 -> 08000c88: bl 80183e8`，MemManage `08000c90`、BusFault `08000c98`、UsageFault `08000ca0` 同理；记录 `logs/repo-fault-handlers-disasm.log`。
- **风险/边界**：仅覆盖 CPU 仍能执行代码的同步异常；若故障源于时钟/供电/锁死，或异常发生在初始化完成前，此钩子不能替代物理急停、硬件互锁与 IWDG。**没有实板故障注入**；本轮只证明链接产物确实调用了刹车，不声称已实车验证。NMI/看门狗未改（NMI 可能由 HSE 失效触发，盲写寄存器风险另评）。

### 3.4 [P2，遥测/状态一致性] `max_pwm_pct<=0` 时零输出却保留旧四轮目标与有效速度

- **位置**：`Control/pid/cascade_chassis_ctrl.c:355-371`（新增 `:360-367`）；测试 `Control/tests/test_control.c:807-818`。
- **根因**：`max_pwm_pct<=0` 分支原本清了每轮 PI、电流环、堵转检测、`pwm_raw/pwm_out/stall_mask`，但没有清 `omega_target[4]`、`rpm_target[4]`、`vx_eff/vy_eff/wz_eff`。`App/app_tasks.c` 把 `g_ctrl.rpm_target`、`vx_eff` 等直接发布到运动快照/VOFA/上层监控，导致“PWM 实际为 0%，但目标/有效速度仍是旧正值”的撕裂遥测；若上位机基于 0x201/0x202 或 VOFA 诊断会误判。
- **修复**：零上限分支同时清零四轮 `omega_target/rpm_target` 和三轴有效速度；与原清理同一分支、无新增状态。`Control/README.md` 同步说明。
- **证据**：新增断言实跑，修复前 `checks=420 failures=9`（1 个三轴速度 + 4×2 个 omega/rpm 目标），日志 `logs/repo-control-zero-before.log`；修复后 `checks=420 failures=0`，`logs/repo-final-control.log`；WIT/SPI2 全套继续通过。
- **风险/语义说明**：只修遥测一致性，不改变零上限的驱动策略。`Task_Control` 最终写 `bsp_motor_set_duty(...,0)`，BSP 对 0 的解释是 `COAST`（0/0），Safety 仍可能在 `ARMED_RUN`，因为 `max_pwm=0` 是合法参数而非急停/失能。若产品希望在 `max_pwm=0` 时从“滑行”改为“主动刹车”，属于安全策略变更，**待用户确认**，本轮没有擅自改变。

### 3.5 可重复测试入口（测试盲区修补）

- **文件**：`Control/tests/run_host_tests.ps1`；`README.md`、`Control/README.md` 增补使用说明。
- **原因**：仓库已有 `Control/tests/test_control.c`（403 checks）却没有现成运行脚本，夜间基线只能靠临时命令，容易漂移/漏跑。新脚本复用 `App/tests/run_host_integration.ps1` 的成熟契约：找 `vcvars64.bat`、映射 `Control/`、`Protocol/` 到 ASCII 临时目录（规避 clang-cl 非 ASCII 路径）、clang-cl `/TC /std:c11 /W4 /WX /O2 /DCTRL_MECANUM_LAYOUT=0` 编译全部 Control 源 + 单测、打印真实 `checks=`、`finally` 无条件清理临时目录、透传失败退出码。
- **结果**：基线 403 → 现有 420 checks；可一键复现。临时目录不落入仓库。

---

## 4. 回归结果与命令（精确记录）

### 4.1 最终通过的命令（工作目录为电控仓库根）

```powershell
# 1) 真实 STM32F407VET6 固件（HAL + FreeRTOS）
cmake --build --preset arm-cubemx-debug
# EXIT 0；FLASH 110340 B / RAM 61184 B / CCMRAM 0 B；无 warning/error

# 2) 主机集成 WIT / SPI2（真实 Protocol+Control+BSP+App；HAL fake）
pwsh -NoProfile -File App/tests/run_host_integration.ps1 -Backend WIT_UART
# EXIT 0；groups=11 passed=11 failed_groups=0 checks=493 failed_checks=0
pwsh -NoProfile -File App/tests/run_host_integration.ps1 -Backend SPI2_ICM42688
# EXIT 0；groups=11 passed=11 failed_groups=0 checks=519 failed_checks=0

# 3) Control 独立单测（本轮新增可重复入口）
pwsh -NoProfile -File Control/tests/run_host_tests.ps1
# EXIT 0；checks=420 failures=0；ALL TESTS PASS

# 4) 协议 Python 黄金向量 / 台架 loopback
python Tools/test_protocol.py -v
# EXIT 0；Ran 32 tests ... OK
python Tools/mock_host_tester.py --mode loopback
# EXIT 0；[PASS] 离线闭环通过：合法帧 172，CRC 错 0，丢弃字节 0
# 0x201=61, 0x202=61, 0x203=31, 0x204=19

# 5) 双 IMU 后端 ARM 静态归档
cmake --preset arm-stub-debug; cmake --build --preset arm-stub-debug
# configure EXIT 0；build EXIT 0
cmake --preset arm-stub-spi2; cmake --build --preset arm-stub-spi2
# configure EXIT 0；build EXIT 0
```

### 4.2 修复前失败探针（用于证明不是“先改后凑测试”）

| 探针 | 命令 | 修复前结果 | 日志 |
|---|---|---|---|
| CAN Bus-Off + 硬件滤波 | `pwsh -NoProfile -File App/tests/run_host_integration.ps1 -Backend WIT_UART`（在仅加入 T11/fake 改进、尚未改 BSP 时） | Exit 1；`groups=11 passed=10 failed_groups=1 checks=493 failed_checks=8`；T11 32 checks 中 8 项失败：滤波器掩码 2 项、Bus-Off 恢复/计数/健康/清故障/重使能/电机驱动 6 项 | `logs/repo-can-recovery-before.log` |
| Control 零上限一致性 | `pwsh -NoProfile -File Control/tests/run_host_tests.ps1`（仅加入新断言、未改控制器分支时） | Exit 1；`checks=420 failures=9` | `logs/repo-control-zero-before.log` |
| CPU fault handler | `git show f5cd0da:f407vet6/Core/Src/stm32f4xx_it.c` + 最终 ELF 反汇编 | 基线四入口无刹车调用；修复后四入口各一条 `BL bsp_motor_brake_all` | `logs/repo-fault-handlers-before-source.txt`、`logs/repo-fault-handlers-disasm.log` |

### 4.3 本轮日志索引（均为 `reports/overnight-20261218/logs/` 下文件）

- `repo-surgeon.log`：工作时间线、决策、测试摘要、提交 hash。
- `repo-control-zero-before.log` / `repo-control-zero-after.log` / `repo-final-control.log`：Control 探针与最终 420 checks。
- `repo-can-recovery-before.log` / `repo-wit-post-can.log` / `repo-spi2-post-can.log`：T11 修复前后及中间回归。
- `repo-final-wit.log` / `repo-final-spi2.log`：最终两套主机集成 493/519 checks。
- `repo-build-final-firmware.log`：最终真实固件构建与 size；`repo-fault-handlers-disasm.log`：ARM 反汇编证据。
- `repo-final-protocol.log`、`repo-final-mock.log`、`repo-final-arm-stub-*-configure.log`、`repo-final-arm-stub-*-build.log`：其余全量验证。

---

## 5. 剩余机会、技术债与优先级（务实建议，未冒进改动）

| 优先级 | 项目与证据 | 工作量/收益 | 风险/为何暂不动 | 建议下一步 |
|---|---|---|---|---|
| **P1** | **SPI2 1 kHz 样本压成 5 ms 单样本**：`BSP/imu/bsp_imu_spi2_raw.c` 每 1 kHz 中断只覆盖 `g_icm_data`；`App/app_tasks.c:523-560` 每个 5 ms step 只对当前样本调用一次 Mahony，dt 固定 5 ms。实板偏航角速度/角度会明显低估或抖动。 | M（约 2–4 h 设计+实现+主机探针）／动态响应和融合精度收益高 | 需决定在 BSP 累加角增量、环形缓冲还是 ISR 预积分；涉及中断/任务共享、F407 FPU/ISR 预算、与 Mahony 校时；主机 fake 当前 5 ms 同步触发，掩盖 1 kHz 差距。 | 用户醒后确认方案；先补一个 1 kHz fake + 5 ms 读取的失败回归，再做最小累加器/环形缓冲，上板用转台/已知角速度标定。 |
| **P1** | **WIT 首样本未对齐绝对航向**：`odom_init()` offset=0，首次 `imu_yaw_valid` 直接把里程计 yaw 拉到模块绝对值，首个 5 ms 位移还按中点角旋转。`odom_reset()` 已对齐，说明首样本缺少同样的初始化路径。现有 `Control/tests/test_control.c:330-338` 明确期待 reset 后的首帧直接为 0.2 rad。 | S–M／消除上电首次航向跳变，提高本地里程计可用性 | 依赖成品 IMU 实际输出模式（是上电零偏相对角还是绝对角），改默认语义会改动已有显式测试；不能凭猜。 | 待用户确认模块配置/期望行为；若采用自动对齐，新增首帧不跳变测试并把 reset 后语义统一；上板对比 yaw 记录。 |
| **P1** | **IWDG + 硬件急停/使能链**：当前没有独立看门狗；本轮 CPU fault handler 只覆盖能执行指令的异常。MCU 锁死/复位/时钟掉线期间 0/0 滑行风险仍在。 | M–L（需板级/BOM 配合）／安全收益最高 | 看门狗超时、任务喂狗点、调试停核行为、喂狗失败时刹车顺序若未经上板调参会引入误复位/无法调试；不能在主机证明。 | 上板后实测任务 WCET，再选 IWDG 超时与喂狗点（至少 Safety 监控 Control 心跳）；保留物理急停优先，必要时硬件互锁，不动软件协议。 |
| **P1** | **CAN RX 中断唤醒 + 任务周期/时序**：`HAL_CAN_RxFifo0MsgPendingCallback` 只入环，`Task_Comm_Rx` 5 ms 轮询，Safety 10 ms；docs/05 估最坏可多出 5–15 ms 响应。 | M／停令响应和执行实时性高 | 需要 FreeRTOS `FromISR` 通知、ISR 优先级（当前 CAN 6/7 与 configMAX_SYSCALL 约束）、任务栈和抖动上板测量；主机 step 仿真无法验证真实抢占时序。 | 放 P1 上板专项：先测现有 CAN→GPIO 延迟，再引入 `vTaskNotifyGiveFromISR`/事件组；不要与本次 Bus-Off 修复混在一起。 |
| **P2** | **CAN 从 HAL ERROR 状态恢复**：`bsp_can1_recover_bus_off()` 当前只接 LISTENING/READY；若某次 HAL Stop/Start 超时把 `hcan->State` 置 ERROR，后续重试都会直接 `HAL_ERROR`，需复位才能出。 | S–M／恢复路径抗异常能力中等 | 若 HAL ERROR 多由时钟/硬件故障引起，软件重建也可能无效；`HAL_CAN_Init` 重建需保留/恢复滤波、通知与邮箱队列语义，且目前没有硬件故障注入证据。 | 在台架上人为拉死 CAN_H/CAN_L/断时钟注入，确认是否实际进入 ERROR；若需要，再在恢复函数中加受控 `HAL_CAN_Init+ConfigFilter+Start` 分支并补 fake 用例。 |
| **P2** | **USART3 TX 错误后未立即续发队列**：`BSP/comm_hal/bsp_uart_comm.c:358-368` 错误回调丢弃在途字节并清 inflight 后直接返回，未调用 `u3_kick_locked()`；剩余已入队字节要等下一次 HMI 50 ms 写或显式 `bsp_uart3_drain()` 才继续。VOFA 是调参口，不影响安全主链。 | S／可观测性收益中低 | 现有 UART fake 没有错误注入；错误若持续会反复 abort/kick，需要限频。优先级低于安全/主通信。 | 在 fake 增加注入 TX error 的入口，先写“错误前队列已有后续帧”的失败测试，再加 ISR 安全 kick/重试退避。 |
| **P2** | **BSP 初始化中途失败回退为 coast**：`BSP/bsp_board.c:65-107` 失败路径用 `bsp_motor_coast_all()`（0/0）；`App_Init()` 失败后再 `bsp_motor_brake_all()` 能兜底，但直接调用 `bsp_board_init_all()` 的代码只得到滑行默认。 | S／初始化失败更保守 | 若失败发生在电机初始化之前，brake_all 返回未初始化；是否统一 fallback 为 brake 取决于上电瞬间安全策略与板级下拉，易与电气行为混淆。 | 用户确认上电策略；若确认，把失败清理统一为 `brake_all`（已初始化轮）并在主机测试“使能后某外设 init 失败仍刹车”。 |
| **P2/P3** | **`App/app_tasks.c` 分块与 host 事件原子消费封装**：详见 §2.2；同时 `app_host_snapshot_t` 多写者、事件 latch 分离，未来更易审计的做法是抽 `app_host_commands`，提供单次临界区 `get+take`。 | L／可维护性/可测性收益中高 | 动核心跨任务语义风险高；P0 刚稳定，容易在无 RTOS 主机测试中看不出真实竞态；不是当前性能瓶颈。 | 等新一轮评审后在独立功能分支做，先锁行为回归（当前 T10/T11 可当保护网），逐步平移函数，不做大爆炸重写。 |
| **P3** | **架构文档数字同步**：`App/README.md` §6 仍写旧 9 组 424/450 checks、旧 Flash 109080 B；`BSP/README.md:165` 提到旧宿主逻辑测试但仓库只剩当前 fake 集成。 | S／减少后来者误判 | 文档重复数字易随每次提交再漂移；本轮已在报告和根/Control README 入口收敛，其他代理未触碰。 | 后续在文档日统一改为引用报告/自动日志，不复制硬编码数字。 |

### 5.1 待用户醒来确认/决定的事项

1. **`0x103.max_pwm_pct=0` 的语义**：保持“合法零驱动上限（零 PWM 对应 COAST）”，还是视为主动制动/停机请求？本轮只修“零输出却发布旧目标”的遥测一致性，未改驱动与 Safety 策略。
2. **WIT 绝对航向首样本处理**：模块上电 yaw 是否归零/是否允许 F4 自动对齐首样本？这会影响 Control 测试期望。
3. **SPI2 融合采样架构**：选择 BSP 累加/预积分还是环形缓冲，以及可接受的 ISR/Cortex-M4 负载。建议上板专项。
4. **IWDG 超时与硬件互锁方案**：需要硬件/BOM 配合及上板调参，不建议凭桌面估计直接启用。
5. **下一阶段是否派专人做 CAN RX 中断唤醒与 App host 命令仲裁抽离**：两者都与真实 RTOS 时序强相关，应作为独立里程碑并提供上板测量。

---

## 6. 未做 / 未验证 / 上板待测（不夸大）

- **未做**：没有改动 8 帧协议字节布局/字段/CRC，没有新增 CAN 帧 ID；没有改厂商 `f407vet6/Drivers`、外部 `../算法`、其他代理文件；没有重写 `App/app_tasks.c`；没有启用 IWDG；没有实现 SPI2 1 kHz 累加、WIT 首样本对齐、USART1 TX、CAN RX 事件唤醒或 USART3 错误续发；没有修改 P0-1/2/3 既有安全决策。
- **主机验证边界**：WIT 493 checks、SPI2 519 checks、Control 420 checks、Protocol 32 tests、mock loopback PASS 全部是 PC 上真实源码 + HAL fake（或 Python 模拟）结果，验证的是可重复逻辑、字节/数值边界与 HAL 契约；不是 FreeRTOS 真实抢占、不是 CAN 收发器/电机电气波形、不是实车。
- **ARM 构建边界**：`arm-cubemx-debug` 链接出真实固件 `.elf/.bin/.hex`，`arm-stub-debug/spi2` 生成静态归档，均编译通过；未执行 SWD 下载/烧录，未在板运行，因此 **所有内存/中断/时序结论以静态/交叉链接证据为限**。
- **上板必须复测（与本轮改动直接相关）**
  1. CAN Bus-Off：用 CAN 分析仪/短路或断总线注入，测 ErrorCallback、BSP 重试次数、真正恢复通信的时间；核对 `ESR.BOFF`/`HAL_CAN_GetError` 与 `bus_off_latched`，以及恢复期间 TX 队列/邮箱是否有帧丢失（本轮沿用原有统计口径 `tx_sent` 为交入邮箱计数，不保证物理送达）。
  2. CAN 硬件滤波：发 0x100~0x10F 标准数据帧应命中，扩展帧/远程帧/DLC 非 8 帧不应进入业务环；验证 `FilterIdHigh=0x2000`、`MaskHigh=0xFE00`、`MaskLow=0x0006` 实板配置。
  3. CPU fault：仅在台架/受控版用调试器或测试钩子触发 HardFault/UsageFault，示波器确认 IN1/IN2 变 100%/100%，再测 IWDG/复位兜底；量产勿人为注入。
  4. Control 零上限：上位机在旋转/行驶中下 `max_pwm=0`，确认遥测目标/有效速度归零、实际电机行为（当前 COAST）符合用户预期，再与硬件急停区分。
- **原有待上板项未因本轮主机通过而降级**：停令→IN1/IN2 最坏延迟、真实 FreeRTOS WCET/栈水位、TIM6/SysTick 漂移、WIT/ICM 实际姿态与 yaw 方向/零偏、ADC 分压比 5.7 与电流通道标定、电机/编码器极性、任务优先级与看门狗配置、实车推棋堵转阈值等仍按 docs/04、docs/05 的上板清单执行。

---

## 7. 提交与工作树说明

本轮作为代码负责人的本地提交（均未 push）：

```text
007fe8b fix(bsp-can): recover Bus-Off via READY and correct filter mask
8708ca5 fix(firmware): brake motors on CPU fault entries
8c53730 fix(control): zero demand telemetry at zero PWM ceiling
```

随后以单独文档提交归档本报告与 `logs/repo-surgeon.log`、测试日志；最终 HEAD/提交清单由交付回执补充。交付时代码工作树无未提交的源码/测试改动；`git status` 中可能仍出现其他夜间代理未跟踪的 `docs/07-*` 及 `reports/` 目录内其产物，不属于本轮改动，未加入暂存或提交。回滚本轮：可按倒序 `git revert 8c53730 8708ca5 007fe8b`（先确保无人正在修改这些文件）；仅撤回本轮文档可回滚对应提交，基线 `f5cd0da` 不受影响。
