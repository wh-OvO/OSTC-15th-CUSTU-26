# App 应用层：FreeRTOS 七任务、底层安全状态机与线程安全黑板

本目录把已验证的 `Protocol/`、`Control/`、`BSP/` 组装成 STM32F407VET6（168 MHz / Cortex-M4F / HSE 8 MHz）上的完整实时应用。`App/` 与 `Core/` **不定义任何 HAL 弱回调**（BSP 已在 `HAL_CAN_*Callback`、`HAL_UART*Callback`、`HAL_SPI_*Callback`、`HAL_GPIO_EXTI_Callback`、`HAL_ADC_ConvCpltCallback` 上提供强定义），只保留安全钩子 `vApplicationStackOverflowHook` / `vApplicationMallocFailedHook`。

## 1. 文件与职责

| 文件 | 职责 |
|---|---|
| `app_config.h` | 统一编译宏入口：`APP_IMU_BACKEND`=`WIT_UART`/`SPI2_ICM42688`、`APP_MECANUM_LAYOUT`=`TOP_X`/`CONTACT_X`、`APP_ENABLE_VOFA_STREAM`；映射为 BSP/Control 能识别的宏，并集中任务周期与观测/标定常量 |
| `app_rtos_port.h` | `USE_FREERTOS` 时引入真实 `FreeRTOS.h/task.h/semphr.h/queue.h`；否则提供同签名零开销封装（无任务、无调度、无动态内存），供主机/ARM 静态构建与确定性逐步仿真 |
| `app_shared_state.h/.c` | 线程安全黑板：主机指令/心跳、编码器、控制器输出、里程计、IMU、电源、HMI 原始/UI、安全状态、CAN 健康、诊断计数。全部整块结构体临界区拷贝，零动态内存 |
| `app_safety_fsm.h/.c` | 五态安全/执行状态机 `BOOT_CHECK → SAFE_IDLE → ARMED_RUN → STALL_PROTECT / ESTOP_FAULT`，严格对齐 `Protocol/protocol_types.h` 与 `docs/03` 第 6 节 |
| `app_tasks.h/.c` | 七个任务入口 + 七个可独立调用的 `app_task_xxx_step(now_ms)` 决策核心 |
| `app_entry.h/.c` | `App_Init(const bsp_handles_t *)`、`App_StartRTOS(void)`、`App_GetStackWatermarks(out_words[7])` |
| `tests/test_app_integration.c` | 真实 Protocol+Control+BSP+App 全栈闭环集成测试（主机 `clang-cl /W4 /WX`） |
| `tests/hal_fake.h/.c` | 仅主机测试使用的可观测 HAL 边界替身（替代 `BSP/bsp_hal_stub.c`）：抓取真实 `bsp_can1_send()` 发出的帧、注入 CAN RX、模拟 ICM-42688-P SPI2 寄存器/突发、重装 USART3 JustFloat 字节流、注入 USART1 备用帧 |
| `tests/run_host_integration.ps1` | 一键用 VS `vcvars64.bat` + `clang-cl` 编译运行集成测试；为规避 Swift `clang-cl` 对非 ASCII 路径的限制，临时镜像到 `%TEMP%\chess_app_it_build` 并在结束时清理 |

> 说明：任务书提到的 `bsp_imu_poll()` 在已验收 BSP 中并不存在；真实接口是 `bsp_imu_read(bsp_imu_data_t *)`（后端 A 内部顺便轮询 DMA 位置）。本实现只调用真实存在的 BSP 函数，没有自行假设函数。

## 2. 七任务：优先级、周期、栈

优先级数值基于 `configMAX_PRIORITIES = 8`、`tskIDLE_PRIORITY = 0`。栈深为 `xTaskCreate` 的 `usStackDepth`（Cortex-M4 上 1 word = 4 bytes）。

| 任务（线程名） | 优先级枚举（数值） | 周期 | 栈（words / bytes） | step 核心函数 | 主要职责 |
|---|---|---:|---:|---|---|
| `Task_Safety`（`Safety`） | `REALTIME` = `tskIDLE_PRIORITY+5`（5） | 10 ms | 512 / 2048 | `app_task_safety_step` | `bsp_hmi_poll()` 消抖/按键边沿、`bsp_power_adc_get()`、CAN Bus-Off 检测与限速恢复、`app_safety_fsm_step()`、失能态硬保底 `bsp_motor_brake_all()` |
| `Task_Control`（`Control`） | `HIGH` = +4（4） | 5 ms `vTaskDelayUntil` | 1024 / 4096 | `app_task_control_step` | `bsp_encoder_update_all(0.005f)` → 汇总轮速 → `chassis_ctrl_step()` → `pwm_pct` 限幅到 ±100 并归一为 `[-1,+1]` → `bsp_motor_set_duty()`；非 `ARMED_RUN/STALL_PROTECT` 立即 `chassis_ctrl_reset()`+刹车 |
| `Task_IMU_Odom`（`IMU_Odo`） | `ABOVE_NORMAL` = +3（3） | 5 ms | 1024 / 4096 | `app_task_imu_odom_step` | `bsp_imu_read()`；SPI2 后端做 16 样本静止零偏标定后送 `mahony_update()`，发布融合航向与补偿后 `yaw_rate`；`odom_update()` 融合四轮正运动学与 IMU；原子消费 0x102 视觉事件与 0x103 `RESET_ODOM` |
| `Task_Comm_Rx`（`CommRx`） | `ABOVE_NORMAL` = +3（3） | 5 ms 轮询（BSP CAN RX 环无锁 SPSC，捕获上限 64 帧/次） | 768 / 3072 | `app_task_comm_rx_step` | 消费 `bsp_can1_receive()`；可选 `bsp_uart1_read()`→`proto_uart_parser_feed()`；仅经 `proto_can_unpack_*` 校验通过的 0x101/0x104 才在 applier 内刷新心跳时间戳 |
| `Task_Comm_Tx`（`CommTx`） | `NORMAL` = +2（2） | 10 ms 节拍 | 512 / 2048 | `app_task_comm_tx_step` | 50 Hz 发 0x201/0x202/0x203；0x204 每 50 ms + 状态/故障/堵转/HMI 变化或 `event_seq` 变化立即额外发送（不等 50 ms 周期） |
| `Task_Logic_FSM`（`Logic`） | `NORMAL` = +2（2） | 20 ms | 768 / 3072 | `app_task_logic_fsm_step` | 消费 PE3 发车键/K1 边沿事件；阵营以最新合法 0x104 为准（无则用 PE4 本地拨码）；蜂鸣器节奏；外部状态灯 PE1；发布 `hmi_bits` |
| `Task_HMI_Debug`（`HMI_Dbg`） | `LOW` = +1（1） | 50 ms | 512 / 2048 | `app_task_hmi_debug_step` | 显式驱动 D2（PA1）2 Hz 心跳；`bsp_i2c_recovery_check()` 可选检测；`#if APP_ENABLE_VOFA_STREAM` 时经 `bsp_uart3_write_justfloat()` 输出 10 通道 |

栈总计 `5120 words = 20480 bytes`，加上 7 个 TCB（`xTaskCreate` 动态分配，来自 `configTOTAL_HEAP_SIZE = 48*1024`）、空闲任务等，静态预算充足。`app_rtos_port.h` 中优先级宏在真实 FreeRTOS 下直接是 `tskIDLE_PRIORITY + n`。

### 2.1 各任务的确定性 step 核心

`USE_FREERTOS` 线程体只是 `vTaskDelayUntil(&last, pdMS_TO_TICKS(period))` + 调用同名 `step(now_ms)` + 记录栈水位。未定义 `USE_FREERTOS` 时线程体为空壳，测试/仿真直接按自己的虚拟毫秒时钟调用七个 `step()`。周期常量：Safety 10、Control 5、IMU 5、Comm_Rx 5、Comm_Tx 10、Logic 20、HMI_Debug 50。

### 2.2 关键数据流

- **控制量纲**：0x101 的 `vx/vy mm/s`、`wz mrad/s` 在 Task_Control 乘 `1e-3` 成 SI 后送 `chassis_ctrl_step()`；0x103 `accel_limit_dm_s2` 乘 `0.1` 得 m/s²；`pwm_out` 是 `%`（±100），除以 100 后写 BSP。0x102 仅作为里程计校正事件消费（`mecanum` 层 SI），应用层没有额外虚构“持续视觉外环”语义。
- **YAW_LOCK**：按 `protocol_types.h`，`YAW_LOCK` 是 **0x101 `ctrl_flags` bit1**；0x103 只提供 `target_yaw_mrad/max_pwm_pct/accel_limit_dm_s2/cmd_flags`。Task_Control 将最近合法 0x103 的目标航向/限幅/加速度与当前里程计融合航向送入控制器；`PROTO_CMD_FLAG_RESET_ODOM` 是 0x103 的 `cmd_flags bit0` 单次事件，由 Task_IMU_Odom 消费。
- **0x201/0x202/0x203/0x204**：全部经 `proto_can_pack_fb_*` 显式小端打包后交 `bsp_can1_send()`。0x201 坐标超界按 int16 二补码回绕，其余量饱和到 int16；0x204 `uptime_100ms = now_ms/100`。
- **VOFA+ 10 通道顺序**：`[目标轮速 FL,FR,RL,RR (rpm), 实测轮速 FL,FR,RL,RR (rpm), 航向角 (deg), 电池电压 (V)]`，44 字节 = 10×float32 小端 + `00 00 80 7F`。VOFA 仅调试，不参与任何安全判据。

### 2.3 蜂鸣器与状态灯

| 条件（优先级从高到低） | 蜂鸣器 | 外部状态灯 PE1 |
|---|---|---|
| `ESTOP_FAULT` 且故障含 `PROTO_FAULT_ESTOP` | 长鸣（`bsp_hmi_buzzer_play(1000,0,0)` 连续） | 2 Hz 闪烁（250 ms 翻转） |
| 故障含 `PROTO_FAULT_LOW_VOLT` | 欠压慢鸣：120 ms 短鸣、周期 1 s | 同上（状态为 `ESTOP_FAULT`） |
| 其它 `ESTOP_FAULT`（如仅锁存通信/IMU） | 长鸣 | 同上 |
| `STALL_PROTECT` | 保护提示：100 ms 短鸣、300 ms 周期 | 4 Hz 闪烁（125 ms 翻转） |
| `ARMED_RUN` | 强制静音（即使之前启动音/K1 自检音在响也立即停） | 常亮 |
| 首次 `BOOT_CHECK → SAFE_IDLE` | 启动提示音：80 ms 响/80 ms 停 ×2 | 按阵营：白常亮、红常灭 |
| 其它 `SAFE_IDLE` | 静音；K1 按下边沿仅在安全空闲时触发一次 60 ms 自检短鸣 | 按阵营 |
| `BOOT_CHECK` | 静音 | 按阵营 |

HMI 位：`hmi_bits.bit0=START_BTN` 为消抖后 PE3 电平；`bit1=TEAM_IS_WHITE`：收到过合法 0x104 后严格按 `team_color==2` 置 1、其余清 0，未收到过 0x104 时使用 PE4 本地拨码；`bit2=K1_PRESSED` 为消抖后 PA0 电平。PE3/K1 边沿只做本地诊断计数（`hmi_ui.start_event_count/k1_event_count`），**绝不绕过上位机 0x101.ENABLE + 新鲜心跳授权**。Task_HMI_Debug 在 `App_Init` 关闭 BSP 自动心跳后自行驱动 D2：`((now/250)&1)` → `bsp_hmi_set_d2()`，即 2 Hz 翻转。

## 3. 安全/执行状态机（`app_safety_fsm.c`）

状态码/故障位/掩码全部使用 `Protocol/protocol_types.h` 的 `PROTO_FSM_*`、`PROTO_FAULT_*`、`PROTO_STALL_*`，没有另造枚举。

| 场景 | 实际行为 |
|---|---|
| `BOOT_CHECK` | 每 10 ms 检查 BSP 句柄/电机已初始化且 PA15 `ODR` 为高；急停已有效或 3S 有效采样 `<10.5 V` → 立刻刹车并锁存进入 `ESTOP_FAULT`；ADC 尚未有效 → 保持 `BOOT_CHECK` 且刹车等待；通过后先到 `SAFE_IDLE`（不会直接跳 `ARMED_RUN`） |
| `SAFE_IDLE` | 每步 `bsp_motor_brake_all()`；无锁存故障、心跳新鲜且最新合法 0x101 含 `ENABLE` → `ARMED_RUN`；`ENABLE=0` 立即回 `SAFE_IDLE`、目标清零；无锁存故障时 `CLEAR_FAULT` 也会清空 `ctrl_flags` |
| `ARMED_RUN` | Task_Control 正常串级闭环；`motion.control_active && motion.stall_mask!=0` → `STALL_PROTECT`，置 `fault_bits.STALL_ANY` 与 `stall_mask`，`event_seq++`；控制器自身已把 PWM 降到 `CTRL_DEFAULT_STALL_DERATE_PCT=20%`，App 再做一次 ±0.20 duty 防御限幅 |
| `STALL_PROTECT` | 不直接刹车，继续以限矩输出运行检测器；控制器 `stall_mask` 变为 0（实测 `|rpm|>=15 rpm` 解除）且仍满足使能/心跳 → 自动回 `ARMED_RUN` 并清 `STALL_ANY/stall_mask`；这不算“锁存故障”，所以不需要 `CLEAR_FAULT`。若期间断链/失能/急停则按优先级落到对应安全态并清堵转位 |
| 心跳超时 | `(uint32_t)(now_ms - last_hb_ms) > 300` 严格大于：300 ms 不触发、301 ms 触发。首次超时清零 vx/vy/wz、清 `ENABLE`（不抹掉 `SOFT_ESTOP` 位）、锁存 `FAULT_HB_TIMEOUT`、FSM 内直接 `bsp_motor_brake_all()`、进入 `SAFE_IDLE`、`event_seq++`。`Task_Comm_Tx` 下一 10 ms 节拍看到 `event_seq` 变化立刻额外发 0x204（测试在安全 step 后同一时间戳直接调 TX 验证事件帧不依赖 50 ms 周期） |
| 硬件急停 | 消抖后 `hmi.estop_active`（PE0 常闭断开/断线为高）与最新 `SOFT_ESTOP` 任一有效 → 锁存 `FAULT_ESTOP`、`ESTOP_FAULT`、立即刹车、事件 0x204。BSP HMI 3 次一致消抖（10 ms 周期）使实际响应 20~30 ms。释放源后故障位仍锁存，必须显式清除 |
| 软件急停 | 合法 0x101 带 `PROTO_CTRL_SOFT_ESTOP` → 同上进入 `ESTOP_FAULT`；**不清除**最新 `ctrl_flags`。只要最新 0x101 仍带 `SOFT_ESTOP`，`CLEAR_FAULT` 判为无效并累计 `clear_rejected_count`。上位机须先发一条 `SOFT_ESTOP=0` 的新 0x101 撤销请求，再发带 `PROTO_CMD_FLAG_CLEAR_FAULT` 的 0x103，且心跳新鲜 |
| 3S 欠压 | BSP 以 16 点移动平均和内部滞回维护 `low_voltage`（`<10500 mV` 置位、`>10800 mV` 清除）。FSM 在 `valid && (vbat<10500mV || low_voltage)` 时锁存 `FAULT_LOW_VOLT`、进入 `ESTOP_FAULT`、立即刹车、事件 0x204。10.5~10.8 V 区间内 BSP 保持置位，`uv_recovered` 要求 `!low_voltage && vbat>10800mV`；源恢复后仍不复位，需新鲜心跳 + `CLEAR_FAULT` |
| `CLEAR_FAULT` | 每次 FSM step 原子取出单次事件；仅当 `hb_fresh && !hw_estop && !soft_estop` 才接受，否则丢弃并计 `clear_rejected_count`（不会排队到以后生效）。接受后逐个只清“源已消失”的锁存位：急停两源已撤销；欠压需 `uv_recovered`；心跳需新鲜；CAN/IMU 需当前源正常。无论如何强制 `ctrl_flags=0`、速度清零、回 `SAFE_IDLE`（若欠压/其它源仍在则留在对应故障态）；下一次 `ARMED_RUN` 必须等待**新的**合法 0x101 带 `ENABLE` |

**优先级**：锁存 `ESTOP|LOW_VOLT` → `ESTOP_FAULT`；否则锁存 `HB_TIMEOUT|CAN_ERR|IMU_ERR` → `SAFE_IDLE`（输出零）；否则 `stall_mask!=0` → `STALL_PROTECT`；否则 `ENABLE && hb_fresh && !hw_estop && !soft_estop` → `ARMED_RUN`；否则 `SAFE_IDLE`。

**协议中另外两个故障位的落地（实现有代码、主机集成测试未逐项注入）**：

- `PROTO_FAULT_CAN_ERR`：Task_Safety 检测 `bsp_can1_is_bus_off()`；每次进入 Bus-Off 计一次事件并立即尝试 `bsp_can1_recover_bus_off()`，失败时限速每 100 ms 重试。首次观察到事件即锁存 `CAN_ERR`（即使随后恢复成功），FSM 因锁存停止类故障回 `SAFE_IDLE` 刹车；恢复后源清除，仍需 `CLEAR_FAULT`。
- `PROTO_FAULT_IMU_ERR`：Task_IMU_Odom 在 IMU **曾经有效后**持续无效 `>500 ms` 置 `imu_fault`，FSM 锁存 `IMU_ERR` 并进 `SAFE_IDLE`；恢复有效样本后源清除，仍需 `CLEAR_FAULT`。若从未收到有效样本（例如未装 IMU 的台架），不立刻锁存，里程计自动降级为轮速航向，不阻断其它项目调试。

### 3.1 0x204 即时事件触发

- `app_safety_snapshot_t` 每次 `fsm_state/fault_bits/stall_mask/estop_active/sw_estop_active` 变化或接受 `CLEAR_FAULT` 时 `event_seq++`。
- Task_Logic_FSM 更新 `hmi_bits` 后，Task_Comm_Tx 把 `fsm_state | fault_bits<<8 | stall_mask<<16 | hmi_bits<<24` 与上次已发 0x204 比较。
- Task_Comm_Tx 在每次 10 ms 节拍判断 `event_seq` 或该签名是否变化，变化则立即发一帧 0x204（同时保留 50 ms 周期定时）；由此状态/故障/堵转/阵营变化都不会等下一个周期槽。测试 T04/T06/T07 验证了事件帧时间戳。

## 4. 共享黑板与临界区自检

- `app_shared_state.c` 内只有一个静态 `shared_internal_t`，**无 `malloc/free`、无递归锁、无阻塞 API**。所有 `app_shared_get_*` / `app_shared_set_*`、事件 take、指令 applier、诊断计数都在 `app_critical_enter()/app_critical_exit()` 内完成整块结构体拷贝或字段组更新。
- `app_rtos_port.h` 映射：`USE_FREERTOS` → `taskENTER_CRITICAL()/taskEXIT_CRITICAL()`（Cortex-M 端口自动保存/恢复 BASEPRI，支持嵌套）；裸机/桩构建 → `bsp_enter_critical()/bsp_exit_critical()`（真实 HAL 下保存/恢复 PRIMASK；stub 下空操作）。
- 主机指令 `0x101` applier 在同一临界区内一起更新 `cmd_base_vel`、`last_hb_ms`、`hb_seen`、`hb_frame_count`；FSM 一次 `app_shared_get_host()` 得到一致快照。电源快照把 `valid/vbat_mv/low_voltage` 一起拷贝；运动快照把 `control_active/stall_mask/...` 一起拷贝，避免半更新撕裂。
- `app_shared_take_*` 在同一临界区内读取值并清除 pending 标志，视觉事件/复位事件/清故障事件恰好消费一次。`app_shared_clear_motion_enable()` 与 `app_shared_force_disable_control()` 是 FSM 对共享指令快照的受控修改，同样整块加锁。
- 所有临界区只做固定上限的短拷贝/算术，无循环等待、无 Flash 写、无日志、无动态分配；`app_shared_get_all()`（诊断/测试用整板拷贝）也只是一次有界 `memcpy` 级别操作。任务各自拥有的控制器/里程计/Mahony/解析器状态只被本任务访问，不经黑板共享；它们的结果通过快照发布。
- BSP 内部的电机 CCR 对、CAN TX 队列/RX SPSC 环、USART1/3 环、HMI 状态、ADC 快照、I2C 统计各自已有 BSP 临界区/原子操作；App 不越过 BSP 修改这些内部状态。`App`/`Core` 未新增任何 HAL 强回调，因此不存在与 BSP 回调重复定义或 ISR 中调用非 FromISR API 的冲突。

**结论**：单生产者/多读者数据均以“整块不可撕裂快照”发布，多写者诊断计数只在临界区内递增；无数据竞争路径，无动态内存，无阻塞/无界临界区。App 层不直接开关全局中断；临界区嵌套顺序单一（App 临界区内不调用会进入 BSP 临界区的 BSP 函数）。

### 4.1 栈水位与运行期可观测性

- `App_GetStackWatermarks(uint32_t out[7])` 顺序：`Safety, Control, IMU_Odom, Comm_Rx, Comm_Tx, Logic_FSM, HMI_Debug`；真实 FreeRTOS 下每个任务线程体每轮用 `uxTaskGetStackHighWaterMark(NULL)` 取“历史最少剩余 words”写入（临界区保护），`App_Init` 清零。
- 当前无 FreeRTOS 的 stub/主机构建中该接口返回全 0（不存在 RTOS 任务栈），这不是“实测零消耗”。真实栈余量必须在上板运行 FreeRTOS 后读取；若某任务剩余过小再加栈，勿把建议栈深当实测结果。
- 动态堆预算：`configTOTAL_HEAP_SIZE=48 KiB`；7 任务栈 20 KiB，其余给 TCB/空闲任务等。未启用软件定时器（`configUSE_TIMERS=0`）以节省堆与任务数；若 CubeMX2 配置启用了额外中间件任务，需相应核算堆并避免动到控制任务优先级/栈。

## 5. CubeMX2 一键接入（5 步到 `.elf` 烧录）

当前仓库**没有** CubeMX2 生成的 HAL/FreeRTOS/CMSIS 源码，故 `arm-stub-debug/arm-stub-spi2` 是当前可真实编译验证的目标；`arm-cubemx-debug` 已预置并对接好，但需先完成以下 CubeMX2 生成才会有厂商源码可链接（否则配置阶段会以明确错误提示缺失固件目标，这是实际情况而非脚本故障）。

1. **CubeMX2 建立工程**：芯片 STM32F407VETx，工程路径指向本目录；按 `docs/02` 配置 HSE=8 MHz→168 MHz、TIM6 为 HAL timebase、FreeRTOS SysTick 1 kHz、NVIC 分组 4、SysTick/PendSV=15、所有启用外设抢占优先级在 5..15；按 BSP/README §3.1 配好 4 路 PWM、4 路编码器、USART2 WIT 或 SPI2 ICM、ADC1 5 通道 DMA、CAN1 1 Mbps（Normal、Prescaler=3、BS1=11、BS2=2、SJW=1）、USART1/3 DMA、I2C1；生成代码到本目录，得到 `cmake/stm32cubemx/CMakeLists.txt`、HAL/FreeRTOS/CMSIS 与 Cube 生成的 `Core/`。若生成器提示覆盖本仓库 `Core/Inc/FreeRTOSConfig.h` 或 `Core/Src/main.c`，保留本文档的配置值/`USER CODE` 区块（或使用生成器“保留用户代码/不覆盖”选项）。
2. **追加一行（唯一需要改生成根文件的地方）**：在 CubeMX2 生成的根 `CMakeLists.txt` **末尾**（`add_executable`/生成 target 已存在之后）加 `include(cmake/user_app.cmake)`。它不会改写 `cmake/stm32cubemx/`、启动文件或链接脚本；以后 CubeMX2 重新生成根文件时保留/重新追加这一行即可。
3. **确认 `USER CODE BEGIN 2` 的应用交接**：Cube 生成的 `main()` 应在 `HAL_Init()/SystemClock_Config()/MX_*_Init()` 之后调用本仓库 `App_Init` 与 `App_StartRTOS`。参考 `Core/Src/main.c`：
   ```c
   #include "app_entry.h"
   /* PV */ static bsp_handles_t s_app_handles;
   /* USER CODE BEGIN 2 */
   s_app_handles.htim_motor[0]=&htim9;  s_app_handles.htim_motor[1]=&htim12;
   s_app_handles.htim_motor[2]=&htim2;  s_app_handles.htim_motor[3]=&htim5;
   s_app_handles.htim_encoder[0]=&htim1; s_app_handles.htim_encoder[1]=&htim3;
   s_app_handles.htim_encoder[2]=&htim4; s_app_handles.htim_encoder[3]=&htim8;
   s_app_handles.huart_imu=&huart2; s_app_handles.hspi_imu=&hspi2;
   s_app_handles.hadc_power=&hadc1; s_app_handles.hcan=&hcan1;
   s_app_handles.huart_backup=&huart1; s_app_handles.huart_vofa=&huart3;
   s_app_handles.hi2c_hmi=&hi2c1;
   if (App_Init(&s_app_handles) != APP_OK) { Error_Handler(); }
   (void)App_StartRTOS();
   /* USER CODE END 2 */
   ```
   同时可在 CubeMX2 生成的 `Core/Src/stm32f4xx_it.c` 中 `DebugMon_Handler()` 的 `USER CODE BEGIN DebugMonitor_IRQn 0` 填入一行 `bsp_dwt_debugmon_handle();`（需 `#include "diag/bsp_dwt_diag.h"`），以启用脱机 Watchpoint 急刹与 `.noinit` 崩溃黑匣子；7 个任务的周期耗时已自动打点至全局 `g_dwt_prof[]`（或调用 `App_GetDwtProfile()`、`App_GetLastCrashBlackbox()` 获取）。
   注意：若 Cube 为 FreeRTOS 生成 CMSIS-RTOS 包装且同时启用其默认任务，请只保留一种调度入口——本架构的七个任务由 `App_StartRTOS()` 创建。不要在 Cube 的 EXTI0 等回调里重复定义 BSP 已提供的 HAL 强回调；若要加硬件 EXTI 立即急停 ISR，只调用 `...FromISR` 合法 API 或设置标志，控制保护仍由 `Task_Safety` 100 Hz 的 `bsp_hmi_poll()+FSM` 与 BSP 驱动主路径完成。
4. **命令行构建**：确保 `D:\STM32CubeCLT_1.22.0` 存在（或用 `-DARM_TOOLCHAIN_DIR=...`）；执行 `cmake --preset arm-cubemx-debug && cmake --build --preset arm-cubemx-debug`。Preset 定义 `USE_HAL_DRIVER=1`、`USE_FREERTOS=1`、`APP_BUILD_FIRMWARE_EXE=ON`，`cmake/user_app.cmake` 把 `chess_app`（含 Protocol/Control/BSP 对象库）链接到生成的固件 target，并在 POST_BUILD 自动生成 `.bin`、`.hex` 与 `arm-none-eabi-size` 输出（ELF 由链接器产生）。若 Cube 生成的可执行 target 不叫 `${CMAKE_PROJECT_NAME}`，额外传 `-DAPP_FIRMWARE_TARGET=<target>`。IMU 后端可在配置时改 `-DAPP_IMU_BACKEND=SPI2_ICM42688`。
5. **SWD 烧录**：用 VS Code 任务 `Flash: STM32_Programmer_CLI SWD program ELF + verify + reset`（或 `.bin @0x08000000` 模板；`.vscode/tasks.json` 还含 CMake Configure/Build、Python 协议测试、主机集成测试任务，兼容 STM32Cube for VS Code 的 CMakePresets 工作流），等价命令：
   ```powershell
   & 'D:\STM32CubeCLT_1.22.0\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe' `
     -c port=SWD mode=UR reset=HWrst `
     -w build\arm-cubemx-debug\chess_ec_firmware.elf -v -rst
   ```
   产物文件名以生成 target 实际名为准。**本机当前没有 ST-LINK/实车连接，也没有 CubeMX2 生成源码，因此 `.elf/.bin/.hex` 链接与 SWD 烧录只是预置模板，未实际执行/验收**；上车还需按 `docs/`/实物方案完成 ADC 分压比/电流、电机/编码器极性、WIT 量程与波特率、HMI 电平、SPI2 实际片选等标定复核。

### 5.1 CMake 文件结构

- `cmake/gcc-arm-none-eabi.cmake`：Generic/ARM 工具链，`CMAKE_TRY_COMPILE_TARGET_TYPE=STATIC_LIBRARY`，`-mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb`，自动寻找 `D:/STM32CubeCLT_1.22.0/GNU-tools-for-STM32/bin/arm-none-eabi-*` 或 PATH；设置 OBJCOPY/SIZE 供固件 POST_BUILD。
- `cmake/user_app.cmake`：定义 `chess_protocol`、`chess_control`、`chess_bsp`、`chess_app` 四个 OBJECT 库（+ stub 专用 `chess_core`），统一 `-std=c99 -Wall -Wextra -Werror -Wpedantic -fdata-sections -ffunction-sections -fno-common` 与选项宏；standalone 时聚合为 `libchess_ec_firmware.a`，在生成 root 中被 include 时自动 `target_link_libraries(${CMAKE_PROJECT_NAME} PRIVATE chess_app)`。
- `CMakeLists.txt`：本仓库独立静态核验入口（仅 `include(cmake/user_app.cmake)`）。未来 CubeMX2 改写根文件后以生成的文件为准，只需保留那一行 include。
- `CMakePresets.json`：`arm-stub-debug`（WIT_UART）、`arm-stub-spi2`（SPI2_ICM42688）、`arm-cubemx-debug`（`USE_HAL_DRIVER=1 -DUSE_FREERTOS=1`，输出 ELF/BIN/HEX/size）。前两个不定义 HAL/FreeRTOS 宏，不包含生成源码。

## 6. 已实测验证

环境：Windows 11；STM32CubeCLT 1.22.0（CMake 4.3.1、Ninja 1.13.2、arm-none-eabi-gcc 14.3.1）；Visual Studio 18 Community `vcvars64.bat` + Swift `clang-cl`。

1. `cmake --preset arm-stub-debug && cmake --build --preset arm-stub-debug`：Ninja 27 个编译步骤 + 归档，`-std=c99 -Wall -Wextra -Werror -Wpedantic -Og -g3` **0 warning / 0 error**，产出 `build/arm-stub-debug/libchess_ec_firmware.a`，`arm-none-eabi-ar t` 列出 26 个目标文件（Protocol 4 + Control 4 + BSP 13 含空桩 + App 4 + Core 1）。
2. `cmake --preset arm-stub-spi2 && cmake --build --preset arm-stub-spi2`：`APP_IMU_BACKEND=SPI2_ICM42688`、`BSP_IMU_BACKEND_SPI2_ICM42688=1` 全量 ARM 重编 **0 warning / 0 error**，产出 `build/arm-stub-spi2/libchess_ec_firmware.a`。
3. 主机集成测试（`pwsh -NoProfile -File App/tests/run_host_integration.ps1 -Backend ...`，`clang-cl /TC /std:c11 /W4 /WX /O2`，真实 Protocol/*.c + Control 4 文件 + BSP 除 `bsp_hal_stub.c` 外全部驱动 + App 4 文件 + `hal_fake.c` + 测试，**0 warning**）：
   - **WIT_UART**：8 组 / 8 通过 / 390 个检查点 / 0 失败。
   - **SPI2_ICM42688 + Mahony**：8 组 / 8 通过 / 416 个检查点 / 0 失败。
   - 覆盖：PA15 未高时停留 BOOT_CHECK；安全空闲刹车；本地 PE3/K1/PE4 消抖与上报；非法 DLC=7 的 0x101 及 0x102/0x103 不喂狗；0x104+0x101 使能进入 ARMED_RUN；真实 `bsp_can1_send()` 发出的 0x201/0x202/0x203/0x204 全部经 `proto_can_unpack_*` 解码核对（轮速、速度、里程计、电压、状态、HMI 位、uptime）；USART1 备用二进制帧解析；0x103 target_yaw/max_pwm/accel 与 0x101 `YAW_LOCK` 实际改变左右轮目标并受 65% 限幅；0x102 REL_ALIGN(+100,-50 mm,+20 mrad) 与 ABS_ODOM_RESET(500,-300 mm,250 mrad) 实际改变里程计和 flags；0x103 RESET_ODOM 清零；停喂后 300 ms 边界仍 RUN、301 ms 变 SAFE_IDLE+HB_TIMEOUT+四轮 BRAKE+当拍事件 0x204；单发 ENABLE 无法绕过锁存；心跳+CLEAR 后 SAFE_IDLE 且 flags 清零，仅 0x104 保持空闲，下一帧新 ENABLE 才恢复；FR 单轮堵转 125 ms 左右触发 STALL_PROTECT、PWM≤20%、stall_mask=FR、STALL_ANY、即时事件帧，放开后自动回 ARMED_RUN；PE0 硬件急停 20~30 ms 消抖后刹车锁存、急停期间 CLEAR 被拒、释放后仍需显式 CLEAR；软件 SOFT_ESTOP 锁存、带 SOFT_ESTOP 时 CLEAR 被拒、撤销后再 CLEAR；10.4 V 欠压立即刹停、10.65 V 滞回保持、10.9 V 源恢复不自动清位、显式 CLEAR 后恢复；VOFA+ 单帧 44 字节与 `proto_vofa_pack()` 逐字节一致（含 10 个 float32 与 `00 00 80 7F` 帧尾）；SPI2 构建另外验证 ICM-42688-P 寄存器初始化/18 字节 DMA 突发、16 样本零偏标定、静止 +0.0202 rad/s 偏置被补偿到 ~0、注入 +235 LSB 后 `yaw_rate≈0.250 rad/s` 且 200 ms 积分 yaw≈0.050 rad、Mahony 航向进入里程计与 0x201/0x202，VOFA 航向通道随融合角变化。

> 上述为**主机 HAL 边界替身 + ARM 静态编译**证据，不等于真实 HAL 链接、真实 FreeRTOS 调度时序、真实 CAN 收发器/电机/IMU 电气验证；`arm-cubemx-debug` 与烧录任务需在 CubeMX2 产物和实车到位后执行。未进行任何提交/推送。
