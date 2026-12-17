# BSP 板级驱动层（DevEBox STM32F407VET6 M 版 / HSE = 8 MHz）

本目录只依赖 `BSP/bsp_hal_port.h` 暴露的 HAL 接口；业务层（App/Control/Protocol）与
CubeMX2 生成的 `Core/` 代码均不被 BSP 反向包含。所有实板引脚、时钟树、电机/编码器参数
集中在 `BSP/bsp_board.h`，与 `docs/01-电控总体架构规划.md` 第 4 节逐项对应（44 个业务网络，零复用冲突）。

## 1. 目录与模块

| 路径 | 职责 | 关键 API |
|---|---|---|
| `bsp_board.h/.c` | 引脚/时钟/机械参数、`bsp_handles_t`、整板初始化 | `BSP_Board_Init()`, `bsp_board_bind_handles()`, `bsp_board_init_all()` |
| `bsp_hal_port.h/.c` | HAL 兼容端口（真实 HAL / 编译桩二选一）、临界区、微秒延时 | `bsp_enter_critical()`, `bsp_delay_us()` |
| `bsp_hal_stub.c` | 仅在未定义 `USE_HAL_DRIVER` 时生效的最小 HAL 桩实现 | 不参与真实固件链接 |
| `motor_driver/bsp_motor_at8236.*` | 4 轮 × AT8236 双 PWM 20 kHz：正反转/主动刹车/滑行 | `bsp_motor_init()`, `bsp_motor_set_duty()`, `bsp_motor_brake_all()`, `bsp_motor_coast_all()` |
| `encoder/bsp_encoder.*` | TIM1/3/4/8 四路硬件正交编码器 4×，1320 counts/rev | `bsp_encoder_init()`, `bsp_encoder_update()`, `bsp_encoder_update_all()`, `bsp_encoder_get_wheel()` |
| `imu/bsp_imu.*` | IMU 统一接口与编译期后端分派 | `bsp_imu_init()`, `bsp_imu_read()`, `bsp_imu_backend_selected()` |
| `imu/bsp_imu_wit_uart.c` | 后端 A：WT901C/HWT101 USART2 DMA+IDLE，11 字节帧 + 校验 + 重同步 | 内部经公共 UART 回调驱动 |
| `imu/bsp_imu_spi2_raw.c` | 后端 B：ICM-42688-P SPI2 + PE2 EXTI 1 kHz DMA 采集 | `WHO_AM_I=0x47` 校验、SI 换算 |
| `power_adc/bsp_power_adc.*` | ADC1 DMA 5 通道：3S 电压滤波/欠压滞回 + 4 路电流钩子 | `bsp_power_adc_init()`, `bsp_power_adc_get()`, `bsp_power_adc_set_calibration()` |
| `comm_hal/bsp_can1.*` | CAN1 1 Mbps 校验/滤波/非阻塞 TX 队列/无锁 RX 环/Bus-Off 监测 | `bsp_can1_init()`, `bsp_can1_send()`, `bsp_can1_receive()`, `bsp_can1_get_stats()`, `bsp_can1_recover_bus_off()` |
| `comm_hal/bsp_uart_comm.*` | USART1 DMA+IDLE 接收环、USART3 非阻塞 DMA 发送 + JustFloat | `bsp_uart_comm_init()`, `bsp_uart1_read()`, `bsp_uart3_write_justfloat()` |
| `hmi/bsp_hmi.*` | W25Q16 禁用、D2/K1、急停/发车/拨码、蜂鸣器状态机、状态灯 | `bsp_hmi_init()`, `bsp_hmi_poll()`, `bsp_hmi_take_start_event()`, `bsp_hmi_buzzer_play()` |
| `hmi/bsp_i2c_recovery.*` | I2C1 PB6/PB7 9-SCL + STOP + HAL_I2C_Init 死锁恢复 | `bsp_i2c_recovery_init()`, `bsp_i2c_recovery_check()`, `bsp_i2c_recovery_run()` |
| `diag/bsp_dwt_diag.*` | 零 `printf` DWT 周期剖析、写监视点 (`0x6`) 与 `.noinit` 崩溃黑匣子 | `bsp_dwt_init()`, `BSP_DWT_PROFILE()`, `bsp_dwt_watch_set()`, `bsp_dwt_debugmon_handle()` |

轮序全局统一：`BSP_WHEEL_FL=0, FR=1, RL=2, RR=3`，与 `Protocol/protocol_types.h` 的 `PROTO_STALL_*` / `proto_fb_wheel_rpm_t` 一致。

## 2. 两种编译模式

```powershell
# 真实固件：Core 引入 STM32CubeF4 HAL 源码后，工程全局定义 USE_HAL_DRIVER，并加入 Core/Inc 头文件路径
# 独立静态编译核验（本仓库当前 Core/ 尚无 HAL 源码时）：
arm-none-eabi-gcc -mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard `
  -std=c99 -Wall -Wextra -Werror -pedantic -IBSP -IProtocol -c BSP\<...>.c
```

- 定义 `USE_HAL_DRIVER`：`bsp_hal_port.h` 直接 `#include "stm32f4xx_hal.h"`，全部调用标准 STM32F4 HAL API，`bsp_hal_stub.c` 不生成任何实现。
- 未定义时：仅使用 `bsp_hal_stub.c` 中的同名同签名桩完成零警告静态编译与宿主逻辑自测。

IMU 后端一键切换（二选一，默认 A）：

```text
后端 A（成品 WT901C/HWT101）：默认，无需 -D；或 -DBSP_IMU_BACKEND_WIT_UART=1 -DBSP_IMU_BACKEND_SPI2_ICM42688=0
后端 B（裸芯 ICM-42688-P）  ：-DBSP_IMU_BACKEND_WIT_UART=0 -DBSP_IMU_BACKEND_SPI2_ICM42688=1
```

## 3. App/Core 句柄注入

```c
#include "bsp_board.h"

static bsp_handles_t s_bsp;
/* App 初始化完 MX_* 后： */
s_bsp.htim_motor[0] = &htim9;   /* FL */
s_bsp.htim_motor[1] = &htim12;  /* FR */
s_bsp.htim_motor[2] = &htim2;   /* RL */
s_bsp.htim_motor[3] = &htim5;   /* RR */
s_bsp.htim_encoder[0] = &htim1; /* FL */
s_bsp.htim_encoder[1] = &htim3; /* FR */
s_bsp.htim_encoder[2] = &htim4; /* RL */
s_bsp.htim_encoder[3] = &htim8; /* RR */
s_bsp.huart_imu    = &huart2;   /* 后端 A 必填 */
s_bsp.hspi_imu     = &hspi2;    /* 后端 B 必填 */
s_bsp.hadc_power   = &hadc1;
s_bsp.hcan         = &hcan1;
s_bsp.huart_backup = &huart1;
s_bsp.huart_vofa   = &huart3;
s_bsp.hi2c_hmi     = &hi2c1;

bsp_status_t st = bsp_board_init_all(&s_bsp); /* 失败返回首个错误码，已启动电机输出会被置 0/0 */
```

也可按需单独调用各模块 `bsp_*_init(const bsp_handles_t *)`；首次调用任何模块前建议先 `BSP_Board_Init()`（第一步即拉高 PA15 禁用 W25Q16）。

### 3.1 CubeMX2 / CubeF4 侧必须满足的配置

| 外设 | 配置要点 |
|---|---|
| RCC | HSE Crystal/Ceramic 8 MHz；PLLM=8, PLLN=336, PLLP=2, PLLQ=7；SYSCLK/HCLK=168 MHz，APB1=42 MHz，APB2=84 MHz。`HAL_RCC_GetPCLK1Freq()` 必须返回 42 MHz，否则 CAN 驱动初始化直接返回 `BSP_ERR_CONFIG`。 |
| TIM9 | CH1=PE5, CH2=PE6，AF 复用；PSC=0，ARR=8399，PWM Mode1，输出高有效。驱动启动两路 PWM 并动态读取 ARR。 |
| TIM12 | CH1=PB14, CH2=PB15；PSC=0，ARR=4199。 |
| TIM2 | CH3=PB10, CH4=PB11（仅 CH3/CH4）；PSC=0，ARR=4199。 |
| TIM5 | CH3=PA2, CH4=PA3；PSC=0，ARR=4199。 |
| TIM1/3/4/8 | 编码器模式 TI1+TI2 四倍频（Encoder Mode 3）；ARR=0xFFFF（驱动初始化再次强制写入并校验）；输入滤波按霍尔频率配置。引脚：TIM1 PE9/PE11、TIM3 PA6/PA7、TIM4 PD12/PD13、TIM8 PC6/PC7。 |
| USART2 | 异步，波特率与 WT901C/HWT101 出厂/设定值一致；仅 RX(PD6) 需 DMA：**DMA Circular**，使能 USART2 全局中断、DMA 流中断、USART2_RX 的 DMA 请求。驱动使用 `HAL_UARTEx_ReceiveToIdle_DMA`，保留 HT/TC 中断。 |
| SPI2 | Master，Full-Duplex 2-Lines，8-bit，CPOL=Low，CPHA=1Edge，NSS=Software，MSB first，Prescaler 2（21 MHz）或 4（10.5 MHz）；TX/RX 各一 DMA 流 **Normal** 模式并使能中断；PB13 SCK / PC2 MISO / PC3 MOSI。PB12 CS 由 BSP 配置为推挽输出；PE2 配置 EXTI **上升沿**、内部下拉或外部下拉，使能 EXTI2_IRQn。`hspi->Init` 字段由驱动校验，DMA 句柄必须非空。 |
| ADC1 | 12-bit 右对齐，连续扫描 5 个规则通道，Rank 顺序严格为：**IN10(PC0) 电池 → IN11(PC1) → IN14(PC4) → IN15(PC5) → IN8(PB0)**；DMA2 循环模式、半字/字对齐按 Cube 默认（驱动缓冲为 `uint32_t[5]`，取低 12 位）；使能 ADC1_2_IRQn 与 DMA 流中断。`__HAL_LINKDMA` 必须在 MspInit 完成使 `hadc->DMA_Handle != NULL`。 |
| CAN1 | Normal 模式，Prescaler=3，SJW=1TQ，BS1=11TQ，BS2=2TQ；使能 CAN1_RX0_IRQn 与 CAN1_SCE_IRQn（以及 CAN1_TX_IRQn 若 Cube 分配，驱动仅用通知回调）。硬件滤波器 Bank0 由 `bsp_can1_init()` 配置为只放行标准数据帧 0x100~0x10F 到 FIFO0，Cube 侧不要把 Bank0 复作他用。 |
| USART1 | PA9 TX / PA10 RX，460800 或 921600 bps；DMA RX **Circular** + USART1 全局中断 + DMA 流中断。 |
| USART3 | PD8 TX / PD9 RX，VOFA+ 波特率；DMA TX **Normal** + USART3 全局中断 + DMA 流中断。 |
| I2C1 | PB6 SCL / PB7 SDA AF 开漏，外部 2.2k~4.7k 上拉；`HAL_I2C_MspInit` 必须配置 PB6/PB7 复用与时钟，因为恢复流程在 `HAL_I2C_DeInit()` 后会调用 `HAL_I2C_Init()` 依赖 MspInit 重建引脚。 |

> HMI 引脚（PA0/PA1/PE0/PE1/PE3/PE4/PB1）与 PA15 W25Q16 片选均由 BSP 自己初始化；CubeMX2 不要把它们分配给其它外设。PA13/PA14 保持 SWD，不被 BSP 或任何外设占用。

### 3.2 HAL 回调归属（App/Core 不要重复定义）

以下 HAL 弱回调由 BSP 提供强定义；App/Core 中再次定义会导致链接重复符号：

- `HAL_CAN_TxMailbox0/1/2CompleteCallback`、`HAL_CAN_RxFifo0MsgPendingCallback`、`HAL_CAN_RxFifo0FullCallback`、`HAL_CAN_ErrorCallback`
- `HAL_UARTEx_RxEventCallback`、`HAL_UART_TxCpltCallback`、`HAL_UART_ErrorCallback`（在 `bsp_uart_comm.c` 内按 `Instance` 分派 USART1/USART3，USART2 转发给 IMU 维特后端）
- `HAL_SPI_TxRxCpltCallback`、`HAL_SPI_ErrorCallback`、`HAL_GPIO_EXTI_Callback`（`bsp_imu_spi2_raw.c`）
- `HAL_ADC_ConvCpltCallback`（`bsp_power_adc.c`）

其他必需中断入口 `CAN1_RX0_IRQHandler`、`CAN1_SCE_IRQHandler`、`USARTx_IRQHandler`、`DMAx_Streamx_IRQHandler`、`EXTI2_IRQHandler`、`ADC1_2_IRQHandler` 以及 `HAL_*_MspInit` 由 Core 的启动/中断文件提供。

## 4. 关键行为与标定参数

### 电机 AT8236
- `duty_norm > 0`：IN1=PWM、IN2=0；`< 0`：IN1=0、IN2=PWM；`brake`：IN1=IN2=CCR(ARR+1)=100%；`coast`：0/0。
- 100% 刻度 = `ARR + 1`；每次调用动态读取 `htim->Instance->ARR`。
- 输入 `±Inf` 饱和到 `±1.0f`；`NaN` 使该轮立即 0/0 并返回 `BSP_ERR_RANGE`。
- 单轮极性宏：`BSP_MOTOR_FL_DIR_INVERT` … `BSP_MOTOR_RR_DIR_INVERT`（默认 0，置 1 对 duty 取反）。
- 句柄 `Instance` 必须与轮序表一致（FL=TIM9、FR=TIM12、RL=TIM2、RR=TIM5），否则 `BSP_ERR_CONFIG`。

### 编码器
- 差值严格按 `(int16_t)(uint16_t)(now - prev)`，支持 0xFFFF↔0x0000 双向回绕。
- `1320 counts/rev`（`BSP_ENCODER_PPR=11`、`BSP_ENCODER_QUAD=4`、`BSP_ENCODER_GEAR_RATIO=30`）。
- 单轮极性宏：`BSP_ENCODER_xx_DIR_INVERT`（默认 0）；`rpm = delta / 1320 × 60 / dt`，`ω = rpm × 2π / 60`；`dt_s` 非法时仍更新计数但速度置 0 并返回 `BSP_ERR_RANGE`。

### IMU
- 后端 A 输出 `roll/pitch/yaw`（由 0x53 帧 int16 × π/32768 直接得 rad）、`gx/gy/gz`、`ax/ay/az`。量程宏 `BSP_WIT_ACCEL_FULL_SCALE_G=16.0f`、`BSP_WIT_GYRO_FULL_SCALE_DPS=2000.0f`（若模块为 ±400°/s 版本改为 400.0f）。`valid=1` 要求已收到 0x53 与 0x52 且两者年龄均 ≤ `BSP_IMU_WIT_STALE_MS`（默认 300 ms，兼容出厂 10 Hz 回传；若模块设定更高回传率可下调）。校验和失败/重同步/总线错误累计到 `err_cnt`。USART2 RX DMA 缓冲 256 字节（`BSP_WIT_DMA_BUF_SIZE`），**必须保留 DMA HT/TC 中断**。
- 后端 B 初始化为 Bank0：ODR 1 kHz；Gyro ±2000 dps（`BSP_ICM_GYRO_FS_SEL=0`，16.4 LSB/dps）；Accel ±16 g（`BSP_ICM_ACCEL_FS_SEL=0`，2048 LSB/g）；`PWR_MGMT0=0x0F`（LN/LN）；`INT_CONFIG=0x07`（INT1 脉冲/推挽/高有效）；`INT_CONFIG1=0x00`；`INT_SOURCE0=0x08`（UI_DRDY→INT1）。若修改 FS_SEL 宏，需同步调整 `BSP_ICM_ACCEL_LSB_PER_G` / `BSP_ICM_GYRO_LSB_PER_DPS`。`yaw_rad/pitch_rad/roll_rad` 恒为 0，交由 `Control/estimator/attitude_mahony` 用六轴数据解算；`valid=1` 要求已采样且样本年龄 ≤ `BSP_IMU_SPI2_STALE_MS`（默认 50 ms）。

### 电源 ADC
- 默认标定：`VREF=3300 mV`，电池分压比 `5.7`（对应 `docs/02` 与实物方案的 `47kΩ / 10kΩ` 分压电阻，支持编译期覆写 `BSP_POWER_VBAT_DIVIDER_DEFAULT`），移动平均窗口 16 点；**实际分压电阻公差或精密校准请调用 `bsp_power_adc_set_calibration(vref_mv, divider_ratio)`**。
- 欠压滞回：`vbat_mv < 10500` 置 `low_voltage=1`；`> 10800` 清 0；中间保持。
- 4 路电流为预留钩子，默认 `zero_mv=1650.0f`、`amps_per_volt=1.0f` 仅为占位，务必按实际采样电阻/运放增益用 `bsp_power_adc_set_current_calibration(ch, zero_mv, amps_per_volt)` 标定；`currents_a[0..3]` 对应 FL/FR/RL/RR。

### CAN1
- 位时序校验见 `bsp_can1_validate_bitrate()`；结果 `measured_bitrate_bps=1000000`。
- 硬件滤波器 Bank0 (32-bit mask)：`FilterIdHigh=0x2000`，`FilterMaskIdHigh=0xFE00`，`FilterIdLow=0x0000`，`FilterMaskIdLow=0x0006` → 仅 STID=0x100~0x10F 的标准数据帧进入 FIFO0（IDE/RTR 位位于低半字）；软件再复核 IDE/RTR/DLC。
- TX 软件队列 32 帧（2 的幂次宏 `BSP_CAN1_TX_QUEUE_LEN`）；`bsp_can1_send()` 入队后立即尝试填充空闲 Tx Mailbox，3 个邮箱全满时帧保留在软件队列并在 `HAL_CAN_TxMailboxXCompleteCallback` 自动续发；软件队列满返回 `BSP_ERR_FULL` 并累加 `tx_dropped`。
- RX 环 64 帧（`BSP_CAN1_RX_RING_LEN`），单生产者（FIFO0 中断）单消费者（`Task_Comm_Rx` 调用 `bsp_can1_receive()`），`__atomic` acquire/release 无锁；满则丢帧计 `rx_dropped`。
- 错误统计 EWG/EPV/BOF/RX FIFO0 overrun；`bsp_can1_is_bus_off()` 反映锁存或 HAL 错误码 BOF；`bsp_can1_recover_bus_off()` 执行 `HAL_CAN_Stop(READY) → HAL_CAN_ResetError → HAL_CAN_Start → 重新激活通知`，成功后清锁存。官方 HAL 的 Start 只接受 READY 状态，仅 ResetError 不会把 LISTENING 复位。

### UART 通信
- USART1：DMA Circular + IDLE，RX 环 512 字节（`BSP_UART1_RX_RING_LEN`），保留 HT/TC 中断；`bsp_uart1_read()` 内部先做 DMA 位置轮询，也可在任务中周期调用 `bsp_uart1_poll()`。
- USART3：TX 环 1024 字节（`BSP_UART3_TX_RING_LEN`），`bsp_uart3_write()` 整帧入队或整帧拒绝（`BSP_ERR_FULL`），`HAL_UART_TxCpltCallback` 自动分段续发（处理环回绕）；`bsp_uart3_write_justfloat(values, count)` 最多 32 通道，输出小端 float32 + `00 00 80 7F`。

### HMI
- `BSP_Board_Init()` / `bsp_hmi_init()` 第一条有效动作：使能 GPIOA 时钟，先置 ODR 高再把 PA15 配为推挽输出（W25Q16 禁用）。STM32F4 没有 F1 风格的 AFIO SWJ 重映射宏，直接重配 PA15 的 MODER 为通用输出即可释放复位默认的 JTDI 功能，PA13/PA14 的 SWD 不受影响。初始化时先写 ODR 再配输出模式，避免低电平毛刺。
- D2：低电平点亮；初始化后默认灭，`bsp_hmi_poll()` 每 250 ms 翻转形成 2 Hz 心跳；`bsp_hmi_set_d2()` 可手动控制并关闭自动心跳。
- 输入消抖：连续 3 次（`BSP_HMI_DEBOUNCE_SAMPLES`）一致才翻转稳定值；首次采样直接进入稳定态；按下边沿锁存到事件标志供 `take_*_event()` 单次消费。建议安全任务 10 ms 周期调用 `bsp_hmi_poll()`。
- 急停 PE0：默认 `BSP_ESTOP_NORMALLY_CLOSED=1` → 常闭触点接 GND + 内部上拉，断开/断线为高电平 = 急停有效（故障安全）。常开触点场景置 0。
- 发车键 PE3：默认低有效（`BSP_START_BTN_ACTIVE_HIGH=0`，内部上拉）；可置 1 切极性（内部下拉）。
- 阵营拨码 PE4：默认高=白方，低=红方（内部下拉）；`bsp_hmi_get_team()` 实时读取。
- 蜂鸣器 PB1：默认高电平鸣响（`BSP_BUZZER_ACTIVE_HIGH=1`）；`bsp_hmi_buzzer_play(on_ms, off_ms, count)` 非阻塞状态机由 `bsp_hmi_poll()` 推进，`count=0` 持续鸣响，`on_ms=0` 或 `stop()` 立即停止。
- 状态灯 PE1：默认高电平点亮（`BSP_STATUS_LED_ACTIVE_HIGH=1`）。

### I2C1 恢复
- `bsp_i2c_recovery_check()`：SDA 或 SCL 为低时自动进入恢复；空闲直接返回 `BSP_OK`。
- 恢复流程：`HAL_I2C_DeInit` → PB6/PB7 改开漏 GPIO → 释放两线 → 最多 9 个 SCL 脉冲（每拍后查 SDA，高电平提前结束）→ STOP → 检查两线为高 → `HAL_I2C_Init`（依赖 Core 的 MspInit 恢复 AF）→ 成功后累计 `recover_success`。9 拍后仍被拉死返回 `BSP_ERR_TIMEOUT` 并置 `recover_failed`（外设仍已重建）。
- 时序半周期 5 µs（约 100 kHz），使用 DWT 忙等；仅可在任务上下文调用。

### DWT 性能剖析与硬件 Watchpoint 黑匣子
- `BSP_Board_Init()` 自动调用 `bsp_dwt_init()` 开启 `CoreDebug->DEMCR.TRCENA` 与 `DWT->CYCCNT`（与 `bsp_delay_us()` 共用同一计数器，启动后绝不再清零 `CYCCNT`）。
- `g_dwt_prof[BSP_DWT_SLOT_COUNT]` 全程零 `printf`，可直接加入 VS Code Live Watch 查看 7 个任务与自定义槽位的 `last_us / max_us / overrun_count`，或用 `bsp_dwt_format_prof_csv()` 在低优先级任务输出标准 CSV。
- `bsp_dwt_watch_set()` 严格使用 ARMv7-M `0x6`（仅写触发，区别于 `0x5` 读触发）并按 2 的幂次设置 `MASKn` 与地址对齐；脱机状态下把 `bsp_dwt_debugmon_handle()` 放入 `stm32f4xx_it.c` 的 `DebugMon_Handler()` 内，触发时先急刹四轮再把 `PSP` 现场 `PC/LR` 与匹配比较器写入 `.noinit` 区 `g_dwt_blackbox`（带校验和），复位后可用 `arm-none-eabi-addr2line` 精确定位踩内存源码行。

## 5. 本地验证证据（本仓库）

- 13 个 `.c` 文件在 `arm-none-eabi-gcc 14.3.1`、`-mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard -std=c99 -Wall -Wextra -Werror -pedantic` 下，WIT 后端与 SPI2/ICM-42688 后端两种宏组合均 **0 warning / 0 error**；目标文件输出到系统临时目录，不污染工作区。
- 另用 ST 官方 `stm32f4xx-hal-driver` 头文件（`-DUSE_HAL_DRIVER -DSTM32F407xx`，临时最小 `stm32f4xx_hal_conf.h` + CMSIS 5.9 Core + CMSIS device F4 头文件）在同样严格告警等级下编译全部 13 个 `.c`，两种 IMU 后端均为 **0 warning / 0 error**：确认真实 HAL 分支的类型、宏、函数签名可用（并据此移除了 F1 专用的 AFIO SWJ 宏与 F4 不存在的 ADC 软件校准调用）。
- 引脚脚本核对：`bsp_board.h` 44 个业务网络的端口/引脚号与位号、8 个定时器的 TIM/CH 与 ARR 全部匹配规划第 4 节；44 个网络互不重复；未出现 W25Q16 其余占用网络、SD 卡座网络或 BOOT1 引脚的任何代码引用。
- 宿主侧用同一套 BSP 源码 + HAL 桩（Clang 21，`-std=c99 -Wall -Wextra -Werror -pedantic`）执行了逻辑测试：HMI 消抖/心跳/蜂鸣器/阵营/事件，电机 8 路 CCR 与刹车/滑行/NaN/动态 ARR，编码器双向回绕与 RPM/rad/s，维特帧解析/拆包/重同步/坏校验/超时，ADC 电压换算/移动平均/欠压滞回/电流钩子，CAN 位时序校验与发送统计，USART3 JustFloat 打包/回绕分段/队列满拒绝，I2C 9-SCL 计数与恢复统计，全部通过。

> 限制说明：以上为静态编译与桩环境逻辑验证，不等同于真实 HAL 链接、真实硬件时序或整车功能验收。`Core/` 尚未包含 CubeMX2 生成的 HAL 源码、`stm32f4xx_hal_conf.h`、MSP/NVIC 初始化，正式固件链接与上电时序需待其到位后复核；ADC 分压比、各路电流标定、电机/编码器方向极性、维特模块实际量程与波特率、实板 HMI 电平极性均需上车实测后通过宏或运行期标定接口确认。
