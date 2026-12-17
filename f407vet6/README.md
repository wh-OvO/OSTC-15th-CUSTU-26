# f407vet6 — STM32CubeMX 1 v6.12.1 既有工程（已接入 App 并产出固件）

本目录是用户用 **STM32CubeMX 1 v6.12.1** 在原有工程上修复 `.ioc` 后生成的真实工程（不是另起新工程）。2026-12-17 已安装 `STM32Cube_FW_F4 V1.28.3`、生成 HAL+CMSIS 工程、接入本仓库 `App/BSP/Control/Protocol` 与 FreeRTOS 内核，并成功链接输出真实固件。

> **当前边界**：已通过 `arm-none-eabi-gcc` 编译/链接、ELF 向量表/内存布局检查与主机回归测试；**尚未 SWD 烧录、未上实车、未做电气/传感器标定**。硬件包位置：`C:\Users\Lenovo\STM32Cube\Repository\STM32Cube_FW_F4_V1.28.3`。

## 1. 文件与用途

| 文件 | 默认 IMU 后端 | 说明 |
|---|---|---|
| `f407vet6.ioc` | `WIT_UART`（默认，`App`/`BSP` 默认宏） | 成品维特 UART IMU（USART2 RX DMA）+ VOFA+（USART3 TX DMA）。**当前已生成并编出固件的是这个**。 |
| `f407vet6_spi2.ioc` | `SPI2_ICM42688` | 裸芯 ICM-42688-P 变体：SPI2 RX/TX DMA + PE2 EXTI2；**不含 USART3 TX DMA**（DMA1 Stream3/4 已被 SPI2 占满，不能与 USART3 TX DMA 并存）。尚未重新生成/接入该变体。 |

生成产物：`Core/`（CubeMX 生成的 HAL 初始化/中断）、`Drivers/`（HAL+CMSIS）、`cmake/stm32cubemx/`、`startup_stm32f407xx.s`、`STM32F407VETx_FLASH.ld`、`CMakeLists.txt`、`CMakePresets.json`、`.mxproject`。

## 2. `.ioc` 已修复并验证的配置

- **芯片/工具链**：STM32F407VET6 LQFP100，CubeMX 6.12.1，`ProjectManager.TargetToolchain=CMake`。
- **RCC**：HSE 8MHz 外部晶振 → PLLM=8, PLLN=336, PLLP=/2, PLLQ=7 → SYSCLK/HCLK=168MHz，APB1=42MHz（Timer 84MHz），APB2=84MHz（Timer 168MHz），48MHz 域=48MHz；SYS=Serial Wire，Timebase=TIM6。
- **CAN1**：已从错误的 PA11/PA12 改为 **PD0=CAN1_RX / PD1=CAN1_TX**；Normal、`Prescaler=3, BS1=CAN_BS1_11TQ, BS2=CAN_BS2_2TQ, SJW=CAN_SJW_1TQ`、ABOM/NART 使能 → `CalculateBaudRate=1000000`；NVIC CAN RX0=6、TX=7、SCE=7。
- **编码器**：TIM1(PE9/PE11 FL)、TIM3(PA6/PA7 FR)、TIM4(PD12/PD13 RL)、TIM8(PC6/PC7 RR) 均 `Encoder_Interface`、`TIM_ENCODERMODE_TI12`、PSC=0、ARR=65535；错误的时钟源虚拟引脚已删除。
- **电机 PWM**：TIM9(PE5/PE6 FL) ARR=8399；TIM12(PB14/PB15 FR) ARR=4199；TIM2(PB10/PB11 RL) ARR=4199；TIM5(PA2/PA3 RR) ARR=4199（补上了原缺失的 TIM5 Period）；PWM1/高有效，ARR 预装载开启。
- **ADC1**：IN10(PC0 电压)→IN11(PC1)→IN14(PC4)→IN15(PC5)→IN8(PB0) 共 5 通道；12-bit 右对齐、扫描/连续/DMA 连续请求使能、`ClockPrescaler=ADC_CLOCK_SYNC_PCLK_DIV4`（21MHz，避免 /2=42MHz 超 36MHz 上限）、480 cycles；DMA2 Stream0 Circular Word/Word；`ADC_IRQn=8`、`DMA2_Stream0_IRQn=8`（F407 向量名是 `ADC_IRQn`）。
- **USART1**：PA9/PA10，460800，RX DMA2 Stream2 Circular，TX 非 DMA；`USART1_IRQn=7`、`DMA2_Stream2_IRQn=7`。
- **USART2**：PD5/PD6，115200，RX DMA1 Stream5 Circular；`USART2_IRQn=6`、`DMA1_Stream5_IRQn=6`。
- **USART3**：PD8/PD9，460800，TX DMA1 Stream3 Normal；`USART3_IRQn=8`、`DMA1_Stream3_IRQn=7`。
- **SPI2**：PB13/PC2/PC3，Master Full-Duplex 2-lines、8-bit、CPOL Low、CPHA 1Edge、NSS Soft、MSB first、CRC 关、/8=5.25MHz（当前主工程未占用 SPI2 DMA）。PE2 INT1：`GPIO_MODE_IT_RISING` + 内部下拉 + `EXTI2_IRQn=6`；PB12 软件 CS 由 BSP 初始化。
- **I2C1**：PB6/PB7 Fast Mode 400k（外部强上拉）。
- **NVIC**：PriorityGroup=4；所有 RTOS 可调用中断抢占优先级 6/7/8（≥5），TIM6=15、SysTick=15、PendSV=15；未启用 EXTI0/PE0 中断（急停由 Task_Safety 轮询 PE0）。
- **NVIC 行格式注意**：CubeMX 6.12.1 会把 NVIC 多布尔字段规范化为 9 段；不要手工给 `NVIC.*_IRQn` 追加字段（已验证 CubeMX 往返哈希一致：主 ioc `01BA2E87…37C4C37C`，SPI2 ioc `6979244B…CA710`）。

## 3. 已完成的固件接入（2026-12-17）

### 3.1 构建入口与链接
- 仓库根 `CMakeLists.txt`：`APP_BUILD_FIRMWARE_EXE=ON` 时 `add_subdirectory(f407vet6 firmware)`；否则仍是独立 stub 归档验证路径。
- `f407vet6/CMakeLists.txt`：末尾加入 `cmake/user_app.cmake`（`APP_BUILD_FIRMWARE_EXE=ON`）、HAL include 目录、`STM32F407VETx_FLASH.ld`/map；并修复与根工具链重复包含问题、`stm32cubemx` 使用 `PRIVATE` 链接签名。
- `cmake/user_app.cmake`：固件模式自动定位已安装的 `STM32Cube_FW_F4_*/Middlewares/Third_Party/FreeRTOS/Source`（可用 `-DCHESS_FIRMWARE_FREERTOS_SRC_DIR=...` 覆盖），编译 `tasks.c/queue.c/list.c/portable/GCC/ARM_CM4F/port.c/heap_4.c`，链接 `chess_app/chess_control/chess_bsp/chess_protocol/chess_freertos/m`；stub 专用的 `chess_core`/静态库只在 `APP_STANDALONE_ROOT` 时构建。
- 生成链接脚本原本的 `_estack = ORIGIN() + LENGTH();`、`.data > AT> FLASH`、`.bss >` 等损坏占位已修复为 `ORIGIN(RAM) + LENGTH(RAM)`、`>RAM AT> FLASH`、`>RAM`。**若重新运行 CubeMX 覆盖该链接脚本，必须重新核对这几处并确认 ELF 位于 0x08000000。**

### 3.2 FreeRTOS 内核与配置（不是移除 FreeRTOS）
- CubeMX 的 FREERTOS/CMSIS_V2 中间件保持关闭（防覆盖仓库配置和生成冲突默认任务）；真实内核由上面的 STM32CubeF4 源文件接入。
- `Core/Inc/FreeRTOSConfig.h` 补充：`INCLUDE_vTaskDelay=1`、`INCLUDE_vTaskDelayUntil=1`、`INCLUDE_uxTaskGetStackHighWaterMark=1`，以及向量映射 `vPortSVCHandler→SVC_Handler`、`xPortPendSVHandler→PendSV_Handler`、`xPortSysTickHandler→SysTick_Handler`。
- `f407vet6/Core/Src/main.c` 的 USER CODE 区块：填充 `bsp_handles_t`（TIM9/12/2/5 电机；TIM1/3/4/8 编码器；huart2/hspi2/hadc1/hcan1/huart1/huart3/hi2c1），调用 `App_Init()` 与 `App_StartRTOS()`；实现 `App_FatalAlarm()`、`vApplicationGetIdleTaskMemory()`（`configSUPPORT_STATIC_ALLOCATION=1` 必需）、`vApplicationStackOverflowHook()`、`vApplicationMallocFailedHook()`，并让 `Error_Handler()` 先主动刹停+蜂鸣再停中断。
- **重要**：当前 CubeMX 6.12.1 对此工程生成的 `stm32f4xx_it.c` 中，DMA/USART/ADC/TIM6 的 IRQ 函数体是空的（只自动给 CAN/EXTI2 填了 HAL 调用）。因此已在各函数的 **`USER CODE BEGIN xxx_IRQn 0` … `END 0`** 内手动放入 `HAL_DMA_IRQHandler`/`HAL_UART_IRQHandler`/`HAL_ADC_IRQHandler`/`HAL_TIM_IRQHandler(&htim6)`，以及 `DebugMon_Handler` 内 `bsp_dwt_debugmon_handle()`，CubeMX 重新生成时用户区代码会保留。若以后重生成，务必检查这些调用仍在；若 CubeMX 某版自动补出同类调用，则去掉用户区里的重复调用。

## 4. 构建与验证结果（2026-12-17）

- 安装并确认：`C:\Users\Lenovo\STM32Cube\Repository\STM32Cube_FW_F4_V1.28.3`（含 HAL、CMSIS、FreeRTOS `tasks.c`/`ARM_CM4F/port.c`/`heap_4.c`）。
- CubeMX CLI 用实际 `f407vet6.ioc` 加载/生成到临时目录：`config load` OK、Clock/Pinout error 均为 false，`project generate` 退出码 0（退出后临时目录已清理）。
- 构建命令（仓库根）：
  ```powershell
  cmake --preset arm-cubemx-debug
  cmake --build --preset arm-cubemx-debug
  ```
  产物：
  - `build/arm-cubemx-debug/firmware/f407vet6.elf`
  - `build/arm-cubemx-debug/firmware/f407vet6.bin`（109080 B）
  - `build/arm-cubemx-debug/firmware/f407vet6.hex`
  - `build/arm-cubemx-debug/firmware/f407vet6.map`
  - `arm-none-eabi-size`：text=108960 / data=112 / bss=61048；链接器内存报告 RAM 61152 B / 128 KB（46.66%），FLASH 109080 B / 512 KB（20.81%）。
- ELF 检查：`.isr_vector` 位于 `0x08000000`，初始 SP=`0x20020000`，复位入口在 `0x0801950c|1`；`SVC_Handler/PendSV_Handler/SysTick_Handler` 向量分别指向 FreeRTOS port 的 `0x08019050|1`、`0x080190f0|1`、`0x08019154|1`；`TIM6_DAC/USART1/2/3/DMA1_Stream3/5/DMA2_Stream0/2/ADC/EXTI2/CAN*` 中断函数均链接在矢量表；`arm-none-eabi-nm -u` 无未定义符号。
- 回归测试：
  - `cmake --preset arm-stub-debug && cmake --build --preset arm-stub-debug`：通过（0 warning/error）。
  - `cmake --preset arm-stub-spi2 && cmake --build --preset arm-stub-spi2`：通过。
  - `pwsh -NoProfile -File App/tests/run_host_integration.ps1 -Backend WIT_UART`：9 组/9 通过，424 checks，0 失败。
  - 同脚本 `-Backend SPI2_ICM42688`：9 组/9 通过，450 checks，0 失败。
  - Control 单测（`Control/tests/test_control.c` 与 4 个 Control 源用 clang-cl 主机构建）：396 checks，0 失败；几何输出 `lx=0.10020 ly=0.05750 k=0.15770`（已按实物轴距 200.4mm、轮距 115mm 更新）。

## 5. 后续待办（尚未验证）

1. **SWD 烧录与实车验证**：接 ST-LINK、先空载限流上电，按 `docs/04` Stage 0→6 验收；本次未烧录、未测真实时钟/串口/ADC/CAN/电机。
2. **SPI2 变体（可选后端 B）**：需用 CubeMX 打开/生成 `f407vet6_spi2.ioc` 的独立工程，并把 `APP_IMU_BACKEND=SPI2_ICM42688` 指到该生成目录；同时 `BSP` 的 `bsp_uart_comm_init()` 目前强制要求 `huart3->hdmatx != NULL`，而 SPI2 变体把 USART3 DMA 让给了 SPI2_RX/TX，需要先给 USART3 TX 加中断/轮询回退（本次未改 BSP）。当前主工程默认 WIT 后端不受影响。
3. 若 CubeMX GUI 重新生成代码：保留 `Core/Inc/FreeRTOSConfig.h`（仓库根）、用户区 `main.c/it.c` 代码；核对链接脚本 RAM 引用与用户区 HAL 中断调用。`.ioc` 已通过验证，但用户旧 GUI 若长期未关闭，建议不保存关闭后重新打开磁盘版本。
