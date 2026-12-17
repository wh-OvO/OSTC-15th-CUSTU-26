# OSTC-15th-CUSTU-26

CUSTU freshmen's project for the 15th CNUS Opt-Sci-Tech-Competition in 2027 - ele_control

第十五届全国大学生光电设计竞赛（实物赛道·赛题一：**智能车光电象棋对抗**）长春理工大学参赛车 **STM32F407VET6 + FreeRTOS 麦轮底盘电控系统**。

> **设计目标**：围绕赛题硬约束（外形 `≤ 300×300×300 mm`、整车 `< 2.5 kg` 且平局轻量化判胜、只推不夹、允许对抗碰撞且单车故障不暂停），打造一套 **硬件零引脚冲突、强弱电三支路防重启、单条 CAN1 (1 Mbps) 抗干扰总线、纯 C99/FPU 分层解耦、兼容 VS Code + STM32CubeMX2 + STM32CubeCLT (CMake/Ninja)** 的高可靠嵌入式电控架构。

---

## 一、核心硬件基线与实板排雷亮点

| 子系统 | 选型与核心参数 |
|---|---|
| **主控核心板** | `DevEBox / 鹿小班 STM32F407VET6 (M版 Micro口)`（Cortex-M4F 168 MHz + FPU，原厂原理图/封装见 `docs/board_f407vet6/`） |
| **驱动与动力** | `2× 双路 AT8236`（8 路 20 kHz 双 PWM，支持主动低侧刹车与硬件限流）+ `4× JGB37-520 12V`（30:1 减速比，320 RPM，11 PPR × 4 倍频 = `1320 counts/rev`） |
| **底盘麦轮** | `80 mm` 麦轮（β=45°，默认 **俯视 X 型 / 着地 O 型** 最大旋转力臂 `lx+ly = 157.7 mm`；实物轴距 `200.4 mm`、轮距 `115 mm` → `lx=100.2 mm, ly=57.5 mm`，全参数化） |
| **供电拓扑** | `3S 锂电池 (11.1V/12.6V, XT60)` → `20A 保险丝` → `物理急停总开关` → 三支路隔离（动力母线 `2200µF+SMBJ15A`；计算支路 `肖特基+2200µF+5.1V/5A Buck` 兼容树莓派 4B/5；控制支路独立 `5V/2A Buck`） |
| **上下位机通信** | 主通道 **单条 `CAN1`（`PD0/PD1`, 1 Mbps, 采样点 85.7%, BTR `0x001A0002`）**；备用 `USART1` (CRC16)；调参口 `USART3`（VOFA+ JustFloat 10 通道） |
| **陀螺仪双后端** | A 档预算批复：`USART2 (PD5/PD6)` DMA 直读成品卡尔曼 IMU（如维特 WT901C/HWT101）；B 档降级备选：`SPI2 (PB13/PC2/PC3 + PB12 CS + PE2 INT)` 读 `ICM-42688-P` + F407 FPU 跑 6 轴 Mahony 滤波 |

**基于原厂原理图排出的 4 处 DevEBox M 版隐藏硬件坑（全部已规避）：**
1. 板载 `W25Q16` SPI Flash 占用 `PA15/PB3/PB4/PB5`，且 **`PB4` 未引出到排针** → 启动第一步强制拉高 `PA15` 禁片选，裸芯 SPI 改走干净的 `SPI2`；
2. `PA1` 接板载 LED `D2`、`PA0` 接板载按键 `K1` → 不接编码器，复用为系统心跳灯与本地调试键；
3. 4 路硬件正交编码器使用完全干净的 `TIM1(PE9/11)`、`TIM3(PA6/7)`、`TIM4(PD12/13)`、`TIM8(PC6/7)`（避开 SD 卡座 `PC8~12/PD2`）；
4. 外部高速晶振为 **`8 MHz`**（非 25 MHz），已锁入时钟树与 CAN1 精确 1 Mbps 参数。

---

## 二、仓库目录结构

```text
├── docs/                                # 架构规划、实板资料、BOM、通信协议与联调手册
│   ├── board_f407vet6/                  # DevEBox STM32F407VET6 M版原理图、尺寸图与立创EDA封装参考
│   ├── 01-电控总体架构规划.md           # 总体架构单一事实来源（SSOT）
│   ├── 02-硬件BOM与引脚分配表.md        # A/B 双档预算 BOM、重量估算与 46 脚排针/DMA/NVIC 全表
│   ├── 03-上下位机通信协议规范.md        # 算法组对接必读：CAN1 0x101~0x204 帧定义、坐标系与看门狗
│   └── 04-装车联调与验收手册.md          # Stage 0~6 分阶段装车、VOFA+整定、压测与检录通关清单
├── 实物方案/                             # 3S 防重启供电拓扑、电机消火花与双轨防松接线/载板 PCB 指南
│   ├── 接线.txt
│   └── 供电与防松脱接线方案.md           # 方案 A（零打板防松线束）+ 方案 B（19 器件立创极简扩展载板）
├── Protocol/                            # 纯 C99 零依赖协议编解码库（CAN1 / 备用UART CRC16 / VOFA+）
├── Control/                             # 纯 C99/FPU 运动控制算法库（麦轮正逆解 / 里程计 / 串级PID / 堵转 / Mahony）
├── BSP/                                 # STM32F407VET6 板级驱动层（AT8236 / 编码器 / 双后端IMU / ADC / CAN1 / I2C防死锁）
├── App/                                 # FreeRTOS 7 任务调度、五态安全状态机、线程安全黑板与全栈集成测试
├── Core/                                # 仓库自有 FreeRTOSConfig.h（真实内核配置）与 USER CODE 入口参考
├── f407vet6/                            # CubeMX 1 v6.12.1 既有实机工程：ioc、HAL/CMSIS、Cube 初始化、链接脚本
├── Tools/                               # PC/树莓派 Python 协议库、台架模拟器（mock_host_tester.py）与单测
├── cmake/                               # ARM Cortex-M4F 工具链与模块化 user_app.cmake（防 CubeMX2 覆盖）
├── CMakeLists.txt                       # 顶层 CMake 构建入口
└── CMakePresets.json                    # 一键构建预设（arm-stub-debug / arm-stub-spi2 / arm-cubemx-debug）
```

---

## 三、快速构建与自动化验证（Windows + VS Code + STM32CubeCLT）

本仓库已适配 **VS Code + STM32CubeCLT 1.22.0 (`arm-none-eabi-gcc` + `CMake` + `Ninja`)**，包含 CubeMX 1 v6.12.1 真实工程 `f407vet6/`，可直接跑全量 ARM 编译与主机端到端仿真验证：

```powershell
# 1. ARM Cortex-M4F 交叉编译验证（默认 WIT 串口 IMU 后端）
cmake --preset arm-stub-debug
cmake --build --preset arm-stub-debug

# 2. ARM Cortex-M4F 交叉编译验证（降级 SPI2 ICM-42688-P + Mahony 后端）
cmake --preset arm-stub-spi2
cmake --build --preset arm-stub-spi2

# 3. 真实 STM32F407VET6 固件（需已安装 STM32Cube_FW_F4 V1.28.3 硬件包）
cmake --preset arm-cubemx-debug
cmake --build --preset arm-cubemx-debug
# 产物：build/arm-cubemx-debug/firmware/f407vet6.elf / .bin / .hex / .map（Debug）

# 4. 协议层 Python 单元测试 + C 黄金向量逐字节核对（32 项测试）
python Tools/test_protocol.py

# 5. 协议层台架模拟闭环自测（离线 loopback）
python Tools/mock_host_tester.py --mode loopback

# 6. 全栈端到端闭环集成测试（Protocol + Control + BSP + App；默认 WIT，可换 SPI2_ICM42688）
pwsh -NoProfile -File App/tests/run_host_integration.ps1 -Backend WIT_UART
pwsh -NoProfile -File App/tests/run_host_integration.ps1 -Backend SPI2_ICM42688

# 7. Control 独立主机单测（VS Build Tools + clang-cl，自动临时目录清理）
pwsh -NoProfile -File Control/tests/run_host_tests.ps1

# 8. 一键回归门禁（真实固件构建 + Control/WIT/SPI2 + 协议 + mock + ARM stub + tuning 单测）
pwsh -NoProfile -File Tools/verify_all.ps1
# 可选：-SkipFirmware / -SkipStubs / -SkipTuning；日志默认写入 %TEMP% 新目录，可 -LogDir <dir> 指定
```

### 真实固件构建（CubeMX 1 v6.12.1，已产出 `.elf/.bin/.hex`）
实际工程在 [`f407vet6/`](f407vet6/README.md)（DevEBox F 板使用 CubeMX 1，因为 CubeMX2 不支持该板）：已安装 `STM32Cube_FW_F4 V1.28.3`，生成 HAL/CMSIS 并由 `cmake/user_app.cmake` 接入本仓库 App/BSP/Control/Protocol 与 FreeRTOS 内核（CubeMX 的 CMSIS_V2 中间件保持关闭以防覆盖仓库配置）。根目录 `cmake --build --preset arm-cubemx-debug` 产出 Debug 固件 `build/arm-cubemx-debug/firmware/f407vet6.elf`、`.bin`、`.hex`、`.map`；最新实测链接占用 **110,804 B Flash / 61,208 B RAM**（2026-12-18，详见 [`reports/overnight-20261218/04-safety-hardening.md`](reports/overnight-20261218/04-safety-hardening.md)）。**仍为纯软件/主机夹具与交叉编译证据，未烧录、未上板。**

> **验证边界**：已完成 ARM 交叉编译/链接、ELF 向量表与内存布局检查、CubeMX CLI `.ioc` 往返/生成及主机回归测试；**尚未 SWD 烧录，也未上实车**。旧版 CubeMX2 接入说明保留在 [`App/README.md`](App/README.md)（本机 F 板未采用）；烧录与台架放行仍按 [`docs/04-装车联调与验收手册.md`](docs/04-装车联调与验收手册.md)。

---

## 四、给队友的快速传送门

- **算法组（树莓派 / 视觉 / 策略）**：请直接看 [`docs/03-上下位机通信协议规范.md`](docs/03-上下位机通信协议规范.md) 和 [`Tools/chess_can_proto.py`](Tools/chess_can_proto.py)（含右手坐标系定义、`0x101~0x204` 帧格式与 `>300 ms` 心跳看门狗规则）。
- **机械组（底盘 / 麦轮 / 推斗）**：请重点看 [`docs/02-硬件BOM与引脚分配表.md`](docs/02-硬件BOM与引脚分配表.md) 中的 `300 mm` 外廓余量预警（前后仅余约 32 mm）与 `2.5 kg` 重量分配，以及 **麦轮必须按「俯视 X 型 / 着地 O 型」安装**（装反会失去旋转力臂）。
- **硬件/焊接/画板**：请直接看 [`docs/02-硬件BOM与引脚分配表.md`](docs/02-硬件BOM与引脚分配表.md) 与 [`实物方案/供电与防松脱接线方案.md`](实物方案/供电与防松脱接线方案.md)（含立创 EDA 原厂核心板封装名 `鹿小班-STM32F407V`）。
