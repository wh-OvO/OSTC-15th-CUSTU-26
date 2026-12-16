# 硬件 BOM、质量估算与 STM32F407 终版引脚分配表（v1.0）

> **上游单一事实来源（SSOT）**：[01-电控总体架构规划.md](01-电控总体架构规划.md)（v1.0-rc1 实板校准版）。本文不改变任何已锁定选型、引脚或时钟参数；只把 SSOT 落到“可采买、可核算、可配置 CubeMX、可画板”的工程粒度。
>
> **原厂实板依据**：[原厂原理图](board_f407vet6/STM32F407VX_M核心板-原理图-201811M.pdf)、[尺寸与引脚图](board_f407vet6/board_dimensions.png)、[立创 EDA 官方封装截图](board_f407vet6/board_lceda_footprint.png)、[实物照片](board_f407vet6/board_photo.png)、[原厂封装包](board_f407vet6/STM32F407VET6-Mini开发板封装.zip)。
>
> **口径声明**：文中价格均为 2026-12 含税参考区间（非锁价报价单，采购时以实时询价/库存为准）；质量全部为工程估算值，未经电子秤实测，不得写成“实测”。配套供电、EMI、线束与载板 Netlist 见 [供电与防松脱接线方案.md](../实物方案/供电与防松脱接线方案.md)。

---

## 1. 双档电控 BOM 采购与预算表

### 1.1 不可退让的关键采买红线

| 编号 | 红线项 | 必须写进采购规格/验收动作 |
|---|---|---|
| R1 | **2× 双路 AT8236 驱动模块** | 每路持续 **3.6 A～4 A**、峰值 **6 A**；模块功率级/板载电解/辅助 LDO 耐压 **≥16 V**，明确兼容 3S 满电 **12.6 V**；到货用 12.6 V 带载试板并验正反转/刹车。须兼容 **3.3 V PWM 逻辑**（或模块自带从 VM 取电的逻辑稳压）。禁止用标称 2 A 的小板、L298N、单路超重 IBT-4 替代。 |
| R2 | **计算支路 12 V→5.1 V/5 A** | 必须是 **同步整流 Buck 成品模块**（非 LM2596/7805 线性或非同步老模块），输入范围覆盖 **9.0～12.6 V**，输出 5.1 V±2% @5 A 连续；满载纹波、温升、压降到货复测。同时兼容 Pi 4B（5.1 V 直供）与 Pi 5（PD 5V/5A 或高电流直供 + 软件设置，见方案文档）。 |
| R3 | **隔离 CAN（A 档）** | 选 **CA-IS3050G / ISO1042** 裸芯时必须同时配独立总线侧隔离 5 V 电源（隔离 DC-DC），或直接买内含隔离 DC-DC 的成品隔离 CAN 模块；仅“逻辑侧 3.3 V”而没有独立隔离 5 V 的裸芯不能单独工作。 |
| R4 | **成品滤波 IMU（A 档）** | 选维特智能 **WT901C-TTL**（或同档成品）/**HWT101** 串口版，3.3 V TTL、能直接接 **USART2 PD5/PD6**；到货核对波特率、零偏、输出率、线序。若选 CAN 版，只允许作为挂入同一条 CAN1 的额外节点，不占用 PD5/PD6。 |
| R5 | **裸芯 SPI2 IMU（B 档）** | **ICM-42688-P** 或 **BMI088**，3.3 V 供电，SPI 模式 0/3、8-bit 寄存器读取；确认为 SPI 接口版本（不是仅 I²C 的转接板），带独立 CS 与 INT 引出。手焊 LGA 困难时购买“同裸芯 + 已验证 SPI 转接板”，不得偷换成成品滤波 IMU。 |
| R6 | **测距扩展（若选配）** | 只准选带规格书的 **IEC 60825-1 Class 1** 成品测距模块，发射功率 **≤1 mW**，接 I²C1（PB6/PB7）；裸激光二极管、Class 2/3R 一律不采购。 |
| R7 | **锂电安全** | 3S 锂聚合物/锂离子 3500 mAh 必须带 **XT60**、持续放电倍率覆盖母线峰值且低内阻；主回路 **20 A 保险丝在电池正极出口 3～5 cm 内**先于总开关；充电、运输按电池厂规范。 |

### 1.2 两档共用的电控基线（BOM-Common，两档均需）

| 编号 | 物料 / 规格 | 数量 | 参考型号 / 立创检索词 | 参考单价（元） | 小计区间（元） | 备注 |
|---|---|---:|---|---:|---:|---|
| C01 | STM32F407VET6 M 版核心板 | 1 | **DevEBox / 鹿小班 STM32F407VET6-Mini（M 版 Micro 口，8 MHz HSE）**；立创 EDA 搜 `鹿小班-STM32F407V` | 45～70 | 45～70 | 8 MHz 晶振版；勿拍成 25 MHz 其他板 |
| C02 | 双路 AT8236 驱动模块 | 2 | 双路 AT8236，≥16 V 电容/LDO，单路 3.6～4 A 持续/6 A 峰值；立创搜 `AT8236 双路驱动模块`，核对 ESOP-8 芯片 C2827823 同源方案 | 55～85 | 110～170 | 合计 4 路，总重约 44 g（SSOT） |
| C03 | JGB37-520 12 V 1:30 320 RPM 带 AB 霍尔编码器电机 | 4 | JGB37-520-12V-320RPM-30:1-AB，11 PPR，编码器 3.3 V 兼容 | 85～120 | 340～480 | 每轴 11×4×30=1320 counts/rev |
| C04 | 80 mm X 型麦轮（45° 辊子） | 4 | 80 mm 麦克纳姆轮，左/右旋配对成 X 型，金属轮毂优先 | 40～60 | 160～240 | 机械/采购共用件 |
| C05 | 树莓派计算套件 | 1 套 | Pi 4B 4 GB 或 Pi 5（算法组选型）+ 主动散热 + microSD | 490～850 | 490～850 | 算法组主责，预算按实际型号据实；主板裸重约 46～55 g |
| C06 | 3S 3500 mAh 锂电池组 | 1 | 3S LiPo 3500 mAh 25～30 C 以上，XT60 插头，带平衡头 | 160～230 | 160～230 | 约 240～300 g；赛前实测容量/内阻 |
| C07 | 12 V→5.1 V/5 A 同步整流 Buck 成品模块 | 1 | 输入 9～24 V，输出 5.1 V/5 A 连续，同步整流、板载滤波、可散热固定；立创搜 `5V5A 同步整流降压模块` / `12V转5.1V5A` | 35～70 | 35～70 | 计算支路核心；按红线 R2 验货 |
| C08 | 12 V→5 V/2 A 同步整流 Buck 成品模块 | 1 | 输入 9～24 V，输出 5 V/2 A，独立第二路 | 15～30 | 15～30 | 控制支路核心；与 C07 分开，不共载 |
| C09 | 2200 µF/25 V 低 ESR 电解电容 | 2 | 25 V、2200 µF、105 ℃、低 ESR 高频品（如尼吉康/红宝石/江海同档），直插 | 4～8 | 8～16 | 1 颗动力母线、1 颗计算支路储能 |
| C10 | 1000 µF/25 V 低 ESR 电解电容 | 1 | 25 V、1000 µF、105 ℃ 低 ESR | 3～6 | 3～6 | 控制支路储能 |
| C11 | SMBJ15A 单向 TVS | 1 | **SMBJ15A**（15 V 反向关断，SMB/DO-214AA） | 2～5 | 2～5 | 阴极接 +12V_SW，阳极 GND |
| C12 | 肖特基二极管（计算支路） | 1 | **MBR1045 / MBRB1045 / SBR10U45** 等 10 A、45 V 低 Vf 肖特基（TO-220AC/TO-263） | 3～8 | 3～8 | 阳极接 +12V_SW，阴极接 Buck 输入 |
| C13 | 肖特基二极管（控制支路） | 1 | **SS34 / SS54 / SB540** 等 ≥3 A、≥40 V 肖特基（SMA/SMB/DO-201 任选并按封装焊盘匹配） | 1～3 | 1～3 | 独立防倒灌 |
| C14 | 20 A 主保险丝座 + 保险丝 | 1 套 | 车用插片式 20 A 保险丝座 + 20 A 保险片 ×1，另购 5 片备件 | 12～25 | 12～25 | 装电池正极出口最近处；不要用玻璃管夹片裸露在车外 |
| C15 | 物理急停/断电总开关 | 1 | 直流额定 ≥12 V DC、持续 ≥20 A、分断能力覆盖堵转电流的蘑菇头/旋钮电池隔离开关；若用 10 A 级蘑菇头，必须额外配 DC 接触器作主触点 | 35～90 | 35～90 | 机身顶部易拍/易拨；不拿 3 A 小拨动开关直接切主功率 |
| C16 | 电机消火花瓷片电容 | 12（多购至 20） | **0.1 µF（104）/50 V X7R 独石或瓷片**，每电机 3 颗 | 0.2～0.4 | 3～8 | 4 电机 ×3；见方案文档焊接位置图 |

### 1.3 A 档「高配预算申请版」专属增量

| 编号 | 物料 / 规格 | 数量 | 参考型号 / 立创检索词 | 参考单价（元） | 小计区间（元） | 备注 |
|---|---|---:|---|---:|---:|---|
| A01 | 成品带卡尔曼滤波 IMU | 1 | 维特智能 **WT901C-TTL** / **HWT101**（TTL 串口版，3.3 V 兼容）；立创搜 `WT901C`、`HWT101` | 180～320 | 180～320 | 走 USART2 PD5/PD6 DMA；索取规格书/出厂参数存档 |
| A02 | 隔离 CAN 收发器 | 1 | **CA-IS3050G / ISO1042** 宽体 SOIC-8 + 隔离 5 V→5 V DC-DC（如 B0505S-1W，实际功率/封装以规格书为准），或内含隔离 DC-DC 的成品隔离 CAN 模块（如集成 CA-IS3050G 的隔离 Unit CAN 类模块） | 35～90 | 35～90 | 逻辑侧 3.3 V；总线侧必须独立隔离 5 V；不要只买裸芯片 |
| A03 | 嘉立创扩展载板 PCB 打样 | 1 批 | 2 层 FR4 1.6 mm，约 145×92 mm（方案文档），5 片起拼，绿油/白字或按活动；2 oz 铜可选 | 40～100 | 40～100 | 属于 A 档高配工艺；B 档不打板 |
| A04 | 载板专用端子/连接器/铜柱包 | 1 套 | 2×22P 2.54 排母×2、XT60PW-M×1、XT30PW-M×1（另配 XT30 线端）、带锁 2×6/2×10/2×12/2×16P 排线座、M3 铜柱螺母×4 套、5.08 mm 接线端子等 | 65～130 | 65～130 | 电解电容/二极管/保险座/Buck 已计入 C 系列，不重复计 |
| A05 | **备选轻量 3S 航模电池（平局轻量化冲刺）** | 1（选配） | 3S 1500～2200 mAh 高倍率（≥30～45 C 实标）低内阻，XT60；如 1800 mAh 级别航模 pack | 120～240 | 120～240 | **不计入基础预算**；只在放电曲线/压降/温升均通过 120 s+60 s 赛程验证后启用，目标减重约 70～100 g |

### 1.4 B 档「预算削减精简版」专属增量

| 编号 | 物料 / 规格 | 数量 | 参考型号 / 立创检索词 | 参考单价（元） | 小计区间（元） | 备注 |
|---|---|---:|---|---:|---:|---|
| B01 | 裸芯 SPI2 IMU | 1 | **ICM-42688-P** 或 **BMI088**，SPI 3.3 V 转接小板/裸芯+转接板；立创搜 `ICM-42688-P 模块 SPI`、`BMI088 模块` | 35～90 | 35～90 | 接 SPI2 PB13/PC2/PC3 + PB12 CS + PE2 INT；固件由 F407 FPU 手写 Mahony/互补或 EKF |
| B02 | 常规非隔离 CAN 收发器模块 | 1 | **TJA1051T/3** 模块（SOIC-8，VIO 3.3 V，VCC 5 V，带退耦/120 Ω 跳线优先） | 8～25 | 8～25 | 不要求成品隔离 CAN |
| B03 | 零打板防松脱线束材料包 | 1 套 | 预压 XH2.54/GH1.25 连体胶壳与端子、XT60/XT30 成品线、14/16/18/24/26 AWG 硅胶线、管形冷压端子、环形端子、热熔胶/中性硅胶、耐磨编织网、3D 打印压线块耗材/扎带/标签 | 80～160 | 80～160 | 全车无定制 PCB；工艺见方案文档 |

### 1.5 预算汇总（人民币，含税参考价，不计运费波动）

| 口径 | 低值（元） | 高值（元） | 说明 |
|---|---:|---:|---|
| 共用基线 C01～C16 | 1,422 | 2,301 | 含树莓派套件 490～850 元与电机/麦轮等整车共用件 |
| A 档专属增量 A01～A04 | 320 | 640 | 不含备选 A05 |
| **A 档基础合计** | **1,742** | **2,941** | 其中电控专属（扣 C05 树莓派 490～850）= **1,252～2,091 元** |
| B 档专属增量 B01～B03 | 123 | 275 | 不含任何备选 |
| **B 档基础合计** | **1,545** | **2,576** | 其中电控专属（扣 C05）= **1,055～1,726 元** |
| 档差（中值估计） | — | — | A 比 B 约贵 **约 280 元量级**；主要买成品滤波 IMU、隔离 CAN、载板可靠性 |
| 可选轻量电池 A05 | +120 | +240 | 两档想冲平局均可另购；不纳入基础合计 |

> **预算申请建议**：报 A 档上限 **2,950 元（含共用基线，未含 A05）**并附 B 档降级方案 **2,600 元上限**；若只算电控专属，则申请 A 档 **2,100 元** / B 档 **1,750 元**（含约 10% 涨价余量可取整到 2,300 / 1,900 元）。无论批哪档，C 系列红线件先买齐，IMU/CAN/载板按批复结果选 A 或 B。

### 1.6 A/B 档采购决策规则（不牺牲红线）

- **优先保 A 的风险项**：成品卡尔曼 IMU、隔离 CAN、载板耐振；若预算只批 B，则按 B 的 SPI2 裸芯 + TJA1051T/3 + 零打板防松线束完整落地，绝不“B 档价格买 A 档物料”。
- **轻量电池是备选，不是默认**：1500～2200 mAh 容量比 3500 mAh 少 37%～57%；必须带载实测电压最低点、温升、剩余电量，保证完整赛程（含加赛）不断电重启且压降不触发欠压告警后才可替换。若做不到，继续用 3500 mAh，靠减机械/载板重量争取平局优势。

---

## 2. 整车电控质量估算与尺寸红线

### 2.1 电控/车载电子质量估算（单位：g，均为估算，采购到货后逐项过秤）

| 项目 | A 档高配估算 | B 档精简估算 | 估算依据 / 备注 |
|---|---:|---:|---|
| F407 核心板（含排针） | 25 | 25 | 约 68.6×40.9 mm 模块带针估算 |
| 树莓派主板 + 散热 + microSD | 70 | 70 | Pi 4B/5 裸板约 46～55 g，散热/卡约 15～25 g；不含选配摄像头支架 |
| IMU（含短线） | 35 | 10 | A 成品模块/屏蔽壳带线；B 裸芯转接小板+排线 |
| CAN 物理层 + 终端/短线 | 20 | 10 | A 隔离收发器+隔离电源/成品模块；B TJA1051T/3 小板 |
| 2× 双路 AT8236 模块 | 44 | 44 | SSOT §2.2 约 44 g |
| 驱动散热片/导热垫/小风扇（可选） | 12 | 12 | 仅铝散热片+导热垫估算；若实测温升需加风扇另计 |
| 电源变换与保护（2×Buck、3 电解、TVS、2 肖特基、保险座、急停开关、线缆小件） | 95 | 95 | 成品模块+无源件+开关估算，不含电池/载板/线束 |
| 载板 PCB（145×92×1.6 mm）+ 排母/端子/铜柱 | 105 | 0 | 裸板约 40 g，连接器+铜柱约 65 g 估算；B 无载板 |
| 防松线束、接插件、线材、3D 打印压线块 | 65 | 115 | A 借载板减少中间转接；B 全部靠连体胶壳+压线块 |
| EMI 套件（12 颗 104、铁氧体/磁环、热缩、编织网、扎带标签） | 15 | 15 | 不含电机本体 |
| **车载电控小计（不含电池）** | **486** | **396** | A/B 估算中值；实际允许 ±15% 偏差，需实测 |
| 3S 3500 mAh 标准电池（含 XT60） | 260 | 260 | 约 240～300 g，按 pack 规格书/电子秤 |
| **电控含标准电池小计** | **746** | **656** | A 比 B 约重 90 g（载板与高配模块带来），B 明显更轻 |
| 备选轻量电池替换（1500～2200 mAh） | 约 -80 | 约 -80 | 目标 pack 约 160～200 g（按 180 g 估），以实际称重为准 |
| **用电控含轻量电池小计（仅作预算）** | **约 666** | **约 576** | 仅在 A05 通过放电/压降/温升验证后启用 |

> 说明：上表“车载电控小计（不含电池）”逐项相加复核：A = 25+70+35+20+44+12+95+105+65+15 = **486 g**；B = 25+70+10+10+44+12+95+0+115+15 = **396 g**。以上均为估算值、未经实测，最终以到货逐项称重和实车称重为准。

### 2.2 与赛题 `< 2.5 kg` 红线的对照

| 项目 | A 档（g） | B 档（g） | 说明 |
|---|---:|---:|---|
| 车载电控含标准电池（估算） | 746 | 656 | 来自 §2.1 |
| 机械/推进/结构/视觉支架等余量上限（按内部管控线 **2,400 g**） | **≤1,654** | **≤1,744** | 内部管控线比规则少 100 g，用于称重误差/临时胶带/线缆调整；**机械组实测后填入实际值** |
| 严格规则红线剩余（2,500 g − 电控估算） | ≤1,754 | ≤1,844 | 仅作绝对红线，不可把 100 g 余量提前吃光 |
| 赛题红线 | `< 2,500 g`（含电池、全部附件、推斗、线缆、展开机构） | 同左 | 检录时平手按更轻者胜；任何新增件都从余量扣 |

**结论/预警**：电控携带标准电池估算已占掉 2.5 kg 红线的约 **26%～30%**；按内部 2.4 kg 管控，留给机械（4 台电机约 660 g、4 只麦轮约 160～220 g、底盘/齿轮箱以外支架/推斗/视觉支架/紧固件）和任何额外部件的全部空间只有 **约 1.65～1.74 kg**。机械组必须在设计冻结前提交实测质量清单；一旦机械实测超过余量，先减机械/支架/紧固件，再考虑经赛程验证的轻量电池，绝不省安全件（保险、TVS、防倒灌、采样、急停）。A 档采用载板换来的约 90 g 增量应在预算申请时明确告知；若平局减重优先且 A 功能已由载板实现，可在验证后评估减薄 PCB/减少端子或换轻量电池，但不得牺牲强度与防松脱。

### 2.3 与 `300×300×300 mm` 尺寸红线对照（含机械组预警）

| 方向 | 当前轮系/整备外包络 | 规则上限 | 剩余余量（总） | 工程解读与任务分配 |
|---|---:|---:|---:|---|
| 长（前后） | 轮系当前 **268 mm** | 300 mm | **约 32 mm（合计）** | 若居中对称，前后各仅 **约 16 mm**！推斗、线缆护套、连接器凸出、扎带头、急停开关/开关帽都计入；电控载板/电池不得在 268 mm 前后方向外伸。**立即预警机械组**：前后不能再按“每边 32 mm”理解，必须按总余量 32 mm 做包络图并实测最凸点（推斗收回/展开、线缆自然弯曲均算）。 |
| 宽（左右） | 当前轮系 **244 mm** | 300 mm | **约 56 mm（合计）** | 居中左右各约 **28 mm**；侧向传感器/支架/连接器也只能在这一总余量内布置，左右轮/辊子外伸须与轮系宽 244 mm 一同核算。 |
| 高（上下） | 当前轮系/底盘高度需机械组实测填入 `H_wheel_stack`（本文不虚构） | 300 mm | `300 − H_wheel_stack` mm | 电池、树莓派+散热、载板+铜柱、成品 IMU、开关帽均抬高总高；铜柱/排针高度、线束弯曲半径计入。任何线缆不可垂出或翘起超过 300 mm。 |
| 投影与体积 | 电控布置投影面积受轮系/推斗运动包络避让约束 | 300×300×300 mm | — | 建议电控全部收在 **268×244 mm 轮系正上方投影内**且不高于轮系+底盘包络允许高度；载板 145×92 mm、电池、Pi 叠层布置前必须做 1:1 纸模/3D 检查与各机构运动包络仿真 |

> **尺寸验收口径**：以“全过程（含推斗、传感器、线缆、展开机构）最大外接长方体三边均 ≤300 mm”为准；卷尺量静态车壳不算通过，要含急停按钮、连接器应力释放弯头、扎带cut尾、SWD 排线（比赛时拆除临时调试线）后的最凸点。电控交付的每根线束按方案文档做应力释放，不允许甩尾越界。

---

## 3. `DevEBox / 鹿小班 STM32F407VET6 (M版)` 终版零冲突引脚全表

### 3.1 读表方向与板级坐标（先看这一节再插线）

- **方向基准**：以 [board_dimensions.png](board_f407vet6/board_dimensions.png) 的竖版图为准——**SWD/BOOT0 端在上（第 1 排），TF/SD 卡座端在下（第 22 排）**；板左侧双排针为 **J2**，右侧双排针为 **J3**（与 SSOT §4 的排针归属一致）。把板转 90°/180° 拿时“外列/内列”随板一起转，表中排号与列名不变。
- **列定义**：`J2 外列`=靠板左边缘，`J2 内列`=靠 MCU 中心；`J3 内列`=靠 MCU 中心（靠左），`J3 外列`=靠板右边缘。每一排的两只针同高。该 22×2 对应关系已逐行对照尺寸图识读；与 SSOT 第 4 节仅在做位置索引时细化，功能归属与 SSOT **100% 一致**。
- **注意**：原厂尺寸图只标网络名/外形；下表行号用于接线、压线块开孔和载板 Netlist 交叉检查，**不是**替代原厂封装库焊盘号；画板时以立创原厂封装的丝印/焊盘为准。

| 排号 | J2 外列（靠板边） | J2 内列（靠 MCU） | J3 内列（靠 MCU） | J3 外列（靠板边） |
|---:|---|---|---|---|
| 1 | 5V | 5V | 3V3 | 3V3 |
| 2 | 3V3 | 3V3 | GND | GND |
| 3 | GND | GND | GND | GND |
| 4 | **PD8**（USART3_TX） | **PB15**（TIM12_CH2→FR_IN2） | VDDA | VREF+ |
| 5 | PD10（不用） | **PD9**（USART3_RX） | **PB14**（TIM12_CH1→FR_IN1） | **PB13**（SPI2_SCK） |
| 6 | **PD12**（TIM4_CH1→RL_A） | PD11（不用） | **PB12**（SPI2_CS） | **PB11**（TIM2_CH4→RL_IN2） |
| 7 | PD14（不用） | **PD13**（TIM4_CH2→RL_B） | **PB10**（TIM2_CH3→RL_IN1） | PE15（不用） |
| 8 | **PC6**（TIM8_CH1→RR_A） | PD15（不用） | PE14（不用） | PE13（不用） |
| 9 | PC8（SD 座，禁接） | **PC7**（TIM8_CH2→RR_B） | PE12（不用） | **PE11**（TIM1_CH2→FL_B） |
| 10 | PA8（不用） | PC9（SD 座，禁接） | PE10（不用） | **PE9**（TIM1_CH1→FL_A） |
| 11 | **PA9**（USART1_TX） | **PA10**（USART1_RX） | PE8（不用） | PE7（不用） |
| 12 | PA12（板载 USB_DP，禁外接） | PA11（板载 USB_DM，禁外接） | **PB1**（蜂鸣器） | **PB0**（ADC1_IN8，电流钩子4） |
| 13 | PC10（SD 座，禁接） | **PA15**（W25Q16 CS，仅拉高禁片选） | **PC5**（ADC1_IN15，电流钩子3） | **PC4**（ADC1_IN14，电流钩子2） |
| 14 | PC12（SD 座，禁接） | PC11（SD 座，禁接） | **PA7**（TIM3_CH2→FR_B） | **PA6**（TIM3_CH1→FR_A） |
| 15 | **PD1**（CAN1_TX） | **PD0**（CAN1_RX） | PA5（不用） | PA4（不用） |
| 16 | PD3（不用） | PD2（SD 座/CMD，禁接） | **PA3**（TIM5_CH4→RR_IN2） | **PA2**（TIM5_CH3→RR_IN1） |
| 17 | **PD5**（USART2_TX，A 档 IMU） | PD4（不用） | **PA1**（板载 D2 心跳灯） | PA0（板载 K1 调试键，仅 GPIO 输入轮询） |
| 18 | PD7（不用） | **PD6**（USART2_RX，A 档 IMU） | **PC3**（SPI2_MOSI） | **PC2**（SPI2_MISO） |
| 19 | PB5（W25Q16 MOSI，禁接） | PB3（W25Q16 SCK，禁接） | **PC1**（ADC1_IN11，电流钩子1） | **PC0**（ADC1_IN10，3S 电压采样） |
| 20 | **PB7**（I2C1_SDA） | **PB6**（I2C1_SCL） | PC13（不用） | **PE6**（TIM9_CH2→FL_IN2） |
| 21 | PB9（不用） | PB8（不用） | **PE5**（TIM9_CH1→FL_IN1） | **PE4**（红/白阵营拨码） |
| 22 | **PE1**（外部状态灯驱动） | **PE0**（急停检测 EXTI0） | **PE3**（外部发车键） | **PE2**（SPI2 IMU INT/EXTI2） |

> 本表未列出的 **PB4**：原理图上属 W25Q16 MISO，且**根本未引出到 J2/J3 排针**，不可当作任何外部 SPI/编码器引脚；这是 4 处排雷之一。
> 表内“不用/禁接”均不分配外设；调试时 SWD 只经板载 J1 专用口。

### 3.2 终版功能引脚全表（外设模式、AF、GPIO、DMA、NVIC）

**统一约定**
- GPIO 速度档位写作 `VeryHigh/High/Medium/Low`（对应 CubeMX `GPIO_SPEED_FREQ_*`）；`AF_PP`=复用推挽，`AF_OD`=复用开漏，`Input`=数字输入，`Analog`=模拟模式。所有 GPIO 上下拉/速度均按本表在 CubeMX 的 GPIO 页显式锁定。
- 除标注“方案 A/B”的 IMU 二选一引脚外，其余全部同时生效、无复用冲突。两套 IMU 引脚互不重叠，但成品只装一种；固件用 `IMU_BACKEND_UART2` / `IMU_BACKEND_SPI2` 互斥编译宏，另一套外设保持复位/关闭。
- **DMA 仅列实际分配的流/通道**；没有 DMA 的写 `—`。同一定时器的多个通道共享节拍/预分频，不额外占资源。
- **NVIC 统一分组**：`HAL_NVIC_SetPriorityGrouping(NVIC_PRIORITYGROUP_4)`（4 位抢占、0 位子优先级，所有子优先级=0）。FreeRTOS `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY = 5`：数值越小越紧急；**凡调用 `...FromISR()` 的中断抢占优先级必须 ≥5（数值上 5～15）**。本表所有启用的 ISR 都落在 5～15；优先级 0～4 保留给不调用 RTOS API 的硬件/复位/NMI/故障异常（不外设开放）。

#### 3.2.1 系统调试、HAL 时基与板载 Flash 控制

| 信号/功能 | 引脚（位置） | CubeMX 外设模式 / AF | 上下拉、速度、初态 | 外设参数 / 说明 | DMA Stream/Ch | NVIC 抢占优先级 |
|---|---|---|---|---|---|---:|
| SWDIO | PA13（J1 专用 SWD，不在 J2/J3） | SYS → Serial Wire；`AF0` SWDIO/JTMS | 无上下拉（内部/板载调试默认），High | 永久保留，禁止改普通 GPIO；Release 下载口不占用外设 | — | 调试访问口，不使能 EXTI；不参与 RTOS |
| SWCLK | PA14（J1 专用 SWD） | SYS → Serial Wire；`AF0` SWCLK/JTCK | 无上下拉，High | 永久保留；SWD 连接器靠 J1 现有排针，防松做法见方案 A | — | 同上 |
| W25Q16 片选禁用 | PA15（J2-r13 内列） | `GPIO_Output`，AF0 | **推挽，初始 High（3.3 V）**，No pull，Medium | `MX_GPIO_Init()` 最早强制写高；此后任何 SPI 初始化和复位恢复阶段均保持高。只做禁片选，不读写板载 Flash | — | — |
| HAL 时基 | 无外部引脚（TIM6 内部） | Timebase Source = **TIM6**；HAL Tick 1 kHz | 外设无引脚 | TIM6 在 APB1，计数时钟 84 MHz：`PSC=83`（1 MHz）、`ARR=999`（1 ms）；仅 `HAL_IncTick()`，不用于应用延时忙等 | — | `TIM6_DAC_IRQn` = **15**（HAL 时基专用，最低，不调用 RTOS API） |
| FreeRTOS 系统节拍 | 内核 SysTick 内部 | FreeRTOS 使用 SysTick（HAL 已改用 TIM6） | — | SysTick 1 kHz 给 FreeRTOS；`SysTick_IRQn` 与 `PendSV_IRQn` 置最低 **15**；不可与 TIM6 时基混用 | — | SysTick=**15**，PendSV=**15** |

#### 3.2.2 四路正交编码器（TIM1/TIM3/TIM4/TIM8，硬件 4 倍频，无 CPU 中断负担）

| 信号/功能 | 引脚（位置） | CubeMX 外设模式 / AF | 上下拉、速度、初态 | 外设参数 / 说明 | DMA Stream/Ch | NVIC 抢占优先级 |
|---|---|---|---|---|---|---:|
| FL 编码器 CH1（A） | PE9（J3-r10 外列） | TIM1 → Combined Channels → **Encoder Mode**；`AF1_TIM1` | AF 输入，**Internal Pull-Up**，VeryHigh；外设启动前计数初值 0 | TIM1 16 位，PSC=0，ARR=65535；Encoder Mode TI1/TI2，双沿计数 4×；软件读 CNT 做 32 位差值 | —（定时器硬件计数） | 不使能 TIM1 更新/捕获 IRQ：无 |
| FL 编码器 CH2（B） | PE11（J3-r9 外列） | TIM1 CH2；`AF1_TIM1` | AF 输入，Internal Pull-Up，VeryHigh | 同上；编码器统一 3.3 V 供电，信号不得上拉至 5 V | — | 无 |
| FR 编码器 CH1（A） | PA6（J3-r14 外列） | TIM3 → Encoder Mode；`AF2_TIM3` | AF 输入，Internal Pull-Up，VeryHigh | TIM3 16 位，PSC=0，ARR=65535，TI1/TI2 4×；84 MHz 定时器时钟只用于输入滤波 | — | 无 |
| FR 编码器 CH2（B） | PA7（J3-r14 内列） | TIM3 CH2；`AF2_TIM3` | AF 输入，Internal Pull-Up，VeryHigh | 同上 | — | 无 |
| RL 编码器 CH1（A） | PD12（J2-r6 外列） | TIM4 → Encoder Mode；`AF2_TIM4` | AF 输入，Internal Pull-Up，VeryHigh | TIM4 16 位，PSC=0，ARR=65535，TI1/TI2 4× | — | 无 |
| RL 编码器 CH2（B） | PD13（J2-r7 内列） | TIM4 CH2；`AF2_TIM4` | AF 输入，Internal Pull-Up，VeryHigh | 同上 | — | 无 |
| RR 编码器 CH1（A） | PC6（J2-r8 外列） | TIM8 → Encoder Mode；`AF3_TIM8` | AF 输入，Internal Pull-Up，VeryHigh | TIM8 16 位，PSC=0，ARR=65535，TI1/TI2 4×；完全避开 SD 座 PC8～PC12 | — | 无 |
| RR 编码器 CH2（B） | PC7（J2-r9 内列） | TIM8 CH2；`AF3_TIM8` | AF 输入，Internal Pull-Up，VeryHigh | 同上 | — | 无 |

> 以上 8 脚对应 `TIM1_ENC_FL`、`TIM3_ENC_FR`、`TIM4_ENC_RL`、`TIM8_ENC_RR`；`TIMx->PSC=0, ARR=65535`，`CCMR` 编码器模式 3（TI1/TI2 双沿），输入滤波初值可在上车时按噪声调 4～8，不改引脚/外设归属。若某型号霍尔编码器为开集输出，内部上拉已兜底；建议载板/线束侧预留 10 kΩ 上拉到 3.3 V 更稳。

#### 3.2.3 四路电机 PWM（2×双路 AT8236，共 8 通道 20 kHz）

| 信号/功能 | 引脚（位置） | CubeMX 外设模式 / AF | 上下拉、速度、初态 | 外设参数 / 说明 | DMA Stream/Ch | NVIC 抢占优先级 |
|---|---|---|---|---|---|---:|
| FL 电机 IN1 | PE5（J3-r21 内列） | TIM9 → PWM Generation CH1；`AF3_TIM9` | AF_PP，No pull，VeryHigh；**上电 CCR1=0 → 输出低** | TIM9 在 APB2 定时时钟 **168 MHz**：PSC=0，ARR=**8399** → 20.000 kHz；PWM1、高有效、预加载使能；两通道同定时器同步启动 | — | 不使能 TIM9 更新/刹车 IRQ：无 |
| FL 电机 IN2 | PE6（J3-r20 外列） | TIM9 PWM Generation CH2；`AF3_TIM9` | AF_PP，No pull，VeryHigh；CCR2=0 | 同上；BOOT/复位阶段外部 10 kΩ 下拉保证 IN1=IN2=0（滑行）；反转/刹车由软件占空比表实现 | — | 无 |
| FR 电机 IN1 | PB14（J3-r5 内列） | TIM12 → PWM Generation CH1；`AF9_TIM12` | AF_PP，No pull，VeryHigh；CCR1=0 | TIM12 在 APB1，定时时钟 **84 MHz**：PSC=0，ARR=**4199** → 20.000 kHz；PWM1、高有效、预加载；注意选 AF9，不是 SPI2 的 AF5 | — | 无 |
| FR 电机 IN2 | PB15（J2-r4 内列） | TIM12 PWM Generation CH2；`AF9_TIM12` | AF_PP，No pull，VeryHigh；CCR2=0 | 同上；`J3/J2` 跨排由 SSOT 锁定，位置以本表 J2-r4 内列为准 | — | 无 |
| RL 电机 IN1 | PB10（J3-r7 内列） | TIM2 → PWM Generation CH3；`AF1_TIM2` | AF_PP，No pull，VeryHigh；CCR3=0 | TIM2 在 APB1，定时时钟 **84 MHz**：PSC=0，ARR=**4199** → 20.000 kHz；只开 CH3/CH4，避开 CH1/CH2 冲突脚 | — | 无 |
| RL 电机 IN2 | PB11（J3-r6 外列） | TIM2 PWM Generation CH4；`AF1_TIM2` | AF_PP，No pull，VeryHigh；CCR4=0 | 同上 | — | 无 |
| RR 电机 IN1 | PA2（J3-r16 外列） | TIM5 → PWM Generation CH3；`AF2_TIM5` | AF_PP，No pull，VeryHigh；CCR3=0 | TIM5 在 APB1，定时时钟 **84 MHz**：PSC=0，ARR=**4199** → 20.000 kHz；只用 CH3/CH4，避开 PA0/PA1（K1/D2） | — | 无 |
| RR 电机 IN2 | PA3（J3-r16 内列） | TIM5 PWM Generation CH4；`AF2_TIM5` | AF_PP，No pull，VeryHigh；CCR4=0 | 同上 | — | 无 |

> **H 桥真值表（锁定）**：正转 `IN1=PWM, IN2=0`；反转 `IN1=0, IN2=PWM`；主动低侧刹车 `IN1=1, IN2=1`；滑行/休眠 `IN1=0, IN2=0`。同一半桥两输入由同一 20 kHz 定时器产生，**不允许把某个 IN 脚改成普通 GPIO 造成不同步**；CCR>ARR 可令通道恒高实现 1，CCR=0 恒低实现 0；启动顺序：GPIO 下拉有效→写 CCR=0→启动四定时器→使能通道→使能预装载。所有 PWM 线在驱动端/载板端加 10 kΩ 下拉到逻辑 GND。

#### 3.2.4 通信总线：CAN1、USART1、USART3、I2C1

| 信号/功能 | 引脚（位置） | CubeMX 外设模式 / AF | 上下拉、速度、初态 | 外设参数 / 说明 | DMA Stream/Ch | NVIC 抢占优先级 |
|---|---|---|---|---|---|---:|
| CAN1_RX | PD0（J2-r15 内列） | CAN1 → Activated（Master 模式非必需，Normal mode）；`AF9_CAN1` RX | AF 输入，Internal Pull-Up（或外部 10 kΩ 上拉至 3.3 V），VeryHigh | 接收发器 RXD（TJA1051T/3 或隔离模块逻辑侧 RXD）；1 Mbps，见 §4 精确参数 | —（CAN RX0 FIFO0 中断，不用 DMA） | `CAN1_RX0_IRQn` = **6**：取帧/清 RF0R，必要时 `...FromISR()` 通知 Task_Comm_Rx |
| CAN1_TX | PD1（J2-r15 外列） | CAN1 TX；`AF9_CAN1` TX | AF_PP，No pull，VeryHigh | 接收发器 TXD；空闲高（隐性）；经典 CAN 11-bit 标准帧，Normal 模式；自动重传使能、AutoBusOff 使能 | — | `CAN1_TX_IRQn` = **7**（若用发送邮箱中断；轮询发送可关）；`CAN1_SCE_IRQn` = **7**（错误/总线 off 管理，建议使能） |
| USART1_TX | PA9（J2-r11 外列） | USART1 → Asynchronous；`AF7_USART1` | AF_PP，No pull，VeryHigh；空闲高 | 备用高速串口，**460800 或 921600 bps**，8N1，无硬件流控；固定选 460800 作为默认，上位机可同改 921600 | **DMA2 Stream7 Channel4**，M→P，Normal，Byte，外设地址不增/内存递增；每次发完重装 | `DMA2_Stream7_IRQn` = **7**（若用 TX DMA；仅查标志/通知） |
| USART1_RX | PA10（J2-r11 内列） | USART1 RX；`AF7_USART1` | AF 输入，Internal Pull-Up，VeryHigh | 同上；开启 RXNE/IDLE 由 USART1 错误处理或直接 DMA 循环缓冲 | **DMA2 Stream2 Channel4**，P→M，Circular，Byte，内存递增；接收环形缓冲 | `DMA2_Stream2_IRQn` = **7**（HT/TC/错误；可 `FromISR()`）；`USART1_IRQn` 如需 =7 |
| USART3_TX | PD8（J2-r4 外列） | USART3 → Asynchronous；`AF7_USART3` | AF_PP，No pull，VeryHigh；空闲高 | VOFA+ 实时波形专口，**460800 bps**、8N1（上位机同设）；20 Hz JustFloat 小帧 | —（轮询/中断发送；不用 DMA，避免与 SPI2 的 DMA1 Stream3/4 抢流） | `USART3_IRQn` 如需发送中断 = **8**；纯轮询则关闭 |
| USART3_RX | PD9（J2-r5 内列） | USART3 RX；`AF7_USART3` | AF 输入，Internal Pull-Up，VeryHigh | 同上；预留调参命令/回显，不用时外设接收仍开而中断可关 | — | 同上（轮询/按需 =8） |
| I2C1_SCL | PB6（J2-r20 内列） | I2C1 → I2C；`AF4_I2C1` | **AF_OD 复用开漏**，外部 **2.2 kΩ～4.7 kΩ 强上拉到 3.3 V**（板载模块自带上拉须核算等效值），VeryHigh | 400 kHz Fast Mode（或 100 kHz 标准模式），7-bit 地址；仅 OLED / Class 1 ToF；<10 cm；BSP 内置 9 个 SCL 死锁恢复；轮询/简单阻塞足够 | —（不用 DMA；如需中断 `I2C1_EV/ER_IRQn` = **9**） | 默认轮询关闭 IRQ；若启用 EV/ER = **9** |
| I2C1_SDA | PB7（J2-r20 外列） | I2C1 SDA；`AF4_I2C1` | **AF_OD**，外部 2.2 kΩ～4.7 kΩ 上拉到 3.3 V，VeryHigh | 同上；上拉严禁接 5 V；示波器确认上升沿 <300 ns | — | 同上 |

> CAN 收发器控制引脚不占 MCU GPIO：TJA1051T/3 的 `S` 脚接 GND=Normal 模式，`VIO` 接 3.3 V、`VCC` 接 5 V 控制母线；若改用带 standby 引脚的隔离模块，按模块手册在模块侧固定使能，不挪用其他 GPIO。

#### 3.2.5 IMU 双后端（硬件二选一，引脚互不重叠）

| 信号/功能 | 引脚（位置） | CubeMX 外设模式 / AF | 上下拉、速度、初态 | 外设参数 / 说明 | DMA Stream/Ch | NVIC 抢占优先级 |
|---|---|---|---|---|---|---:|
| **A 档** USART2_TX | PD5（J2-r17 外列） | USART2 → Asynchronous；`AF7_USART2` | AF_PP，No pull，VeryHigh；空闲高 | 接维特成品 IMU RXD；默认 115200 bps、8N1（以出厂说明为准，可在初始化写寄存器配置）；只用于配置/查询，RX 连续 DMA 采数 | —（TX 轮询，不占 DMA；如需可另选 DMA1 Stream6 Ch4，本版不启用） | 无 |
| **A 档** USART2_RX | PD6（J2-r18 内列） | USART2 RX；`AF7_USART2` | AF 输入，Internal Pull-Up，VeryHigh | 接成品 IMU TX；成品模块 3.3 V TTL 输出，不可接 RS232/RS485 裸电平 | **DMA1 Stream5 Channel4**，P→M，Circular，Byte，内存递增；缓冲长度按最大帧长×2 的整数倍，如 256 B | `DMA1_Stream5_IRQn` = **6**（HT/TC/错误；`FromISR()` 通知 Task_IMU_Odom；须 ≥5） |
| **B 档** SPI2_SCK | PB13（J3-r5 外列） | SPI2 → Full-Duplex Master；`AF5_SPI2` | AF_PP，No pull，VeryHigh | SPI2 在 APB1=42 MHz；Prescaler=/8 → **5.25 MHz**（稳妥≤10 MHz；若确认 ICM-42688 走线短可用 /4=10.5 MHz），Mode 0（CPOL=0, CPHA=0），8-bit，MSB first，软件 NSS=Disable，CRC 关；裸芯最高读速率手册再核 | SCK 本身无 DMA；SPI2_RX/TX 见下 | SCK 无 |
| **B 档** SPI2_MISO | PC2（J3-r18 外列） | SPI2 MISO；`AF5_SPI2` | AF 输入级，No pull（模块侧可 10 kΩ 上拉），VeryHigh | 裸芯 SDO/ADO；先读 WHO_AM_I/CHIP_ID 验证通信 | **DMA1 Stream3 Channel0**，SPI2_RX，P→M，Byte，Normal/每次传输重装 | `DMA1_Stream3_IRQn` = **6**（RX 完成 `FromISR()` 交 Task_IMU_Odom） |
| **B 档** SPI2_MOSI | PC3（J3-r18 内列） | SPI2 MOSI；`AF5_SPI2` | AF_PP，No pull，VeryHigh | 裸芯 SDI/ASDI；1 kHz 采样用突发读寄存器组 | **DMA1 Stream4 Channel0**，SPI2_TX，M→P，Byte，Normal；可与 RX DMA 成对启动 | `DMA1_Stream4_IRQn` = **7**（TX 完成/错误，尽量短 ISR） |
| **B 档** SPI2_CS（软件片选） | PB12（J3-r6 内列） | `GPIO_Output`（不是 AF5 硬件 NSS！），AF0 | 推挽，**初始 High**，No pull（模块侧可 10 kΩ 上拉至 3.3 V），High | 软件控制片选：拉低→等 ≥tSU→DMA 全双工突发→拉高；不在传输中途被抢占打断；上电及复位空闲保持高。保留 PB12 作 CAN 模块 SPI 片选是 Pi 侧的事，与 MCU 本脚不冲突 | — | 无 |
| **B 档** IMU_INT | PE2（J3-r22 外列） | `GPIO_EXTI2`，AF0 | 输入，Internal Pull-Up，High（速度对 EXTI 非关键）；触发边沿 **Falling（下降沿）**，硬件消抖关闭（IMU 数据就绪脉冲） | 接裸芯 INT1 数据就绪；EXTI2 线只来自 GPIO port E pin2；ISR 清 PR 后 `vTaskNotifyGiveFromISR` 唤醒 Task_IMU_Odom，1 kHz 采数；若模块 INT 极性不同，仅改触发边沿宏不改引脚 | — | `EXTI2_IRQn` = **6**（`FromISR()`，≥5；不在 ISR 内读 SPI） |

#### 3.2.6 ADC1 五通道 DMA（3S 电压 + 4 路预留电流钩子）

| 信号/功能 | 引脚（位置） | CubeMX 外设模式 / AF | 上下拉、速度、初态 | 外设参数 / 说明 | DMA Stream/Ch | NVIC 抢占优先级 |
|---|---|---|---|---|---|---:|
| 3S 电池电压采样（必需） | PC0（J3-r19 外列） | ADC1 → **IN10**，Analog，AF0（模拟） | `GPIO_MODE_ANALOG`，No pull，无数字速度；序列 **Rank 1** | ADC1 12-bit，扫描模式，连续转换（或软件触发周期启动），DMA Circular；ADCCLK=APB2/4=21 MHz，采样时间 **480 cycles**；外部 47 kΩ(1%)/10 kΩ(1%) 分压 + 100 nF 到 AGND（12.6 V→2.2105 V，满量程留 3.3 V 余量），换算 `Vbat=ADC×3.3/4095×5.7`，用万用表两点校准 | **DMA2 Stream0 Channel0**，ADC1，P→M，Circular，HalfWord（16-bit 对齐），内存递增，缓冲 `uint16_t adc1_buf[5]` | `DMA2_Stream0_IRQn` = **8**（若用 HT/TC 通知 Task_Safety；只查标志可轮询；`FromISR()` 合法 ≥5） |
| 预留电流采样 1 | PC1（J3-r19 内列） | ADC1 → **IN11**，Analog | Analog，No pull；序列 **Rank 2** | 可选 4 路电流环钩子之一；外部电流传感模块输出须 0～3.3 V，严禁 >3.3 V/负压；不用时软件忽略该槽或线束端 0 Ω 接地 | 同上（同一 DMA2 Stream0 Ch0，5 半字循环） | 同上 |
| 预留电流采样 2 | PC4（J3-r13 外列） | ADC1 → **IN14**，Analog | Analog，No pull；序列 **Rank 3** | 同上（注意 PC4 仅 ADC12_IN14、非 ADC3；用 ADC1 完全合法） | 同上 | 同上 |
| 预留电流采样 3 | PC5（J3-r13 内列） | ADC1 → **IN15**，Analog | Analog，No pull；序列 **Rank 4** | 同上 | 同上 | 同上 |
| 预留电流采样 4 | PB0（J3-r12 外列） | ADC1 → **IN8**，Analog | Analog，No pull；序列 **Rank 5** | 同上（PB0 的 ADC12_IN8，不用于 TIM3_CH3 等 AF） | 同上 | 同上 |

> CubeMX 中若 ADC 的 5 个 Rank 暂不使用，可仍保留配置并忽略结果；`adc1_buf` 固定映射 Rank1→[0] PC0、Rank2→[1] PC1、Rank3→[2] PC4、Rank4→[3] PC5、Rank5→[4] PB0，禁止顺序错位。若用软件触发周期采样，DMA 配 Normal 并在 Task_Safety 中重启即可，引脚/通道不变。

#### 3.2.7 板载/赛场 HMI IO 与外部状态灯

| 信号/功能 | 引脚（位置） | CubeMX 外设模式 / AF | 上下拉、速度、初态 | 外设参数 / 说明 | DMA Stream/Ch | NVIC 抢占优先级 |
|---|---|---|---|---|---|---:|
| 板载心跳灯 D2（低有效） | PA1（J3-r17 内列） | `GPIO_Output`，AF0 | 推挽，No pull，Medium；**初始 High=灭**（板载 D2 经 510 Ω 接 3.3 V，拉低点亮） | 只作心跳，500 ms/1 s 翻转；不可接编码器/外部负载（板载 LED 已占用） | — | —（仅 Task_HMI_Debug 软件翻转） |
| 板载调试键 K1（低有效） | PA0（J3-r17 外列） | `GPIO_Input`，**不用 EXTI**，AF0 | 输入，Internal Pull-Up（板载 510 Ω 上拉至 3.3 V 并联无冲突），Medium | 按下=低；仅在 Task_HMI_Debug 50 ms 轮询+20 ms 消抖，可做本地测试/暂停；**不得配置 PA0 的外部中断**：PA0 与 PE0 共用 EXTI0 线，EXTI0 已专给 PE0 急停，两者不能同时作 EXTI 源 | — | — |
| 急停检测 ESTOP_DET | PE0（J2-r22 内列） | `GPIO_EXTI0`，AF0 | 输入，**No pull（禁止内部上/下拉干扰外部 4.7 kΩ 上拉）**，High；触发 **Rising（上升沿）**；外部 4.7 kΩ 上拉到 3.3 V + 100 nF 到 GND | 接急停按钮的独立 **NC 辅助信号触点**：正常闭合到 GND=低；拍下/断线=释放到高→上升沿。ISR 清 PR 后 `FromISR()` 通知 Task_Safety 立即封锁 PWM、上报 ESTOP_FAULT。**仅 3.3 V 干接点，不接 12.6 V/20 A 主回路**；主回路另由硬件总开关直接断总正（详见方案文档）。重新上电时若按钮仍拍下则 PE0=高，启动即进安全故障 | — | `EXTI0_IRQn` = **5**（最高应用级，等于 RTOS 系统调用门限，允许 `FromISR()`） |
| 外部发车键 START_KEY | PE3（J3-r22 内列） | `GPIO_Input`，AF0，不用 EXTI | 输入，Internal Pull-Up，Medium；外部为常开按钮到 GND，按下=低 | Task_HMI_Debug 50 ms 轮询、20 ms 消抖后送 Task_Logic_FSM；非实时硬停路径；线长>20 cm 时按钮端并 100 nF | — | — |
| 红/白阵营拨码 TEAM_SEL | PE4（J3-r21 外列） | `GPIO_Input`，AF0，不用 EXTI | 输入，Internal Pull-Up，Medium；外部拨码/开关接地为 0，断开为 1 | 上电读取并每 20 ms 周期采样，软件定义白/红逻辑及消抖；接触式拨码，不接电机线；类型/颜色丝印清楚 | — | — |
| 蜂鸣器驱动 BUZZER | PB1（J3-r12 内列） | `GPIO_Output`，AF0 | 推挽，No pull，Medium；**初始 Low=静音**；外部 10 kΩ 下拉到 GND 兜底 | 高电平=响（驱动 3.3 V 兼容、带 NPN/N-MOS 三极管与续流二极管的有源蜂鸣器模块，模块输入阻抗足够高）；**禁止 GPIO 直接灌/拉蜂鸣器线圈电流**；如用低电平触发模块需改 `BUZZER_ACTIVE_LEVEL` 并同步初始电平 | — | — |
| 外部状态灯驱动 EXT_LED | PE1（J2-r22 外列） | `GPIO_Output`，AF0 | 推挽，No pull，Medium；**初始 Low=灭**； | 驱动外部 3.3 V 兼容状态灯模块/三极管栅极（高有效）；若直接接 LED 必须串联限流电阻，不得用 IO 直接推大电流灯珠；赛前标识灯与阵营颜色联调 | — | — |

### 3.3 四处板级排雷与禁接清单（红线）

| 排雷编号 | 板载器件 / 网络 | 涉及引脚 | 结论与操作 |
|---|---|---|---|
| M1 | **W25Q16 SPI Flash** | `PA15=CS`（J2-r13 内）、`PB3=SCK`（J2-r19 内）、`PB4=MISO`（**未引出到排针**）、`PB5=MOSI`（J2-r19 外） | 绝不把编码器、外部 SPI1、PWM 等接到这组脚；`PB3/PB5` 不配置、不外接；`PB4` 排针上根本不存在，原厂封装也没有该对外脚；固件上电第一件事把 `PA15` 推挽拉高禁片选，调试时可用万用表/逻辑分析仪确认 PA15 高、PB3/PB5 无翻转。 |
| M2 | **板载 LED D2** | `PA1`（J3-r17 内），经 510 Ω 接 3.3 V，低电平点亮 | 只作心跳指示灯；PA1 初始高（灭），周期性拉低闪烁；不可接编码器（其默认 TIM2_CH2/TIM5_CH2 复用也不可用）。 |
| M3 | **板载按键 K1** | `PA0`（J3-r17 外），经 510 Ω 上拉至 3.3 V，按下接地 | 仅本地调试键，GPIO 输入轮询；不可接编码器（TIM2/TIM5 CH1 不用）；不可与 PE0 同时开 EXTI0，EXTI0 归 PE0。 |
| M4 | **TF/SD 卡座** | `PC8、PC9、PC10、PC11、PC12、PD2`（引脚位置见 §3.1 表） | 原理图连至卡座、无上拉不插卡悬空；本次全部不配置、不接线、不用于任何外设，特别避开 TIM8_CH3/CH4（PC8/PC9）、USART3 复用候选、SDIO。比赛时卡座内不插卡。 |
| M5（补充） | BOOT/USB/晶振/模拟参考 | `BOOT0`（J1 短 3V3 可进 ISP，正常 10 kΩ 下拉）、`PB2/BOOT1` 10 kΩ 下拉、`PA11/PA12` 板载 Micro-USB、`PC14/PC15` 板载 32.768 kHz 晶振、`VDDA/VREF+` | 不挪作 GPIO/外接负载；BOOT0 保持低；USB 供电与外部 5 V 控制母线二选一，不得同时反灌；VREF+/VDDA 不从排针带载；PB2 在封装内已处理。 |

### 3.4 资源占用汇总核对

| 资源 | 分配 | 是否冲突 |
|---|---|---|
| TIM1 / TIM3 / TIM4 / TIM8 | FL / FR / RL / RR 编码器 Encoder Mode | 零冲突；不复用其他功能 |
| TIM2 CH3/4、TIM5 CH3/4、TIM9 CH1/2、TIM12 CH1/2 | 8 路 20 kHz PWM（RL、RR、FL、FR 各两路） | 零冲突；避让 PA0/PA1/PB3 |
| TIM6 / SysTick / PendSV | HAL 时基 / FreeRTOS Tick / 任务切换 | 分离正确 |
| CAN1 PD0/PD1 | 1 Mbps 主总线 | 与 USB/CAN 备选无关；无 DMA 占用 |
| USART2 PD5/PD6 | A 档成品 IMU（RX DMA1_S5C4） | 与 SPI2 不重叠 |
| SPI2 PB13/PC2/PC3 + PB12 GPIO + PE2 EXTI2 | B 档裸芯 IMU（RX DMA1_S3C0、TX DMA1_S4C0） | 与 PB14/PB15 的 TIM12 不冲突（未用 SPI2 复用 PB14/PB15） |
| USART1 PA9/PA10 | 备用高速口（DMA2_S7C4 TX / DMA2_S2C4 RX） | 与 USART2/SPI2 不同 DMA 流 |
| USART3 PD8/PD9 | VOFA+ 调参 | 无 DMA 占用 |
| I2C1 PB6/PB7 | OLED/Class 1 ToF 低速外设 | 不与 SPI2/PWM 重叠 |
| ADC1 PC0/PC1/PC4/PC5/PB0 | 电压+4 电流钩子（DMA2_S0C0） | 不与 PWM/编码器复用冲突（PB0 不选 TIM3_CH3） |
| GPIO 输出/EXTI | PA1、PA0、PE0(EXTI0)、PE3、PE4、PB1、PE1；PA15 禁 Flash；PB12 SPI CS；PE2(EXTI2) | 除 PE0/PA0 共用 EXT I0 的硬件线已通过 PA0 不用 EXTI 规避外，零冲突 |

---

## 4. CubeMX 时钟树与 CAN1 精确参数

### 4.1 RCC 与时钟树（HSE=8 MHz，外部晶振）

| 时钟树节点 | CubeMX 设置 | 计算/结果 | 核对要点 |
|---|---|---|---:|
| RCC 高速时钟 | HSE → **Crystal/Ceramic Resonator** | 板载 Y2 **8 MHz** | 不选 BYPASS；固件 `HSE_VALUE = 8000000U`；若旧工程默认 25 MHz 必须改回 8 MHz |
| RCC 低速时钟 | LSE → Crystal/Ceramic Resonator（可选启用 RTC） | 板载 Y1 32.768 kHz（PC14/PC15） | 仅给 RTC/LSE，不作 PLL 源，不挪用 PC14/PC15 |
| PLL Source Mux | HSE | 8 MHz | — |
| PLLM | **8** | 8 MHz / 8 = **1 MHz** VCO 输入 | 必须在 1～2 MHz 推荐输入范围 |
| PLLN | **336** | VCO = 1 MHz × 336 = **336 MHz** | 100～432 MHz 合法 |
| PLLP | **2** | PLLCLK = 336 / 2 = **168 MHz** | SYSCLK 主频 |
| PLLQ | **7** | 336 / 7 = **48 MHz** | 48 MHz 域（USB/SDIO/RNG 等）准确 |
| System Clock Mux | PLLCLK | **SYSCLK = 168 MHz** | 不上 180/200 MHz |
| AHB Prescaler | /1 | HCLK = **168 MHz** | Cortex-M4 FPU 全速；Flash latency **5 WS**，Prefetch/Instruction cache/Data cache 全开 |
| APB1 Prescaler | **/4** | PCLK1 = **42 MHz**（上限 42 MHz） | APB1 Timer clocks = **×2 = 84 MHz**（TIM2/3/4/5/6/12/13/14 等）；CAN1 内核时钟 = **42 MHz** |
| APB2 Prescaler | **/2** | PCLK2 = **84 MHz**（上限 84 MHz） | APB2 Timer clocks = **×2 = 168 MHz**（TIM1/8/9/11 等）；ADC 预分频 /4 → ADCCLK 21 MHz（≤36 MHz） |
| RTC Clock Mux | LSE（如启用） | 32.768 kHz | 与主 PLL 无关 |
| USB/SDIO/RNG | PLLQ 48 MHz | 48 MHz | 板载 USB 不主动用作数据，但保持合法配置 |

> 关键结果与 SSOT §2.1 完全一致：**SYSCLK 168 MHz、APB1 42 MHz（定时器 84 MHz）、APB2 84 MHz（定时器 168 MHz）、USB 48 MHz**。若 CubeMX 的 HSE 输入框显示 25 MHz，改回 8.0000 后重新核对 PLL 数值；时钟图实际输出以生成代码/示波器 MCO 验证。

### 4.2 FreeRTOS 时基与 SysTick/TIM6 分工

1. CubeMX `SYS → Timebase Source` 选 **TIM6**；`SYS → Debug` 选 **Serial Wire**（释放 PA15/PB3 的 JTAG 占用但不改它们为普通输出，PA15 由 GPIO 强制高）。
2. 生成 FreeRTOS 后确认：`HAL_InitTick()` 走 TIM6_DAC_IRQHandler；SysTick 由 FreeRTOS 配置为 1 kHz。`NVIC_PRIORITYGROUP_4`；`configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY=5`；断言检查所有 FreeRTOS 中断优先级数值 ≥5。
3. `TIM6` 参数：APB1 定时时钟 84 MHz，`PSC=83`，`ARR=999`，更新周期 = 84 MHz/(84×1000) = 1 kHz；TIM6_DAC 抢占优先级 15。

### 4.3 CAN1 1 Mbps 位时序（零误差）

| 参数 | 数值 | 说明 |
|---|---:|---|
| CAN 内核时钟源 | APB1 = **42 MHz** | 不做额外分频，CubeMX Clock Configuration 中 CAN1 时钟 42 MHz |
| Prescaler（BRP） | **3** | 时间份额 `tq = Prescaler / f_APB1 = 3 / 42 MHz = 71.4286 ns` |
| Sync Segment | 1 tq | 固定 |
| SJW | **1 tq** | `CAN_SJW_1TQ`；同步跳转宽度 1 tq |
| BS1（TimeSeg1） | **11 tq** | `CAN_BS1_11TQ`（Propagate + Phase1） |
| BS2（TimeSeg2） | **2 tq** | `CAN_BS2_2TQ`（Phase2） |
| 每位总时间份额 | 1 + 11 + 2 = **14 tq** | `t_bit = 14 × 71.4286 ns = 1.000000 µs` |
| 波特率 | 42 MHz / (3 × 14) = **1.000000 Mbps** | 位误差 **0%** |
| 采样点 | (1 + 11) / 14 = **85.714%** | 约 **85.7%**，留 2 tq 给 Phase2，适合 1 Mbps 短总线 |
| 模式/帧 | Normal；Loopback OFF；Silent OFF；AutoBusOff ON；AutoWakeUp 可开；AutoRetransmission ON；ReceiveFifoLocked OFF；TransmitFifoPriority 可 ON | 标准 11-bit ID（`CAN_ID_STD`）；RX FIFO0；过滤器配置在初始化/协议层文档 |
| 寄存器快速自检（参考） | `CAN_BTR = 0x001A0002` | SJW=0 字段(1tq)，TS2=1 字段(2tq)，TS1=10 字段(11tq)，BRP=2 字段(3)；以 CubeMX 生成 `HAL_CAN_Init` 结果为准，用于读回核对，不手改寄存器绕过初始化 |

> 若读回不是 42 MHz/3/11/2，先检查 APB1 分频（应为 /4）、CAN 时钟源和 CubeMX 的 Prescaler 是否被误填成 6（会得 500 kbps）或 BS1=10/BS2=3。总线物理层两端各 120 Ω、双绞线、终端总阻值约 60 Ω 的测量方法见配套方案文档。

### 4.4 CubeMX 初始化顺序红线（防止上电误动作）

1. `HAL_Init()` → 时钟配置（HSE 8 M→168 M）→ GPIO/AF 初始化；**最先**把 PA15 置推挽高（W25Q16 禁片选）并把 8 路 PWM 定时器通道 CCR 清 0；外部 10 kΩ 下拉确保 AT8236 IN1/IN2 在 MCU 复位期间为 0/0。
2. 初始化 SWD、TIM6、编码器、PWM 定时器（先写 CCR=0，再 `HAL_TIM_PWM_Start` 并保持主输出使能；AT8236 逻辑输入无需互补/死区，两路同一定时器同刻启动）。
3. 初始化 GPIO/EXTI（PE0 EXTI0 优先、PE2 EXTI2、按键/拨码输入）、ADC1+DMA、I2C1、USART2/SPI2 二选一后端、USART1/3、CAN1。
4. 创建 FreeRTOS 任务/队列/信号量后才开依赖 RTOS 的 NVIC 中断（`HAL_NVIC_EnableIRQ`）；`Task_Safety` 上电先核查 PA15 高、急停/电压状态，进入 `BOOT_CHECK → SAFE_IDLE` 后才允许进入 `ARMED_RUN`。
5. 禁止在 CubeMX 中额外勾选未列出的外设（USB Host/Device、SDIO、FSMC、ETH、DCMI、SPI1、TIM10/11/13/14 输出等）以免复用表冲突；GPIO 未用引脚默认 Analog/不生成上拉；VBAT/BOOT0 按原板硬件处理。

---

## 5. 自检结论

- 本文档 §1 预算/红线、§2 质量与尺寸、§3 引脚/排针/AF/GPIO/DMA/NVIC、§4 时钟/CAN 均与 `docs/01-电控总体架构规划.md` 锁定项一致；**46 个已分配 MCU 信号脚零复用冲突**，4 处板级排雷（W25Q16 组、PA1/D2、PA0/K1、PC8～PC12/PD2 SD 座，以及 PB4 未引出）显式列出并全部规避。
- 文中质量/价格是估算口径，到货需过秤与做 5 A 满载、12.6 V 动力母线带载、上电时序和总线终端实测；实测结果由后续装车联调文档回填，不将估算对外表述为实测。
