# Tools/tuning — 轮速环离线分析原型

> **仅离线。** 本目录中的代码只读取本地遥测/日志并写报告；不会打开串口或 CAN、烧录固件、修改 `Control/control_config.h`、写电机参数或控制电机。合成 CSV 与报告都不是实车实测。

本工具面向本仓四轮增量 PI 轮速环，把“采集 CSV → 数据校验/标准化 → 指标 → 闭环等效 FOPDT 拟合 → 有限单变量候选排序 → 中文 Markdown/JSON 报告”做成可重复 CLI。算法为原创轻量实现，**不是 SimpleFOC / VESC / ODrive / Optuna 等第三方代码移植**；调研与借鉴来源见 [`docs/08-AI辅助调车闭环工具链调研与落地方案.md`](../../docs/08-AI辅助调车闭环工具链调研与落地方案.md)。

## 1. 运行环境与文件

- Python **3.10+**；本机验证 Python `3.15.2`。
- **只用标准库**（`csv/json/math/statistics/struct/argparse/dataclasses/...`）。不需要 `numpy/scipy/pandas/matplotlib/pytest/optuna`。
- 从仓库根目录运行；在中文路径下已验证。
- 文件：
  - `wheel_tune.py`：CLI 入口。
  - `wheeltune/telemetry.py`：CSV 解析、VOFA 10 通道/通用 JustFloat 解码、candump 检查解码。
  - `wheeltune/metrics.py`：阶跃响应指标与轮间均衡。
  - `wheeltune/modeling.py`：200 Hz 增量 PI + FOPDT 离线仿真、闭环等效拟合、候选排序、SIMC/IMC-PI 公式辅助。
  - `wheeltune/advisor.py` / `report.py`：确定性诊断、下一步实验、中文报告渲染。
  - `tests/test_wheel_tune.py`：`unittest` 自测。
  - `examples/demo_air_20hz.csv`、`examples/demo_report/`：由 `simulate` 生成并由 `analyze` 实际产出的合成样例，**非实车数据**。

## 2. 三条命令，先看合成样例

```powershell
# 生成四轮有差异的合成阶跃 CSV（默认 20 Hz、0→150→0、带已知对象和噪声）
python Tools/tuning/wheel_tune.py simulate --out Tools/tuning/examples/demo_air_20hz.csv

# 离线分析：生成 report.md / report.json / normalized.csv
python Tools/tuning/wheel_tune.py analyze Tools/tuning/examples/demo_air_20hz.csv `
  --outdir Tools/tuning/examples/demo_report --profile air

# 17 个标准库单测
python -m unittest discover -s Tools/tuning/tests -v
```

CSV 的 8 个回传轮速/目标列是必须的；PWM、母线电压、航向是可选列。合成默认基线从当前 `Control/control_config.h` 的六个宏只读解析（`KP=0.40, KI=12.0, FF=4.0, FF_MIN=2.0, DT=0.005, MAX_PWM=100.0`）。**如果 CSV 对应的烧录固件覆盖过宏、调过参或来自另一提交，必须显式传基线**：

```powershell
python Tools/tuning/wheel_tune.py analyze path\to\capture.csv --outdir path\to\out `
  --profile air --kp 0.40 --ki 12.0 --ff 4.0 --ff-min 2.0 --pwm-limit 40
```

`--pwm-limit 40` 对应台架命令把动态限幅设在 40% 的试验；PWM 达限幅比例按该值的 98% 统计，仅当 CSV 确实含四路 `*_pwm_pct` 时才有值。默认 `--profile air`（Rise≤300 ms、超调<10%、稳态误差<3%、均衡<5%，沿用 `docs/04` 队内门槛）；`--profile loaded` 的 Rise 门槛为 450 ms；`--profile custom` 需用 `--rise-limit-ms` 等参数覆盖门槛。

## 3. 输入 CSV 格式与数据处理

### 3.1 列名

直接接受 `docs/04` §3.7 的 VOFA 回传模板（大小写、前后空格、连字符/空格宽松处理）：

```csv
t_ms,FL_tgt_rpm,FR_tgt_rpm,RL_tgt_rpm,RR_tgt_rpm,FL_meas_rpm,FR_meas_rpm,RL_meas_rpm,RR_meas_rpm,yaw_deg,vbat_V
```

也接受规范化名字：

```csv
t_s,FL_target_rpm,FR_target_rpm,RL_target_rpm,RR_target_rpm,FL_actual_rpm,FR_actual_rpm,RL_actual_rpm,RR_actual_rpm,vbus_v,yaw_deg
```

- 时间：`t_s`（秒）或 `t_ms`（毫秒），只允许其中一种；其余必填转速用 rpm。四轮顺序固定 `FL / FR / RL / RR`。
- 实测别名：`FL_meas_rpm`、`FL_actual_rpm`、`FL_rpm`；目标别名：`FL_tgt_rpm`、`FL_target_rpm`。
- 可选 PWM：四路 `FL_pwm_pct...RR_pwm_pct`（也接受 `*_pwm`、`*_duty_pct`），带符号 PWM 百分比；必须四轮齐全。当前 VOFA 10 通道没有这些列。
- 可选：`vbat_V`/`vbus_v`/`bus_v`；`yaw_deg`；由 candump 解码出的 `vx_mm_s` 等检查列（分析器不依赖）。
- 未知列忽略并在处理统计中列名；以 `#` 开头的注释行（允许位于表头前）与空行跳过；只读 UTF-8/UTF-8-BOM。
- **VOFA 的 10 通道顺序**（只校验，固件保持原样）：`ch0..3=FL/FR/RL/RR 目标 rpm`，`ch4..7=FL/FR/RL/RR 实测 rpm`，`ch8=yaw_deg`，`ch9=vbat_V`。

### 3.2 校验与缺失

| 情况 | 行为 |
|---|---|
| 缺时间、缺任一轮目标或实测列 | 退出码 2，明确列名；不补造数据 |
| 非数值/非 UTF-8/空文件/少于 8 样点 | 退出码 2 |
| `NaN`/空串等实测缺失（内部孤立点） | 允许最多 `--max-gap-samples`（默认 2）个连续缺失，按样点位置线性插值并**计数**；超过上限或位于首尾则判为数据错误 |
| 目标、时间或 PWM 缺失 | 一律按错误处理；命令目标、时间轴和占空比不猜测 |
| 时间戳倒序 | 按时间排序并告警；重复时间戳保留首行并计数告警 |
| 采样间隔 >2.5×中位间隔 | 标记 `irregular_sampling` |
| 平均采样率 <40 Hz | 标记 `low_sample_rate`；20 Hz 只有约 50 ms 时间分辨率，只适合粗诊，不作为 Stage 3 放行证据 |
| 原始 CSV | 保持原始字节；报告记录完整 SHA-256；`normalized.csv` 是另存的标准列副本（仍为 UTF-8） |

## 4. 指标口径（与报告一致）

每个文件取每轮**第一个显著上升沿**（按初始基线与最大偏差自动决定正/负方向），用归一化后的带符号速度计算；可带后续回零（回零为可选）。默认参数：`min-step-rpm=10`、`steady-window-s=0.3`、`band-fraction-percent=5`。

- 阶跃起点 `t_cmd_start`：记录目标从低平台升至高平台的 5% 处（线性插值）。
- `rise_time_s`：实测 10%→90% 时间；100% 为“阶跃前实测中值 → 高目标平台中值”，10%/90% 作线性插值。未在目标离开高平台前达到 90% 则 `null`。
- 目标斜坡：如果记录目标跨多个中间样点缓慢上升并占显著时间，则告警 `target_is_ramp_not_ideal_step`；此时 Rise/Settling 含目标规划，不应把责任全归内环。
- `overshoot_pct = max(0, 峰值实测 − 高目标平台中值) / (高目标平台中值 − 阶跃前实测中值) × 100%`；峰值只在目标离开高平台前统计。没有正向超调返回 0，不代表响应已达标（还需看 90% 是否达到）。
- `settling_time_s`：进入高目标 ±`band_fraction`×阶跃幅值带且此后直到高平台结束不再离开的首个时刻，减去 `t_cmd_start`；不满足则 `null`。默认 5% 带，可在 CLI 改成 2% 或 10%。
- 稳态窗：目标离开高平台前的最后 `steady_window_s`（默认 0.3 s，`docs/04` 口径）。`steady_error_pct = |mean(actual) − mean(target)| / |mean(target)| × 100%`；同时给带符号 `steady_error_signed_rpm`（正=实测高于目标）与保持均值。保持窗不足会告警，仍用可用末段。
- 轮间均衡：同一保持窗各轮平均实测 `(max−min)/|四轮均值|×100%`；仅当四轮保持目标极差 ≤5% 时 `applicable=true`，否则不拿它评价转向/差速工况。
- 振荡：达到 90% 后的有效方向反转次数（阈值 `max(1% 阶跃幅值, 0.25 rpm)`，过滤微小量化抖动）；另报稳态窗实测峰峰占平均目标百分比。反转次数不是阻尼比。
- 饱和：若 CSV 无 PWM，仅给出 `plateau_limited_suspected`（未达 90% 或稳态误差 >5%）与说明，**尚不可确认电气饱和**；有 PWM 时报告 `pwm_rail_fraction`（|PWM|≥0.98×`--pwm-limit` 的响应窗样点占比）。
- 供电：`vbat_V`/`vbus_v` 可用时，报告阶跃窗最低值与相对阶跃前基线跌落；低于 `--vbus-min-v`（默认 10.8 V，沿用队内 3S 受载验收门槛）标警。
- 回零：目标返回低平台后，实测进入低目标 ±5% 阶跃幅值带并保持的 Settling（从目标下穿 95% 处计）、末段残差均值和方向反转；没有回零的目标则 `return=null`。
- 队内门槛检查只是离线 `flags`；输入采样不够、基线不明或模型低置信时，不应当作为实车验收证据。

## 5. FOPDT 等效拟合与候选排序

### 5.1 模型与边界

离线替代模型：

```text
tau * dy/dt + y = K * u(t - theta)
```

`K` 为 rpm/%，`tau` 为秒，`theta` 为纯滞后秒。控制器按本仓 `incremental_pi_step_limited()` 的差分结构（`dt=0.005 s`、增量 PI、目标方向 FF、对称限幅与基值钳位）在离线重放；目标样本间零阶保持，内部 200 Hz。对每轮分别拟合 `K/tau/theta`（有界粗网格 + 三阶段局部搜索，最小二乘），返回 `R²` 和 `NRMSE% = RMSE / (max(actual)−min(actual)) × 100%`。

置信规则（仅拟合质量，不是硬件稳定性）：

- `high`: `R² ≥ 0.90` 且 `NRMSE ≤ 8%`
- `medium`: `R² ≥ 0.75` 且 `NRMSE ≤ 15%`
- `low`: 其余；四轮任一 `low` → 不输出数值候选

**关键限制**：输入是闭环 `target→rpm` 而非 `PWM→rpm`，所以拟合的是“控制器 + 被控对象”的等效闭环行为。参数 `K/tau/theta` 不可直接当作真实电机开环传函，也不据此外推任意大幅度的增益；无 PWM/相电流/更高采样时，稳定裕度和饱和裕度未知。

### 5.2 候选搜索与安全

- 只对 `Kp`、`Ki` 之一做小范围有限行搜索：`Kp×{0.6,0.7,0.8,0.9,1.1,1.25,1.4,1.6}` 固定 `Ki`；或 `Ki×{0.25,0.4,0.6,0.8,1.2,1.5,2.0,2.5}` 固定 `Kp`。`FF`、`FF_MIN_RPM`、PWM 限幅、控制周期、目标轨迹不变，且强制参数边界（Kp≤max(0.8,2×基线)、Ki≤max(30,2.5×基线)）。
- 在四轮拟合模型上重放原目标轨迹并评分（Rise、超调、稳态误差、Settling、尾峰峰、反转次数加权；越差越大）。只保留相对替代模型基线改善 ≥2% 的单变量候选，输出前 3 名及预测门槛三项。
- 报告第一名只是“下一步单变量假设”，`next_experiment.hardware_applied=false`、`requires_human_approval=true`。**不会写任何 GPIO/PWM/CAN/串口，不会修改任何宏。**
- 四轮都达不到至少 `medium` 时，没有数值候选；若指标可算，仅给明确标注的启发式假设，或优先提示排查机械、供电/采样问题。
- 若输入包含四路 PWM 且未来改造成开环日志，`simc_imc_pi()` 提供教科书 SIMC/IMC-PI 初值公式：`Kc=τ/[K(λ+θ)]`，`Ti=min(τ,4(λ+θ))`，`Ki=Kc/Ti`，`λ=max(θ,0.1τ)`。**当前 VOFA 无 PWM，CLI 的候选排序没有套用此开环公式**；IV 曲线上的开环 K 还需稳态/扫频验证。

## 6. 适配器

### 6.1 原始 JustFloat → CSV

```powershell
python Tools/tuning/wheel_tune.py decode-justfloat `
  --input path\to\raw.bin --output path\to\decoded.csv --rate-hz 20
```

- 仅 10 通道：每帧 10×小端 float32 + `00 00 80 7F`；N 个通道的库函数 `decode_justfloat(raw, channels=N)` 亦可自测。
- 对帧尾前的噪声：丢弃前面多余字节、取紧邻帧尾的 40 B 作为候选；长度不足、非有限值（NaN/Inf）的帧丢弃并计数，不零填充。
- **JustFloat 无时间戳**：`--rate-hz` 是显式假定（例按当前 `Task_HMI_Debug` 50 ms 周期传 20）；必须与真机实际发送节拍核对。导出时间列 `t_ms` 后即可作为 `analyze` 输入。工具不会从串口实时抓包；原始字节流须先由外部采集（如 VOFA+ 原始录制、调试下载等）得到。

### 6.2 candump → 检查 CSV（不直接作为 analyze 输入）

```powershell
python Tools/tuning/wheel_tune.py decode-candump `
  --input path\to\can.log --output path\to\can_decoded.csv
```

- 支持标准 candump 文本：`(timestamp) iface ID#HEXDATA`，经典帧 DLC=8 的 `0x202/0x203/0x204`；解码 `0x203` 四轮 rpm×10 小端 int16→rpm，`0x202` 速度，`0x204` 电压/状态/故障/堵转；未知/畸形行计数。
- **CAN 上行没有每轮目标 rpm、PWM 或电流**。因此输出 CSV 缺目标列，`analyze` 会明确报告缺列错误；它用于核对通信/故障/轮速和供 PlotJuggler 等绘图。要测阶跃需要同时有目标与实测（例如 VOFA 导出或将来的同步调试构建），本次保持 CAN 协议与现有脚本不变。

## 7. 报告输出与当前样例

`analyze` 在 `--outdir`（默认 `输入同目录/<stem>_tuning_report/`）写：

- `report.json`：供人/LLM 程序化消费的结构化证据，包含源文件哈希、基线来源、处理统计、四轮指标、拟合置信、模型预测、候选列表、诊断和人工批准标志。
- `report.md`：中文报告，包含口径、表格、下一步与限制。
- `normalized.csv`：校验/插值后的规范列副本，便于其他绘图工具读取。

本机合成样例（`demo_air_20hz.csv`，仅合成，**不是实车数据**）的实际结果：

- 41 样点、20.00 Hz；FL/FR/RL/RR 超调分别 13.61/11.47/8.61/12.17%，Rise 171.5/209.0/252.6/176.9 ms，四轮均衡差 1.49%。
- 四轮闭环等效拟合均为 `high`（R²≈0.9994–0.9997，NRMSE 0.61–0.81%）。
- 第一名离线候选：仅 `KI 12.0 → 3.0`；替代模型预测最大 Rise 273.4 ms、最大超调 7.86%、最大稳态误差 1.68%。该候选的预测三项均在离线门槛内，但仍只是**待人工批准、待实车复测**的假设。
- 报告明确标记：20 Hz 分辨率不足、没有 PWM、仅离线；全部真实硬件项目待做。

## 8. 自测覆盖（已实际运行）

```text
python -m unittest discover -s Tools/tuning/tests -v
Ran 17 tests ... OK
```

覆盖：VOFA 列名/毫秒→秒、单点插值与超限/边界按错误处理、坏数值/重复时间、解析一阶 10–90% 与 5% 稳定时间、二阶超调/负阶跃、尾部振荡与斜坡提示、PWM 达限幅、轮间不均衡、无效阶跃按错误处理、SIMC/IMC 数值公式、仿真确定性/限幅、均匀对象拟合恢复、随机不合理数据低置信不出候选、JustFloat 噪声/坏帧/NaN 重同步与 CLI、candump 黄金帧、合成→分析端到端/哈希、CLI 错误路径与 Markdown 降级路径。

## 9. 许可与归属

本目录全部代码/测试/文档为本次工作原创，仅依据本仓公开的控制公式、协议格式与调研到的公开算法思想独立重写；**没有复制第三方源代码、模板、数据或二进制**。`examples/demo_*` 是标准库 `random.Random(7)` 与 `simulate` 生成的合成数据，无外部素材。参考链接及各自许可证（MPL-2.0 / MIT / BSD-3-Clause / GPL-3.0 / Apache-2.0 等）见 `docs/08`，本目录不打包那些项目。
