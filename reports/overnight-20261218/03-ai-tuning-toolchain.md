# 03 · AI 辅助轮速环调车工具链调研与落地交付

**负责人**：ds-tuning-scout  
**日期**：2026-12-18（Asia/Shanghai）  
**基线**：`work/overnight-20261218` @ `f5cd0da`；未提交、未改动任何既有源码/测试/配置/文档。

## 1. 交付结论

已把“采集后怎么判断、怎么给出下一步单变量候选、怎么防止把 AI/自动优化当成实车自动驾驶”做成一套**立即可跑的原创离线工具**，并完成真实网页/官方文档/GitHub 仓库的许可证、活跃度与适配性调研。

- **首选组合**：现有 VOFA+ 1.5.2（10 通道 JustFloat，20 Hz）负责实时看/录制；CSV 交给 [Tools/tuning/wheel_tune.py](../../Tools/tuning/wheel_tune.py)；需要更舒服的离线多曲线对比时可选 PlotJuggler 4.2.1（MPL-2.0）。完善配置的杠杆是以后在调试构建里同步记录 **PWM/电流/状态与更高频目标+实测**，优先于引入贝叶斯优化/RTOS 跟踪器。
- **AI 角色**：确定性分析器产出结构化 JSON + 中文报告；LLM 只做解释、复盘和生成待审批的单变量实验单，不读控制内环、不直接发 PWM/目标，也不自动改参。当前原型不调用 LLM，不虚报“AI 自动调参”。
- **硬件边界**：未连接实板/实车；候选是离线替代模型排序，非实测结论。现有系统无在线写增益接口，后续仍需人工批准→改 `Control/control_config.h` 单宏→重编/重烧→受控复测。

## 2. 原型文件与用法

| 文件 | 说明 |
|---|---|
| [Tools/tuning/wheel_tune.py](../../Tools/tuning/wheel_tune.py) | 纯标准库 CLI：`analyze` / `simulate` / `decode-justfloat` / `decode-candump` |
| [Tools/tuning/wheeltune/](../../Tools/tuning/wheeltune/) | 原始实现：telemetry、metrics、modeling、advisor、report、cli |
| [Tools/tuning/tests/test_wheel_tune.py](../../Tools/tuning/tests/test_wheel_tune.py) | 17 个 `unittest`，实际运行全过 |
| [Tools/tuning/README.md](../../Tools/tuning/README.md) | 输入格式、缺失值规则、指标口径、模型/候选边界、适配器与命令 |
| [Tools/tuning/examples/demo_air_20hz.csv](../../Tools/tuning/examples/demo_air_20hz.csv) | 合成四轮示例（**非实车**） |
| [Tools/tuning/examples/demo_report/report.md](../../Tools/tuning/examples/demo_report/report.md) | 对合成示例实际生成的报告，可直接打开 |
| [Tools/tuning/examples/demo_report/report.json](../../Tools/tuning/examples/demo_report/report.json) | 结构化证据（含哈希、指标、置信、候选、人工审批标志） |

```powershell
# 从仓库根目录：分析真实导出 CSV（是否需 --kp/--ki 取决于该 CSV 对应固件）
python Tools/tuning/wheel_tune.py analyze path\to\capture.csv --outdir path\to\out --profile air

# 合成演示与重生成报告（仅验证工具，不是实车测试）
python Tools/tuning/wheel_tune.py simulate --out Tools/tuning/examples/demo_air_20hz.csv
python Tools/tuning/wheel_tune.py analyze Tools/tuning/examples/demo_air_20hz.csv --outdir Tools/tuning/examples/demo_report --profile air

# 标准库测试
python -m unittest discover -s Tools/tuning/tests -v
```

### 能力要点

- **输入**：直接兼容 `docs/04 §3.7` 的 `t_ms,FL_tgt_rpm…,FL_meas_rpm…,yaw_deg,vbat_V`，也接受规范列名；四轮目标/实测必填，PWM 四路可选、电压可选。时间可秒/毫秒；接受注释行；坏表头、坏数值、目标缺失、过长缺失或边界缺失会报错退出（退出码 2）；孤立实测缺失可线性插值且全量计数。
- **指标**：Rise（10–90%）、超调、Settling（默认 ±5%，0.3 s 稳态窗）、稳态误差%、带符号 rpm、四轮均衡、末段峰峰/方向反转、可选回零 Settling/残差、PWM 达限幅样点占比（有 PWM 时）、电压跌落。低于 40 Hz、间隔/重排/重复时间戳、未观测 PWM 均有明确告警。
- **调参器**：按本仓 200 Hz 增量 PI 差分结构 + FOPDT 对象进行**闭环等效**拟合（R²≥0.90 且 NRMSE≤8% 为 high；≥0.75 且 ≤15% 为 medium，否则 low）。只对 8 个 Kp 或 8 个 Ki 倍率（每次只改一个）在四轮替代模型上评分，改善≥2% 才输出最多 3 个候选；任一 low/四轮不全/未通过模拟 → 无模型数值候选，仅给明确标注的启发式假设或重采建议。FF/FF_MIN/限幅/时序/目标轨迹不变。报告强制 `hardware_applied=false`、`requires_human_approval=true`。
- **适配器**：原始 10 通道 JustFloat（40 B 小端 float32 + `00 00 80 7F`）有噪声/截断/NaN 重同步；`decode-justfloat` 的时间来自显式 `--rate-hz` 假定（无硬件时间戳）。`decode-candump` 解 `0x202/0x203/0x204` 用于检查/绘图，CAN 上行没有目标/PWM，输出不会被 `analyze` 误接收。

## 3. 实际测试与样例结果

### 3.1 基线回归（本机复核，均通过）

| 项目 | 结果 |
|---|---|
| `python Tools/test_protocol.py` | 32 tests OK |
| `python Tools/mock_host_tester.py --mode loopback` | PASS；合法帧 172、CRC 错 0、丢字节 0；0x201=61、0x202=61、0x203=31、0x204=19 |
| WIT 主机集成 `run_host_integration.ps1 -Backend WIT_UART` | 10/10 组、461 checks、0 failed |
| SPI2 主机集成 `-Backend SPI2_ICM42688` | 10/10 组、487 checks、0 failed |
| Control 单测（clang-cl，4 源 + 测试） | 403 checks、0 failed |
| 新增 `Tools/tuning` 测试 | **Ran 17 tests ... OK** |

环境：Python 3.15.2；新增原型只用标准库；已装 numpy/serial，但 scipy/pandas/matplotlib/pytest/python-can/optuna/ax/botorch 未装。未装 VOFA+/PlotJuggler/Foxglove 等 GUI，未以“已试用界面”的口吻描述。

### 3.2 合成演示的真实输出（非实车）

- 41 样点、20 Hz；合成对象四轮带轻微参数差与 0.4 rpm 高斯噪声，默认基线（Kp 0.4、Ki 12、FF 4、limit 100）。
- FL/FR/RL/RR：Rise **171.5 / 209.0 / 252.6 / 176.9 ms**；超调 **13.61 / 11.47 / 8.61 / 12.17%**；保持均值 **151.81 / 152.19 / 149.93 / 151.34 rpm**；轮间差 **1.49%**；FL 3 次尾部反转、末段峰峰 5.98%。
- 四轮等效 FOPDT 均 `high`（R²≈0.9994–0.9997，NRMSE≈0.61–0.81%）。首选替代模型候选：仅 **`KI 12.0→3.0`**；替代模型预测最大 Rise 273.4 ms、最大超调 7.86%、最大稳态误差 1.68%。**样例的排序不作实车推荐值。**
- 报告对 20 Hz、无 PWM、闭环等效而非开环物理模型等限制逐项标注。

## 4. 调研要点与证据

完整对比、公式/SOP/风险/证据索引见 [docs/08-AI辅助调车闭环工具链调研与落地方案.md](../../docs/08-AI辅助调车闭环工具链调研与落地方案.md)。实际访问日 **2026-12-18**；关键发现：

1. **数据链路**：VOFA+ 1.5.2 是最低摩擦前端（现有 JustFloat 完全匹配；免费调试/皮肤付费、本体非 OSI 开源；Windows/Linux/macOS 均有包）。PlotJuggler 4.2.1 为 MPL-2.0、非归档、最近 push 2026-12-17，适合 CSV/离线多曲线。Foxglove Studio 仓库 2024-07-18 已归档，当前本地文件需 developer seat，当前阶段过重。SerialPlot GPL-3.0。can-utils/candump 源码头为 GPL-2.0-only OR BSD-3-Clause；python-can LGPL-3.0；SavvyCAN 仓库 MIT。
2. **系统跟踪**：SystemView 为 SEGGER Friendly License（教育/非商业免费、商业另许，非开源）；Percepio View 免费但 Tracealyzer 商业；本仓已有零 printf DWT（8 槽、主机 T09），当前并无 J-Link/RTT/trace recorder，速度环问题优先补 PWM/同步采数而非先上 RTOS 工具。
3. **电机项目**：SimpleFOC（MIT）值得借鉴“先内环、速度 P/I + 滤波时间常数/输出斜坡”，但它是无刷 FOC 库；VESC Tool/bldc（GPL-3.0）值得借鉴向导式分阶段与参数说明；ODrive（MIT）官方调参文档明说自动调参还是未来功能，现为人工小步+看 30% 调整/回退约 50% 振动值；moteus（Apache-2.0）把模式、约束与 PID tuning 分层。均与 F407+AT8236 有刷四轮增量 PI 不同，**不照搬**。
4. **算法路线**：Arduino PID AutoTune（README 为 BSD；久未更新）是继电器/ZN 初值思路，直接上实车会制造极限环；SIMC/IMC-PI 初值需要真实 PWM→rpm 开环数据，当前 VOFA 没 PWM；SysIdentPy（BSD-3）、Optuna（MIT）、Ax/BoTorch（MIT）、python-control（BSD-3）分别适合将来非线性辨识/受约束实验选择/频域复核，均未安装，也不应在缺数据时先上重框架。本工具用有限单变量、离线等效排序，给出低成本的可用闭环。
5. **AI/LLM**：结构化诊断→LLM 解释/生成单个待审批实验→人改参数/烧录/受控验证是合理边界；真实自动优化（IMC/BO）与聊天模型解释分开标记；LLM 不接实时控制输出。

### 许可证/活动证据链接（访问 2026-12-18；完整列表见 docs/08）

- VOFA+ 官网/协议/下载/更新日志：<https://www.vofa.plus/> · <https://www.vofa.plus/docs/learning/dataengines/justfloat> · <https://www.vofa.plus/downloads/> · <https://www.vofa.plus/docs/function/release_note/>
- PlotJuggler：<https://github.com/PlotJuggler/PlotJuggler> · <https://www.plotjuggler.io/>
- Foxglove 归档：<https://github.com/foxglove/studio> · <https://docs.foxglove.dev/docs/visualization/connecting/local-data>
- SimpleFOC：<https://github.com/simplefoc/Arduino-FOC> · <https://olddocs.simplefoc.com/v2.2/velocity_loop>
- VESC：<https://github.com/vedderb/vesc_tool> · <https://github.com/vedderb/bldc> · <https://vesc-project.com/vesc_tool>
- ODrive：<https://github.com/odriverobotics/ODrive> · <https://docs.odriverobotics.com/v/latest/guides/tuning.html>
- moteus：<https://github.com/mjbots/moteus>
- can-utils / python-can：<https://github.com/linux-can/can-utils> · <https://github.com/hardbyte/python-can>
- 优化/辨识：<https://github.com/optuna/optuna> · <https://github.com/meta/Ax> · <https://github.com/meta-pytorch/botorch> · <https://github.com/wilsonrljr/sysidentpy> · <https://github.com/python-control/python-control>
- 论文 DOI：SIMC 10.1016/S0959-1524(02)00062-8；IMC 10.1021/i200032a041；relay 教程 10.1016/S0959-1524(01)00025-7；IFT 10.1109/37.710876；VRFT 10.1016/S0005-1098(02)00032-8。

## 5. 限制、下一棒与建议给用户的话

- **真实数据尚未存在**：没有实板/实车，更没有实车 CSV；需要用户醒来后按 `docs/04` Stage 0–2 完成安全前置，在架空台架用 VOFA+ 采集至少 3 组 0→150→0 的原始 CSV，再交给本工具。不要把合成样例里的 Ki=3.0 当实车推荐值。
- **20 Hz / 无 PWM 的根本缺口**：当前 VOFA 10 通道是 50 ms 快照、无 PWM/相电流/故障；精细辨识与饱和确认需要另一个调试构建任务（同步记录 target/actual/PWM/vbus/state，200 Hz 或至少 50–200 Hz，且验证控制任务耗时不超时）。本次未改任何既有代码/协议。
- **候选流程**：当前仅有离线报告和人工审批字段；改参路径仍是宏→重编→烧录→复测，待用户确认候选、基线固件与安全条件后再进行。后续若要引入在线写参，应另立安全设计/协议版本任务。
- **调研快照**：许可证与维护状态随上游变化；引用链接与访问日已记录，未核实到的功能均明确标注（如 GUI 导出菜单、Percepio 正文、moteus 具体指南全文），没有以二手资料冒充实测。

**建议 Lead 后续**：审阅 `Tools/tuning/**` 与 `docs/08` 后提交独立 commit；不要把未在本报告中的改动混入。下一步可选实现任务优先级：① 同步高采样调试记录/导出（解决 20 Hz+PWM 盲区）＞② 有 PWM 后的开环 FOPDT/SIMC 初值＞③ 再有条件引入 BO 或额外跟踪工具。
