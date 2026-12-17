# 夜间专项总收口（Lead，2026-12-18 05:15 Asia/Shanghai）

> 分支：`work/overnight-20261218`（本地，未 push）。用户睡眠前授权：持续派子代理调研/优化，重实用、别为复杂而复杂、日志/报告/git 可回滚，拿不准留待醒来确认。本文件为醒来先读的总索引。

## 1. 一页结论

夜间从干净检查点 `f5cd0da` 出发，完成了 **5 个经过验证的代码修复提交 + 1 个一键回归门禁 + 1 个可运行调参原型 + 上游算法链/F4 下移研究 + 早期评估纠错 + 独立对抗审查闭环**。全部为**主机 HAL 夹具 + ARM 交叉编译/链接证据**；**未烧录、未上板、未带载实车标定**。

| 领域 | 夜间增量（均已提交） | 验证 |
|---|---|---|
| CAN Bus-Off/滤波 | `007fe8b`：恢复改为在临界区外 `Stop(READY)→ResetError→Start→Activate`，确认 `ESR.BOFF/HAL ErrorCode` 才清锁存；32-bit 滤波器把 IDE/RTR 掩码移回 LOW 半字 | 新 T11 修复前 8 项失败；修复后 WIT/SPI2 全过；固件重新链接 |
| CPU 异常兜底 | `8708ca5`：HardFault/MemManage/BusFault/UsageFault 入口先 `bsp_motor_brake_all()` | 反汇编 4 个入口均首调刹车；无实板故障注入 |
| 零有效 PWM 遥测 | `8c53730`：`max_pwm_pct<=0` 时同时清四轮目标与三轴有效速度；新增 `Control/tests/run_host_tests.ps1` | Control 新增 9 处断言先失败后通过；独立运行现 525 checks |
| 跨批停止锁存 + 失速主动制动 | `773c34c`：持久软急停源/STOP 锁存、批次隔离、纯 ENABLE 握手、Control 入口/末端双检；确认失速清目标/积分/PWM、Task_Control 当拍四轮主动 BRAKE 并由 FSM 锁存 `STALL_PROTECT`（可经 CLEAR_FAULT + 后续规范流程恢复，不再 20% 限矩自动复动） | Control 455→525 checks（先 31 失败）；WIT 650→733，verifier 修补后 742；SPI2 759→768；固件/两个 stub 重新构建通过 |
| 独立审查发现并修补 | `c1d7732`：独立审查发现 `ENABLE|YAW_LOCK` 零速帧可绕过纯 ENABLE 握手并用旧 `0x103.target_yaw` 驱动航向环；握手收紧为 `ctrl_flags==PROTO_CTRL_ENABLE` 恰好相等，新增 T12 9 checks 并清理 docs/04 旧验收/排障措辞 | 审查探针修复前实跑非零 PWM 12 拍（`09`报告/`verifier-alt.log`）；修复后 WIT 742、SPI2 768、全部门禁 PASS |
| 一键门禁 | `45343d8`：`Tools/verify_all.ps1` 串起固件、Control、WIT/SPI2、协议、mock、两 stub、tuning 单测 | 独立实跑 11 个步骤全 PASS；固件全新 out-of-tree 配置+构建通过（`0a227ab` 日志） |
| AI 辅助调车轮速工具链 | `b7d5349`：`Tools/tuning/wheel_tune.py` + `wheeltune/*`（纯标准库原创原型，分析/合成/JustFloat/candump；17 个 unittest），`docs/08` 调研与安全 SOP | 17 tests OK；合成样例 4 轮拟合 high，候选只是离线假设，`hardware_applied=false`；无真实数据 |
| 上游算法链与 F4 下移 | `1b5fdc7`：`docs/07-算法链分析与F4计算下沉落地设计.md` + `reports/.../02-upstream-f4-offload.md`（只读研究上游 `0737834` 54 份纯 MD） | 独立核实上游无源码；识别 docs/05 的若干过度推断 |
| 早期 docs/05 纠错 | `3ced011`、`3826b4c`：顶部 errata；纠错新帧 0x105/0x205、跨批/失速早期结论、零空间公式、资源口径、UART1 默认 ON 等 | 原报告保留，醒后以 errata+docs/07 为准 |
| 实物总装/采购 | 基线 `f5cd0da` 已包含主会话此前产出的 `docs/06` 与两张装配图、电池 70×50 等（非夜间新增，未在本轮改动） | 未做实物加工/实测 |

## 2. 提交与回滚

- 基线检查点：`f5cd0da`（包含夜间前主会话所有未提交成果，已安全入 git）。
- 夜间全部提交：`git log --oneline f5cd0da..HEAD`（文档/日志小步提交，全部可 `git revert <hash>`；整体可 `git reset --hard f5cd0da`，先确认不再需要后续成果）。
- **没有 push，没有改写历史，没有 amend/rebase**。最终工作树应干净（`git status --short`）。
- 主要代码提交：`007fe8b`、`8708ca5`、`8c53730`、`773c34c`、`c1d7732`；脚本/调参原型为新增文件，不改 `Protocol/`、未增删任何线协议 ID/字段/CRC，未改外部 `算法/` 仓库。

## 3. 最终独立实测（Lead 实跑，不是照抄子代理报告）

- `pwsh -NoProfile -File Tools/verify_all.ps1 -LogDir reports/overnight-20261218/logs/verify-all-final`（修复后最终）：**11/11 PASS**，日志 `logs/lead-verify-all-final.log` 与 `logs/verify-all-final/**`（较早一轮 `verify-all` 在修复前也全过，见对应日志）。
- 固件：`cmake --build --preset arm-cubemx-debug` Exit 0；修复后全新 `%TEMP%` out-of-tree configure+build Exit 0（63 步）→ `f407vet6.elf/.bin/.hex/.map`；`--size`：**text 110668 / data 112 / bss 61104**；链接器：**FLASH 110788 B / 512KB (21.13%)，RAM 61208 B / 128KB (46.70%)，CCMRAM 0**。build 目录下 `.bin` 110788 B。仅静态账，CPU/栈/堆水位未实测。修复前的 `lead-clean-build.log` 记录为 110804 B，属较早一版，已由 `lead-clean-build-final.log` 取代。
- Control 独立单测：`Control/tests/run_host_tests.ps1` → **checks=525 failures=0，ALL TESTS PASS**。
- 主机集成 WIT：**13 组 13 通过，742 checks，0 failed，PASS**；SPI2：**13 组 13 通过，768 checks，0 failed，PASS**。
- 协议 Python：**32 tests OK**；mock loopback：**PASS**（合法帧 172、CRC 错 0、丢弃字节 0；0x201=61,0x202=61,0x203=31,0x204=19）。
- ARM stub：arm-stub-debug、arm-stub-spi2 configure/build 均 Exit 0；调参原型 **17 tests OK**。
- 日志索引：`reports/overnight-20261218/logs/lead-final-*.log`（修复前中间版）、`lead-verify-all-final.log`、`verify-all-final/**`、`lead-clean-build-final.log`、`lead-fix-yawlock-wit.log`；各子代理原始修复前/后日志均在 `logs/`。

## 4. 子代理与报告索引

1. `ds-repo-surgeon`（DeepSeek Flash max）→ `01-repo-audit-and-changes.md`：CAN/CPU fault/零上限修复 + 剩余技术债。
2. `ds-upstream-f4`（DeepSeek Flash max）→ `docs/07-算法链分析与F4计算下沉落地设计.md`、`02-upstream-f4-offload.md`：上游 54 份 MD 是规格不是代码；V1+ 未实现且 E1 未冻结；F4 下移优先排序为“安全门→CAN 事件唤醒/TX 优先→传感/里程真实性→失速锁存→有界估计/选择性 100Hz”；docs/05 的 0x105/0x205 不是批准方案。
3. `ds-tuning-scout`（DeepSeek Flash max）→ `docs/08-AI辅助调车闭环工具链调研与落地方案.md`、`03-ai-tuning-toolchain.md`、`Tools/tuning/**`：VOFA+/PlotJuggler 调研、原创离线分析与有限单变量候选；无实车数据/未自动改硬件。
4. `ds-safety-hardening`（DeepSeek Flash max）→ `773c34c`、`04-safety-hardening.md`：跨批锁存 + 主动制动锁存，详情和待确认语义。
5. 独立复核子代理：DeepSeek 路由配额耗尽（402）后改用 `w-hopencodego/deepseek-v4.1-flash` 完成 `verifier-alt`，报告 `09-independent-verifier.md`（审查 HEAD `0a227ab`）。它实跑并发现 1 个高优先安全绕过（`ENABLE|YAW_LOCK` 零速帧）与 CAN `State=ERROR` 中风险遗留；高优先已由 Lead 在 `c1d7732` 修复并回归（`10-post-verifier-fixes.md`），中风险明确未改并列入后续；其余低风险为只读提醒。

## 5. 必须醒来确认的语义变化与风险（不是“已完成实车验收”）

1. **纯 ENABLE 握手契约（主机可见、字节协议不变）**：`773c34c` + `c1d7732` 后，上电/STOP/SOFT_ESTOP/CLEAR/超时/故障/失速后，需要先收到**严格后续批**的一条 `0x101`，其中 `ctrl_flags == PROTO_CTRL_ENABLE` **恰好只有 ENABLE 位**、`vx=vy=wz=0`；不得夹 `YAW_LOCK`/`PUSH_TORQUE_LIM` 等位（否则航向环可能按旧 `0x103.target_yaw` 转向驱动，已由独立审查探针发现并修复）。以后批次再加运动；同批 `[握手, 运动]` 被拒绝；恢复运动要再后一批。真实 RK K02 当前是否有此发送时序未知，需同步确认/改上位机或模拟器；否则实车会保持制动不能起步。`mock_host_tester.py loopback` 虽通过，不代表真实 RK 固件已同步。
2. **普通 STOP 后重启**：当前允许“后续批纯 ENABLE 握手 + 更后批运动”，未强制 CLEAR_FAULT；若产品要求普通 STOP 也锁存故障需再改。
3. **失速阈值**：自适应判据（PUSH45%/max_pwm≤65% 可达）仍用未标定的台架初值（45%/0.80、65%/0.80、15rpm、120ms）；确认失速后的新行为是主动制动 + 锁存 + 撤权，不再 20% 驱动；误报/漏报、打滑/棋未动的区别需实车标定，F4 不能替代视觉/上层无进展检测。
4. **尚未做的完整 V1+ 安全门/IWDG**：编码器零速许可、`0x101/0x103` 序号/队列年龄、参数有效期/范围门、CAN-only（当前 `APP_ENABLE_UART1_BACKUP` 构建默认仍 ON，UART1 与 CAN 共用入口但受同一锁存）、`0x102` 默认禁用、`APP_CMD_VEL_TIMEOUT_MS=0` 编译期限制、Control 存活/IWDG/传感有效性、真实 PE0/电机驱动波形与停距，均待后续并与 RK 同步；所有主机夹具通过绝不等于实车安全验收。
5. **F4 下移**：Flash/RAM 余量是静态事实，CPU/栈/堆/时延未测；上游正式推荐只把轮速内环、局部里程/航向锁、运动门、失速/制动放 F4；短距轨迹、全局 EKF、视觉/搜索留 RK。先按 docs/07 的 P0→P1 分段，不建议大爆炸下沉。
6. **调参工具**：当前只做离线报告/候选，不自动写参；真实 VOFA 10 通道 20Hz 缺 PWM/电流/故障，优先加调试记录契约后再谈 200Hz/开环辨识；`demo_air_20hz.csv` 是合成样例，`KI 12→3` 不是实车建议。
7. **SPI2/WIT 传感、CAN 事件唤醒、TX 优先、零速许可、长时零上限策略（COAST vs BRAKE）** 等已列在 docs/07/各报告剩余项，未在夜间扩大改动。
8. **CAN 恢复中风险遗留（独立审查源级发现，未修）**：若 `HAL_CAN_Stop/Start` 超时把 `State` 置 `HAL_CAN_STATE_ERROR`，当前重试只接 READY/LISTENING、没有 `HAL_CAN_Init` 二次恢复，会永久失败；且恢复调用位于 Safety FSM/刹车之前，最坏自旋 10–20 ms 推迟刹车。详见 `09-independent-verifier.md` §3.2；实现/验证涉及 HAL 重建和 Safety 时序重排，留待下一专项上板注入验证，本轮不冒进。

## 6. 建议醒来后的下一步（按 ROI）

1. 先决定是否接受纯 ENABLE 握手语义并同步 RK/模拟器；如不接受，可 `git revert c1d7732`（只撤严格 flags）或整体重新设计；注意 `git revert 773c34c` 会同时撤销跨批锁存/失速安全加固，不宜单独整笔回滚而丢掉安全目标。
2. 通过 D0 断驱/D1 架空限流开始上板验证 docs/04/04 报告 §10：先实测 PE0/STOP/失速到 AT8236 BRAKE 波形、实际限幅/阈值、DWT 与栈/堆；严禁直接满动力。
3. 依 docs/07 继续 P0 完整门控 → CAN 事件唤醒/TX 优先 → 传感/里程真实性修（WIT 首样本对齐、SPI2 1kHz 累加、实际 dt）→ IWDG/Control 存活 → 再评估 100Hz 遥测/有界估计；每步独立提交/回滚。
4. 真实台架采到 CSV 后运行 `Tools/tuning/wheel_tune.py analyze ...`；先补 PWM/模式/故障同步记录，再由人工批准单变量试验。
