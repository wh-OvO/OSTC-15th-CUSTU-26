# 夜间优化专项 · Lead 协调记录（2026-12-18）

> 用户入睡前授权：用 DeepSeek Flash（reasoning=max）派子代理巡视仓库、优化/封装/修 bug、研究上游算法仓和 F4 下沉、调研 AI 辅助轮速/底盘调车工具链。要求重实用不重复杂度、改动有日志与报告、git 随时可回滚、拿不准的留下待醒来确认、不创建远端 push。用户明确要求“睡醒之前别停，有什么想法就继续派子代理”。

## 安全基线（已提交，可回滚）
- 工作树原分支：`main` @ `a4c5b4a`
- 检查点分支：`work/overnight-20261218`
- 基线提交：`f5cd0da chore: checkpoint current work before overnight optimization squad`
  包含用户/主会话此前未提交的 P0/P1 修复、docs/05、docs/06、实物装配图、f407vet6 CubeMX1 工程与真实固件源码。
- 回滚：任何本夜提交可 `git revert <hash>`；整体回到基线 `git reset --hard f5cd0da`（先确认无未保存内容）。**不 push、不 rebase、不重写历史。**
- 用户此前确认（当前有效）：保留 8 种既有帧线上字节布局/字段/CRC，不擅自破坏协议；所有阈值/上板项区分主机证据与实车标定；写报告与日志。

## 基线验证（f5cd0da，在子代理改动前实测）
- `cmake --build --preset arm-cubemx-debug` EXIT 0。
- 主机集成 `App/tests/run_host_integration.ps1 -Backend WIT_UART`：10/10 组，461 checks，0 failed；日志 `logs/baseline-wit.log`。
- 主机集成 `-Backend SPI2_ICM42688`：10/10 组，487 checks，0 failed；日志 `logs/baseline-spi2.log`。
- `python Tools/test_protocol.py`：32 tests OK；日志 `logs/baseline-protocol.log`。
- `python Tools/mock_host_tester.py --mode loopback`：离线闭环 PASS（合法帧 172，CRC 错 0，丢字节 0；0x201=61,0x202=61,0x203=31,0x204=19）；日志 `logs/baseline-mock.log`。

## 子代理分工（DeepSeek Flash max，均不 push；研究/调研代理不写业务代码；实现代理仅提交自己的显式文件）
1. `ds-repo-surgeon`：代码巡检、模块边界/封装、实用优化、bug 修复、测试与报告。写范围：业务源码/测试/相关文档 + `reports/overnight-20261218/01-*` + `logs/repo-surgeon.log`。允许按验证结果提交自己的显式文件；不得 `git add -A`。
2. `ds-upstream-f4`：只读研究 `../算法` 54 份 Markdown（0737834），重建上游代码/算法链，给出 F4 下移落地方案与优先级。写范围：`docs/07-算法链分析与F4计算下沉落地设计.md`、`reports/overnight-20261218/02-*`、`logs/upstream-f4.log`。不改代码/上游仓库。
3. `ds-tuning-scout`：网上调研 AI 辅助轮速/底盘闭环调车工具链（开源思路/许可/可用性），提出适配本仓的采集→指标→辨识→调参→仿真/上车验证流程；可行时在 `Tools/tuning/` 做独立轻量原型与单测。写范围：`docs/08-AI辅助调车闭环工具链调研与落地方案.md`、`Tools/tuning/**`、`reports/overnight-20261218/03-*`、`logs/tuning-scout.log`。不改现有源码，不安装全局依赖。

## Lead 后续动作
- 跟踪子代理状态，合并前独立审查 diff 与测试；逐批提交/记录。
- 根据 01/02/03 产出决定是否再派实现子代理（如调参原型增强、F4 下移最小落地、验证加固）。
- 目标：睡醒时给出可用增量（已通过测试的真实改动）、报告、git 记录、清晰待用户确认/上板清单。
