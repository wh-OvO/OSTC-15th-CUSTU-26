# Control 库集成说明（T3）

纯 C99、单精度 `float`、零 HAL / RTOS / malloc / 浮点 double。可直接加入 F407 工程，应用层只需按周期调用并喂入实测反馈。

## 文件布局

| 文件 | 职责 |
|---|---|
| `control_config.h` | 麦轮几何、编码器/减速比、布局宏、内外环周期、默认调参 |
| `control_math.h` | `wrap_pi()`、限幅、有限数兜底（header-only `static inline`） |
| `kinematics/mecanum_kinematics.*` | 正/逆运动学、等比例饱和、四轮+IMU 局部里程计 |
| `pid/pid_controller.*` | 增量式 PI、位置式 PID、航向角 PID、斜坡限幅、堵转检测 |
| `pid/cascade_chassis_ctrl.*` | 完整串级底盘控制器与可选电流环钩子 |
| `estimator/attitude_mahony.*` | 6 轴 Mahony 四元数姿态与陀螺零偏补偿 |
| `tests/test_control.c` | 独立 C99 单测（仅开发机运行，不参与 ARM 库编译） |

## 固定约定

- 右手车体系：`+X` 车头前进、`+Y` 车左横移、`+Z` 向上；绕 `+Z` 逆时针为正。
- 轮序严格为 `0=FL, 1=FR, 2=RL, 3=RR`；堵转 mask 与 `PROTO_STALL_FL/FR/RL/RR` 对齐。
- 公共 API 使用 SI：m、s、rad、rad/s、m/s；仅速度内环反馈/目标用 rpm，PWM 用百分比 `[-100,+100]`。
- `ctrl_flags` 直接使用 `PROTO_CTRL_ENABLE/YAW_LOCK/PUSH_TORQUE_LIM/SOFT_ESTOP`；里程计 flags 直接使用 `PROTO_ODOM_FLAG_VALID/VIS_CORRECT/IMU_FUSED`。
- 载荷到内存的视觉帧为 mm/mrad；调用控制/里程计前由应用层乘 `1e-3f` 转为 SI。

## 麦轮极性与布局

逆解通用形式：`omega_i = (vx + sigma_i*vy + c_i*wz) / R`。

- `CTRL_MECANUM_LAYOUT_TOP_X`（默认，宏值 0）：俯视 X，`sigma=(-1,+1,+1,-1)`，`c=(-k,+k,-k,+k)`，`k=LX+LY=0.1002+0.0575=0.1577 m`（实物轴距 200.4 mm、轮距 115 mm）。竞赛装车使用此默认。
- `CTRL_MECANUM_LAYOUT_CONTACT_X`（宏值 1）：着地/透视 X，等价俯视 O，所有滚子手性反向：`sigma=(+1,-1,-1,+1)`，`c=(+d,-d,+d,-d)`，`d=LX-LY=0.0427 m`。它保留完整 3 自由度可逆性，但该布局 yaw 力臂只有 TOP_X 的约 27%，仅作为装车极性对照/一键切换。
- 编译时在编译命令加 `-DCTRL_MECANUM_LAYOUT=CTRL_MECANUM_LAYOUT_CONTACT_X` 即可将默认模型切为着地 X；`mecanum_model_init()` 也可在运行时显式选择任一模型。
- 逆解遇到任一轮超 `max_wheel_rad_s` 时四轮乘同一 `scale`，`vx_eff/vy_eff/wz_eff = scale*(vx,vy,wz)`；不改变斜走方向，不产生单轮硬截断导致的跑偏。

## 里程计

`odom_update()` 约定 200 Hz（`dt=CTRL_DT_INNER`）：

1. 四轮 `omega -> mecanum_fk -> (vx,vy,wz_wheel)`。
2. 航向源优先 `imu_yaw`（绝对融合角，若有效）；否则 `imu_gz`（补偿后陀螺）；否则轮速 `wz_wheel`。
3. `delta_theta` 用 `wrap_pi(target-prev)` 取最短增量；中点航向 `theta_mid=wrap(theta_prev+0.5*delta_theta)`，再用 `[vx,vy]` 旋转到世界系作显式中点/RK2 位移积分。
4. `odom_apply_vision()`：`OFF` 只缓存；`REL_ALIGN` 增量 `x+=dx,y+=dy,yaw=wrap(yaw+dyaw)` 并同步调整 `imu_yaw_offset`；`ABS_ODOM_RESET` 直接以 `(dx,dy,dyaw)` 作新绝对位姿并重对齐 IMU offset。因此修正不会被下一帧 IMU yaw 抹掉。

## 串级底盘控制器

`chassis_ctrl_init()` 后，以 5 ms 周期调用 `chassis_ctrl_step()`；每两次内环 tick 自动执行一次 10 ms 外环。

- 外环视觉（`vision_closed_loop!=0`）：`err_x/err_y/err_yaw` 是“目标-实测”偏差，X/Y PID 输出叠加在 `vx_cmd/vy_cmd` 速度前馈上；未锁角时 yaw PID 输出叠加在 `wz_cmd`。锁角时航向 PID 对 `target_yaw + err_yaw` 与 `meas_yaw` 作最短角误差闭环，输出覆盖基础 `wz_cmd`（锁角目标是零角速度保持）。
- 斜坡：`ax_max/ay_max/alpha_z_max` 三轴独立限幅；`input.accel_limit>0` 时只额外收紧两个线加速度上限，角加速度仍由配置限。
- 逆解：`max_wheel_rpm` 决定等比例轮速上限，目标同时写 `omega_target[]/rpm_target[]`。
- 内环：四轮独立增量 PI，默认单位 `PWM%/rpm`，带目标方向静摩擦死区前馈；饱和时将 PI 基值钳在可达边界，不累积超额积分。
- 限幅：输入 `max_pwm_pct` 夹到 `[0,100]`；`PUSH_TORQUE_LIM` 再与 `push_pwm_pct` 取小；`max_pwm_pct<=0` 清 PI/电流环/堵转检测、外环 PID、斜坡、四轮目标、有效速度与输出（零 PWM 上限不满足堵转条件的驱动阈值，长时零反馈也不误报），避免零输出时仍发布旧目标。
- 堵转（默认且唯一策略，2026-12-18 起）：自适应检测器用“候选 PWM + 目标/实测 rpm”累计 `hold_ms`；任一轮触发即置对应 `stall_mask`、`stall_latched=1`，**立即清零** `omega_target/rpm_target/pwm_raw/pwm_out`、三轴有效速度、PI/电流环积分、外环 PID 与斜坡，本拍及以后都不再输出占空比（没有 20% 限矩）。`stall_latched` 期间 `chassis_ctrl_step()` 保持零输出直接返回，实测 `|rpm|>=stall_min_rpm`、继续 ENABLE 或 `max_pwm_pct` 变化都不会自动解除；只有 `chassis_ctrl_reset()`（失能/急停/App 在 `CLEAR_FAULT` 后的复位）能清除锁存。App 层 `Task_Control` 在本拍调用 `app_shared_latch_stall()` 持久撤权并 `bsp_motor_brake_all()` 主动 BRAKE（四轮 IN1=IN2=1）；阈值 `stall_pwm_threshold_pct`/`stall_limit_ratio`/`stall_min_rpm`/`stall_hold_ms` 仍为未标定台架初值，不是实车定值。
- 注意：`max_pwm_pct<=0` 分支本身不清 `stall_latched`（已锁存的失速只能由 reset 清）；没有锁存时它清检测器，后续需重新满足条件才可能触发。
- 失能/`SOFT_ESTOP`：立即零输出并清 PI、斜坡、堵转等动态状态；急停锁存由上层安全状态机负责。
- 电流环钩子：默认旁路。将 `ctrl.current_loop_enabled=1` 后，速度 PI 的百分比输出按 `current_full_scale_a` 映射为电流参考，四轮电流 PI 以 `phase_current_a[]` 为反馈输出最终 PWM 百分比，同样受动态限幅和堵转保护约束。

## Mahony 6 轴

- 上电静止采集若干裸陀螺样本，打包传给 `mahony_calibrate_gyro()` 得零偏；静止期间不要再调用带角速度的 update。
- 运行中 `mahony_update(ax,ay,az,gx,gy,gz,dt)`：加速度归一化；计算 `a x v` 误差；对陀螺作 `raw-bias+kp*e+积分反馈` 补偿；一阶四元数积分后归一化；输出 `roll/pitch/yaw`。
- `yaw_rate` 是补偿后的车体 Z 轴角速度（`gyro_corrected[2]`），可直接作为里程计 `imu_gz`（配合 `imu_gz_valid=1, imu_yaw_valid=0`）或与成品 yaw 融合。
- 6 轴静止仅可观 roll/pitch，yaw 不可观；从错误初始姿态收敛倾斜角时 yaw 可能产生小的几何耦合，不应作为罗盘绝对 yaw。

## 验证

```powershell
# ARM 交叉编译（全部库源文件；不含 tests）
arm-none-eabi-gcc -mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard -std=c99 `
  -Wall -Wextra -Werror -pedantic -IControl -IProtocol -c Control/pid/pid_controller.c -o $env:TEMP\pid.o
# 主机：VS 开发者环境 + Swift clang-cl，/TC /std=c99 /W4 /WX
# 主机一键单测：pwsh -NoProfile -File Control/tests/run_host_tests.ps1
```

单测覆盖：两种布局 4 类运动正逆闭环与等比例饱和；矩形里程计、跨 ±π 连续、RK2 圆弧精度、相对视觉/绝对复位、陀螺融合；增量 PI 阶跃/抗饱和/前馈/无扰重启；角度 PID 边界及短路径闭环；斜坡约束；堵转超时/锁存/恢复（检测器原语）与串级“确认失速→零目标/零输出→轮速恢复不复动→仅 reset 后可再驱动”；完整串级限幅、选择性堵转位、PUSH 限幅、yaw-lock、视觉外环、软急停与电流钩子；Mahony 静态倾斜收敛、零偏校准及纯 yaw 跨边界跟踪。
