# Yaw 按键阶跃自动调试记录

日期：2026-07-17
调试分支：`yaw-step-debug-icm20602`

## 原始现象

按键每次增加 45° 目标后，小车先快速转动，随后以小碎步分段逼近目标。

## 定位到的根因

1. `pid_pos_get_derr_start()` 原先会提前清除 `first_run`，导致随后正式 PID 计算把首帧当成非首帧，产生一次不应存在的 D 项冲击。
2. 接近目标时的硬清零制动会在误差仍存在时把 `turn_rpm` 直接置 0；车体停下后恢复曲线再次输出，形成“转一下—停一下—再转一下”。
3. 原低速前馈 `FFS=30` 放大了启动冲击。实车主观对比最终选择 `FFS=16`。
4. 目标斜坡注释曾把 `15°/50ms` 错写成 `15°/s`，实际为 `300°/s`。

## 最终固化参数

```c
Kp = 0.120
Ki = 0
Kd = 0.240
yaw 输出限幅 = 180 RPM
动态限幅 = 16 + abs(error_deg10) / 16
最小恢复转向 = 10 RPM
死区 = 1.2°
重捕获阈值 = 2.5°，连续 2 周期确认
恢复曲线最大值 = 16 RPM
目标斜坡 = 16°/50ms（320°/s）
硬清零式接近制动 = 关闭
速度低速前馈 = 16 PWM
```

对应源码：

- `Component/control/yaw_control.c`
- `Component/control/speed_loop_core.c`
- `Component/pid/pid.c`

## 自动化调试设施

- UART 在线命令：`PIDY/OUTY/MINY/DBY/REY/IZONEY/ILIMY/ZONEY/RECY/RAMPY/CAPY/ABY/FFS`。
- 安全命令：`START/STOP/CLR/ESTOP`，ESTOP 锁存后按键目标也会被拒绝。
- 遥测包含最终目标、内部斜坡目标、控制误差、derr、恢复补偿、硬制动标志、轮速目标/设定点/实测值和 PWM。
- 无线串口会拼接或丢失长行，固件改为紧凑单行格式，并在帧首尾重复序号；脚本只接受首尾序号一致的完整帧。

脚本：

- `scripts/yaw_step_autotune.py`：串口阶跃、候选参数对比、指标计算、CSV 保存。
- `scripts/yaw_button_watch.py`：监听物理按键目标变化并切片分析。
- `scripts/serial_send_cmd.py`：发送 STOP/ESTOP/单条在线命令。

## 实测结论

最终 RAMP=160 版本进行 8 次物理按键阶跃：

- 未检测到“有输出 → 停止 → 再输出”的碎步循环；
- 多数 45° 阶跃约 0.7～1.0 秒进入目标区；
- 个别阶跃存在约 5° 左右超调，但用户主观确认速度与丝滑度满意；
- 最终参数已写入源码默认值并通过 Keil 编译。

代表性数据：

- `artifacts/yaw_tuning/yaw_button_20260717_193054.csv`
- `artifacts/yaw_tuning/yaw_step_20260717_192752.csv`

## 分支状态

当前保留 UART 命令、TEL 和 Python 脚本，属于调试版。尚未清理生产调试代码，也尚未合并回原功能分支；后续只有在明确要求合并时才执行 `git merge --no-ff`。
