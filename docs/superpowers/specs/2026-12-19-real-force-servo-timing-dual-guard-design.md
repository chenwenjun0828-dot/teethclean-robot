# 伺服循环 20 ms 计时护栏改为双层
- 状态：已批准
- 问题与目标：阶段 2 第五次真机空中试手在 `outputs/new_air_run_5` 以 125.00 Hz 跑到 `virtual_time_s=13.486`，`max_period_s=0.0169`，`interval_warn_count=0`，最大力帧龄 13.9 ms。随后因 `Servo computation exceeded 20 ms` 停机。故障拍按时开始，间隔 8.012 ms，力帧龄 3.675 ms，读取约 0.3 ms。CSV 未记录停机瞬间时钟，只能确定从该拍观测起点到 `servoL` 前的计算时间大于 20 ms，无法区分 20.x ms 与更长毛刺。目标是把伺服循环内残留的 20 ms 单拍硬停机改为与观测间隔一致的双层护栏，同时保持 30 ms 力帧龄、3.5 N 硬急停、0.3 mm/拍和 2 mm/s 限幅不变。
- 范围：仅改 `control/real_force/run_real_force.py`、`control/real_force/README.md` 和 `tests/test_real_force_loop.py`。不改力帧龄、急停力、步长和速度限幅。本轮不自动启动真机。
- 设计：
  1. `Servo computation exceeded 20 ms` 改为：单拍 `> 30 ms` 立即停机；`20–30 ms` 记入 `compute_warn_count`；连续 2 拍 `> 20 ms` 立即停机。告警拍仍允许下发 `servoL`。
  2. 伺服循环内其余 20 ms 单拍硬停机一并按同一标准对齐：`state/force read exceeded 20 ms`、`servoL call exceeded 20 ms cycle budget`、`Control deadline exceeded 20 ms`。分别记录 `read_warn_count`、`cycle_warn_count`、`deadline_warn_count`。
  3. 30 ms 力帧龄与发送前样本过期检查保持不变。
- 选择依据：开发者确认第五次停机属于观测完成后的单拍调度抖动，并要求统一伺服循环内 20 ms 计时护栏。
- 兼容性与风险：单次 20–30 ms 毛刺不再熔断。连续两拍超时或单拍超过 30 ms 仍停机。力帧龄 30 ms 仍独立生效。
- 实施步骤：汇报故障拍耗时证据；改四处计时护栏；补计算耗时回归并更新 30 ms `servo_delay` 旧测试；跑离线单测。
- 验证与验收：指定 unittest 全部通过。通过后只给出 `--out outputs/new_air_run_6` 命令。
- 回退方式：撤回本次 runner、README 和测试改动；保留 `outputs/new_air_run_5` 日志。
- 审核记录：2026-12-19，本会话开发者 qy 确认第五次结果并要求按上述 3 步修改：先看故障拍耗时；统一伺服 20 ms 计时护栏并排查残留门槛；补回归测试；通过后给出 `new_air_run_6` 命令且不自动启动真机。保持 30 ms 力帧龄、3.5 N、0.3 mm/拍与 2 mm/s 限幅不变。
