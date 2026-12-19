# 观测间隔改为 20/30 ms 双层护栏并抑制伺服 GC
- 状态：已批准
- 问题与目标：阶段 2 第四次真机空中试手在 `outputs/new_air_run_4` 进入伺服后，于 `virtual_time_s=3.646` 因 `observation interval exceeded 20 ms` 停机，`max_period_s=0.02014865167438984`。力帧龄最大 10.2 ms，停机前跟踪误差 0.016 mm。该次 16.1 ms overrun 所在拍的 `sample_age_s=0.002358`，`robot_time` 仅前进 14 ms，说明 RTDE 状态读取已经返回；超时发生在读取完成后的 Python/OS 调度或该拍后续发送路径。目标是在保持 30 ms 力帧龄、3.5 N 硬急停、20 ms 单次读取、0.3 mm/拍和 2 mm/s 限幅不变的前提下，允许单次 20–30 ms 调度毛刺，同时对持续超时和超过 30 ms 的间隔立即停机。
- 范围：仅改 `control/real_force/run_real_force.py`、`control/real_force/README.md` 和 `tests/test_real_force_loop.py`。不改力帧龄、急停力、单次读取上限、步长和速度限幅。本轮不自动启动真机，不改 `stop_unconfirmed`。
- 设计：
  1. `_servo()` 进入主循环前 `gc.disable()`，在 `finally` 中 `gc.enable()`。
  2. 连续循环观测间隔：`> 30 ms` 立即停机；落在 `20–30 ms` 时累加 `interval_warn_count` 并继续；连续 2 拍 `> 20 ms` 立即停机；单次 20–30 ms 不中断闭环。间隔恢复到 ≤ 20 ms 后连续计数清零。
  3. 20 ms 单次 `state/force` 读取检查保持不变。
- 选择依据：开发者确认第四次停机属于非实时调度抖动，并给出上述最小方案。
- 兼容性与风险：单次 20–30 ms 毛刺不再熔断，但力帧龄 30 ms 和单次读取 20 ms 仍独立生效。连续两拍超时或单拍超过 30 ms 仍停机。`_wait_tick()` 的 deadline+20 ms 检查本轮不改。
- 实施步骤：分析第四次日志；加入 GC 开关；改间隔护栏并写入 summary；更新旧的单次 25 ms 必停测试并补充新回归；跑离线单测。
- 验证与验收：`python -m unittest tests.test_real_force_core tests.test_real_force_transport_gravity tests.test_real_force_loop tests.test_keyboard_hardware -q` 全部通过。通过后只给出 `--out outputs/new_air_run_5` 命令。
- 回退方式：撤回本次 runner、README 和测试改动；保留 `outputs/new_air_run_4` 日志。
- 审核记录：2026-12-19，本会话开发者 qy 确认分析并要求按上述最小方案修改：先看第四次 overrun 位置；伺服前关闭 GC；观测间隔改为 20 ms 连续 / 30 ms 单拍双层护栏；补回归测试；通过后给出 `new_air_run_5` 命令且不自动启动真机。保持 30 ms 力帧龄、3.5 N、20 ms 单次读取、0.3 mm/拍与 2 mm/s 限幅不变。
