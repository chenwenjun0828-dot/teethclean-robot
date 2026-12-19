# `_wait_tick` 超拍后重置下一拍基准
- 状态：已批准
- 问题与目标：`outputs/tooth9_air_preview_3mm` 已完成进场并安全停机（`stop_confirmed=true`），但伺服 454 拍后因 `Control deadline exceeded 30 ms` 停止。`max_period_s=19.51 ms`，`interval/read/compute/cycle_warn_count=0`，`max_sample_age_s=13.7 ms`，`actual_servo_hz=123.79`，`overruns=15`，`deadline_warn_count=1`。成功下发的最后三拍观测周期为 `8.014 / 18.843 / 18.462 ms`，均未超过 20 ms；对应发送时刻相对绝对 deadline 的滞后为 `10.087 / 20.479 / 30.220 ms`。当前 `_wait_tick` 只等待或记超拍，调用方仍按 `tick += dt` 推进绝对时刻表，因此单拍未触发 20/30 ms 间隔护栏时，滞后仍会累加并在第三拍越过 30 ms。目标是在超拍后把下一拍基准重置为当前时刻加一个周期，避免这种累计误停；同时保持 30 ms 力帧龄、3.5 N 硬急停和单拍 20/30 ms 耗时护栏不变。
- 范围：仅改 `control/real_force/run_real_force.py`、`control/real_force/README.md` 和 `tests/test_real_force_loop.py`。不改力帧龄、急停力、步长、速度限幅，不放行 `standoff_0mm`，不启动机械臂。
- 设计：
  1. `_wait_tick(deadline)` 仍先计算 `overrun = max(0, now - deadline)`，并继续走现有 deadline 双层护栏：单拍 `> 30 ms` 立即停机；`20–30 ms` 记入 `deadline_warn_count`；连续 2 拍 `> 20 ms` 立即停机。
  2. 若 `now < deadline`，仍等待到原 deadline，并返回原 deadline。
  3. 若 `now > deadline` 且护栏未停机，返回 `now`。调用方下一拍执行 `tick += dt` 后，下一 deadline 即为 `now + dt`。不追赶、不补发积压点。
  4. `_wait_tick` 的全部调用点改为接收返回值：`precheck`、`waiting_start`、`alignment`、`servo`。`tick += dt` 的写法保持不变。
  5. 30 ms 力帧龄、发送前样本过期检查、3.5 N 硬急停，以及观测间隔/读取/计算/`servoL` 周期的 20/30 ms 护栏全部保持现状。
- 选择依据：本次停机来自绝对时刻表累计滞后，不是单拍卡顿。只在超拍后重基准，可消除误停，同时保留真正的单拍超时停机。
- 兼容性与风险：超拍后的瞬时频率可以低于 125 Hz，但不会为追赶时刻表而缩短后续周期。单次 deadline 超 30 ms、连续两拍 deadline 超 20 ms、力帧龄超 30 ms、合力超 3.5 N 仍立即停止。`standoff_0mm` 与轨迹文件不改。
- 实施步骤：
  1. 按上面日志证据确认累计漂移。
  2. 修改 `_wait_tick` 及全部调用点。
  3. 更新 README 中“绝对单调 deadline”的说明。
  4. 补充回归：连续多拍约 10 ms 超拍在修复后应能跑完；单拍 deadline `> 30 ms` 仍停；连续两拍 deadline `20–30 ms` 仍停。
  5. 运行既有离线单测。
- 验证与验收：`python -m unittest tests.test_real_force_core tests.test_real_force_transport_gravity tests.test_real_force_loop tests.test_keyboard_hardware -q` 全部通过。通过后只汇报，不自动启动真机，也不自动给出下一次预演启动，除非开发者另行要求。
- 回退方式：撤回本次 runner、README 和测试改动；保留 `outputs/tooth9_air_preview_3mm` 日志。
- 审核记录：2026-12-19，本会话开发者 qy 批准按本方案实施：仅修改 `run_real_force.py`、`README.md` 和 `tests/test_real_force_loop.py`；保持 `standoff_0mm` 锁定和全部安全护栏不变；补齐超拍重基准单元测试并跑通离线回归；不启动机械臂。
