# 末端停稳判定改用 0.2 s 窗口速度
- 状态：已批准
- 问题与目标：阶段 2 第三次真机空中试手在 `outputs/new_air_run_3` 已完成 `moveJ` 并以 125 Hz 跑满 `virtual_time_s=20.0`，随后因 `Virtual clock stalled/limiting did not converge` 停机。末端跟踪误差最大 0.044 mm，`dq=0`。当前停稳判定用相邻两拍 TCP 差分除以约 8 ms，把静止时约 0.021 mm 的 RTDE 位姿抖动放大成中位数约 2.6 mm/s，无法连续 0.2 s 满足 `tcp_speed < 1 mm/s`。这不是 TCP 标定问题。目标是在保持安全护栏和位置/姿态/`dq` 到位门限不变的前提下，让静止抖动能够判定停稳，同时真实慢漂仍不能收尾。
- 范围：仅改 `control/real_force/run_real_force.py`、`control/real_force/README.md` 和 `tests/test_real_force_loop.py`。不改 30 ms 力帧龄、3.5 N 硬急停、20 ms 观测间隔，不改位置误差 < 0.5 mm、姿态误差 < 0.5°、`dq < 0.01`。本轮不自动启动真机，不改 `stop_unconfirmed`。
- 设计：
  1. `outputs/new_air_run_3/force_loop_trace.csv` 未记录 RTDE `actual_TCP_speed`，不能用该次日志比较原生速度噪声。本次继续用已记录的 `actual_tcp` 做窗口估计。
  2. 伺服循环保存最近 TCP 位姿与观测时刻。窗口时长 0.2 s。窗口未满时不判定速度停稳。
  3. 线速度取窗口首尾位置位移除以窗口时长；角速度取窗口首尾姿态转角除以窗口时长。同时检查窗口内相对首样本的位置包络跨度 < 0.5 mm、姿态包络跨度 < 0.5°。
  4. 停稳仍要求位置误差 < 0.5 mm、姿态误差 < 0.5°、`dq < 0.01`，以及窗口线速度 < 1 mm/s、窗口角速度 < 0.01 rad/s，并连续保持 0.2 s。
  5. 对 `new_air_run_3` 末端回放：窗口线速度最大约 0.35 mm/s，窗口角速度最大约 0.00067 rad/s，位置包络最大约 0.083 mm，按上述门限可在轨迹结束后约 0.2 s 收尾。
- 选择依据：开发者确认根因并批准最小修复。窗口首尾差分可抑制 8 ms 单拍量化噪声；包络检查避免窗口内往复运动被首尾重合掩盖。日志无原生 TCP 速度，故不改传输层去读取 `getActualTCPSpeed()`。
- 兼容性与风险：安全护栏与到位误差门限不变。窗口未满或慢漂超过速度/包络门限时仍不能收尾，超时后继续走现有 stall 停止。单拍差分不再用于末端速度判定。
- 实施步骤：
  1. 替换 `_servo()` 末端 `tcp_speed` / `angular_speed` 计算。
  2. 补充静止高频抖动可收尾、持续慢漂不可收尾的回归测试。
  3. 更新 README 末端停稳说明。
  4. 跑离线回归。不连接机器人。
- 验证与验收：`python -m unittest tests.test_real_force_core tests.test_real_force_transport_gravity tests.test_real_force_loop tests.test_keyboard_hardware -q` 全部通过。通过后只给出 `--out outputs/new_air_run_4` 启动命令，等待现场确认后再运行。
- 回退方式：撤回本次 runner、README 和测试改动；保留 `outputs/new_air_run_3` 日志。
- 审核记录：2026-12-19，本会话开发者 qy 确认根因并批准上述 3 步：窗口速度替换单拍差分、补回归测试、离线通过后给出 `new_air_run_4` 命令且不自动启动真机。保持 30 ms / 3.5 N / 20 ms 观测间隔，以及位置误差 < 0.5 mm、姿态误差 < 0.5°、`dq < 0.01` 不变。
