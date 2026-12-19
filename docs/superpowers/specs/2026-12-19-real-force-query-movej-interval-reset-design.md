# 对齐查询与 moveJ 切换重置观测间隔计时
- 状态：已批准
- 问题与目标：阶段 2 第二次真机空中试手在 `outputs/new_air_run_2` 停机，原因 `observation interval exceeded 20 ms`。`move_j_attempted=false`，`servo_commands=0`。上次修复已在第一次 `alignment_check` 前重置 `_last_read_clock`，`period_count` 由 130 降为 129，说明第一次对齐观测已跳过间隔计数。随后 `_align()` 查询 active TCP、IK、FK，再做第二次 `alignment_check`；`max_period_s=0.030191268306225538`。力流正常：`max_sample_age_s=0.011877160985022783`，原始合力峰值 2.736 N，补偿残余峰值 0.113 N。目标是消除查询和 `moveJ` 这类阻塞切换造成的 20 ms 间隔误报，同时保持连续循环内的 20 ms 间隔检查，以及 30 ms 力帧龄、3.5 N 急停和 20 ms 单次读取检查。
- 范围：仅改 `control/real_force/run_real_force.py`、`control/real_force/README.md` 和 `tests/test_real_force_loop.py`。不改 `stop_unconfirmed`，不放宽 30 ms / 3.5 N / 20 ms 读取上限，本轮不自动启动真机。
- 设计：
  1. `_align()` 在完成 active TCP / IK / FK 及入口距离检查后、第二次 `_observe('alignment_check')` 前，设置 `_last_read_clock = None`。该拍仍检查力帧龄 ≤ 30 ms、单次读取 ≤ 20 ms 和 3.5 N 急停。
  2. 排查结论：`moveJ` 返回后下一拍是 `alignment` 循环的 `_observe('alignment')`，不是 `servo` 首拍。`moveJ` 若超过 20 ms，会在进入 `alignment` 第 1 拍时误报。对齐循环按 8 ms 节拍运行，到位停稳 0.2 s 后立即返回；`_servo()` 起步只做本地计算，因此 `servo` 首拍前不存在同类阻塞空档。处理：`moveJ` 成功返回后、第一拍 `_observe('alignment')` 前设置 `_last_read_clock = None`。该拍仍做力帧龄、单次读取和 3.5 N 检查。`alignment` 第 2 拍起以及整个 `servo` 循环继续严格执行 20 ms 观测间隔。`servo` 首拍前不重置计时。
  3. `precheck` / `waiting_start` / `alignment` / `servo` 连续循环内的 >20 ms 间隔检查保持不变。第一次 `alignment_check` 前的既有重置保持不变。
- 选择依据：开发者明确批准最小修复，即在阻塞查询和 `moveJ` 这类非 8 ms 节拍切换后重置间隔计时，而不是放宽 20 ms 上限。`moveJ` 后的重置点按实际下一拍落在 `alignment`，以满足“`moveJ` 耗时 > 20 ms 仍能进入 `servo`”。
- 兼容性与风险：连续闭环节拍保护不变。切换首拍仍受 30 ms 力帧龄、20 ms 单次读取和 3.5 N 约束。查询或 `moveJ` 期间若力流中断超过 30 ms，仍会在下一拍停机。`stop_unconfirmed` 本轮不改。
- 实施步骤：
  1. 第二次 `alignment_check` 前重置 `_last_read_clock`。
  2. `moveJ` 成功返回后、第一拍 `alignment` 观测前重置 `_last_read_clock`。
  3. 补充回归：TCP/IK/FK 合计耗时 > 20 ms、`moveJ` 耗时 > 20 ms 时不再误报并能进入 `servo`；`servo` 连续循环插入 > 20 ms 空档仍以 `observation interval exceeded 20 ms` 停机。
  4. 更新 README 中的间隔检查说明。
  5. 跑离线回归。不连接机器人。
- 验证与验收：`python -m unittest tests.test_real_force_core tests.test_real_force_transport_gravity tests.test_real_force_loop tests.test_keyboard_hardware -q` 全部通过。通过后只给出 `--out outputs/new_air_run_3` 的阶段 2 启动命令，等待现场确认后再运行。
- 回退方式：撤回本次 runner、README 和测试改动；保留 `outputs/new_air_run_2` 失败日志。
- 审核记录：2026-12-19，本会话开发者 qy 确认诊断并批准落地上述 4 项：查询后重置第二次 `alignment_check` 计时；排查 `moveJ` 到后续循环首拍；补回归测试；离线测试通过后给出 `outputs/new_air_run_3` 命令且不自动启动真机。保持 30 ms / 3.5 N / 20 ms 单次读取 / 连续循环 20 ms 间隔不变。`stop_unconfirmed` 本轮不改。
