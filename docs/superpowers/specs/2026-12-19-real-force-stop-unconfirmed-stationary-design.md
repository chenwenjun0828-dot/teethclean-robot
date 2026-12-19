# 静止时冗余 stopL/stopScript 拒绝不再升格为 stop_unconfirmed
- 状态：已批准
- 问题与目标：阶段 2 第六次真机空中试手 `outputs/new_air_run_6` 的闭环已完成：`primary_status=completed`，`virtual_time_s=20.0`，125 Hz，告警计数全 0，末端停稳通过。最终 `status=fault`，因为清理阶段控制器拒绝了冗余的 `stopL`/`stopScript`，被记为 `stop_unconfirmed`。目标是在确认 `servoStop` 已接受且关节已静止后，把这类冗余拒绝记为信息，不再把已完成闭环改成故障。
- 范围：改 `control/real_force/ur_rtde_transport.py`、`control/real_force/README.md`、`tests/test_real_force_transport_gravity.py`，必要时补 runner 回归。不改 30 ms 力帧龄、3.5 N 硬急停和双层 20/30 ms 计时护栏。本轮不自动启动真机。
- 设计：
  1. `servoStop` 返回 True 后，通过 RTDE 读取 `max(|dq|)`。
  2. 若 `servoStop` 已接受且 `max(|dq|) < 0.01 rad/s`，则 `stopL`/`stopScript` 因当前无运行中的 `moveL`/`script` 被拒绝时，写入信息日志，不加入 `stop_errors`。
  3. 读不到关节速度、`dq` 未归零、或 `servoStop` 未接受时，`stopL`/`stopScript` 拒绝仍记入 `stop_errors` 并保持 `stop_unconfirmed`。
  4. `stopJ`、接口断开失败、停稳确认失败仍按原规则报错。
- 选择依据：开发者确认第六次闭环已通过，并给出上述最小收口条件。
- 兼容性与风险：真正未停稳或停止反馈缺失时仍报 `stop_unconfirmed`。静止且 `servoStop` 已接受时，冗余停止拒绝不再把 `completed` 改成 `fault`。
- 实施步骤：改 disconnect/清理判定；补静止拒绝与未静止拒绝测试；更新 README；跑离线单测。
- 验证与验收：`python -m unittest tests.test_real_force_core tests.test_real_force_transport_gravity tests.test_real_force_loop tests.test_keyboard_hardware -q` 全部通过。通过后只给出 `--out outputs/new_air_run_7` 命令。
- 回退方式：撤回本次 transport、README 和测试改动；保留 `outputs/new_air_run_6` 日志。
- 审核记录：2026-12-19，本会话开发者 qy 确认第六次闭环通过，并要求按上述最小改动收口 `stop_unconfirmed`：静止且 `servoStop` 已执行时，冗余 `stopL`/`stopScript` 拒绝记信息日志；未静止或读不到速度仍报错；补测试；通过后给出 `new_air_run_7` 命令且不自动启动真机。保持 30 ms / 3.5 N / 双层 20/30 ms 计时护栏不变。
