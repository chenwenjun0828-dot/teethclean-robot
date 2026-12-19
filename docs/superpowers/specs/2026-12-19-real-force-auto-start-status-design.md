# 真机力控入口增加 auto-start 与非阻塞力显示
- 状态：已批准
- 问题与目标：当前 `--keyboard` 在 0.5 s 预检通过后必须再按 `S` 才对齐并进入伺服。现场轻推验收时，操作者需要盯终端并补按键。伺服过程中终端也不显示当前补偿力和法向力。目标是增加可选 `--auto-start`，并增加与 125 Hz 主循环解耦的 5–10 Hz 单行力显示。不改 30 ms 力帧龄、3.5 N 硬急停、双层 20/30 ms 计时护栏和 `stop_confirmed` 判定。本轮不自动启动真机。
- 范围：
  - 涉及：`control/real_force/run_real_force.py`、`control/real_force/README.md`、`tests/test_real_force_loop.py`
  - 不涉及：不改 `KeyboardControl` 的空格/EOF 停止语义；不改护栏阈值；不改 `kunwei.py`；不改轨迹、标定和 execution-config；不启动机械臂。
- 设计：
  1. CLI 增加 `--auto-start`。它必须与 `--keyboard` 同时使用；单独给出则拒绝启动。未给 `--auto-start` 时，`--keyboard` 仍在预检后等待 `S`。
  2. `--auto-start --keyboard` 时，首次 0.5 s 预检通过后不再等待 `S`，直接进入对齐和伺服。键盘仍进入监听，空格、EOF 和监听异常仍立即停止且不续跑。预检期间空格仍可取消。
  3. 进入 `_servo` 闭环的瞬间向终端打印一行：`>>> SERVO RUNNING: 可轻推手柄，按空格停止 <<<`。该打印只发生一次，不放在 125 Hz 循环内重复输出。
  4. 主循环只把显示快照写入内存，不在伺服循环里 `print`/`flush`。独立后台线程每 150 ms 用 `\r` 刷新一行：阶段 `PRECHECK`/`ALIGN`/`SERVO`、虚拟时间 `t`、补偿后 `F=[Fx,Fy,Fz] N`、`M=[Mx,My,Mz] Nm`、法向力 `Fn`、原始合力 `||F_raw||`。预检和对齐阶段若还没有法向力，`Fn` 显示为不可用。
  5. 运行结束、打印 JSON 摘要前停止显示线程。显示线程在退出前补打印一个换行 `\n`，避免最后的 JSON 摘要和 `\r` 刷新行粘在同一行。显示线程异常只停止显示，不改变停机、护栏和 `stop_confirmed`。
- 选择依据：现场需要预检通过后立刻进入可轻推的伺服，同时保留空格停机。力显示若放在伺服循环里同步打印，会干扰 20/30 ms 计时护栏，所以必须放到独立线程。
- 兼容性与风险：不传 `--auto-start` 时行为与现在一致。`--auto-start` 会跳过人工按 `S` 这一步，但仍要求 `--keyboard`、TTY、预检静止和卸载残余合格。空格仍不能替代实体急停。显示刷新失败不影响运动停止路径。
- 实施步骤：
  1. 增加 `--auto-start` 参数、与 `--keyboard` 的组合检查，以及跳过等 `S` 的启动路径。
  2. 进入伺服时打印一次醒目提示。
  3. 增加显示快照和后台刷新线程，主循环只更新快照。
  4. 更新 README 中的启动说明和示例命令。
  5. 补离线测试：无 `--keyboard` 时拒绝 `--auto-start`；`--auto-start` 不等 `S` 且空格仍能停机；显示线程刷新且伺服路径不依赖终端输出。
- 验证与验收：
  - `python3 -m unittest tests.test_real_force_core tests.test_real_force_transport_gravity tests.test_real_force_loop tests.test_keyboard_hardware -q`
  - `python3 -m control.real_force.run_real_force --help` 显示 `--auto-start`
  - 不连接机器人，不下发运动
  - 通过后给出带 `--auto-start --keyboard --out outputs/new_air_run_10` 的启动命令，由操作者在本地前台终端运行
- 回退方式：撤回本次入口、README 和测试改动；保留既有 `outputs/new_air_run_*` 日志。
- 审核记录：2026-12-19，本会话开发者 qy 批准本方案，并补充：程序退出或停机前由显示线程补打印换行，避免 JSON 摘要与 `\r` 刷新行粘连。保持 30 ms 力帧龄、3.5 N 硬急停、双层 20/30 ms 计时护栏和 `stop_confirmed` 不变。本轮不自动启动真机。
