# 真机力控空中试手入口补齐 query 模式与保守参数
- 状态：已批准
- 问题与目标：阶段 1 标定与卸载检查已通过。空中试手入口 `python -m control.real_force.run_real_force` 目前构造 `KunweiForceSensor(ip, port)`，默认 `mode='stream'`，没有 `--sensor-mode`。现场已验证 `query` 约 125 Hz、最大间隔 < 14 ms；`stream` 经串口服务器攒包后会出现约 41–50 ms 空窗，会被现有 30 ms 断流护栏停机。入口也不能单独设置 0.10 N 死区。当前仓库没有 `execution_ready=true`、`robot_execution_allowed=true`、`simulation_only=false` 且带 `tcp_pose` 的真机轨迹，也没有现场 `execution-config`。本方案只补齐入口采集模式与可选保守参数，不授予现有轨迹真机执行资格，不启动空中试手。
- 范围：
  - 涉及：`control/real_force/run_real_force.py`、`control/real_force/README.md`、`tests/test_real_force_loop.py`
  - 不涉及：不下发机械臂运动；不改 30 ms / 3.5 N / 0.3 mm 护栏；不改 `kunwei.py` 协议；不改写 `outputs/new_calibration/gravity_calib.json` 中已辨识的零偏和 `g_world`；不伪造轨迹来源标志；不创建假审核的 execution-config；不改键盘实现；不进入接触。
- 设计：
  1. CLI 增加 `--sensor-mode {stream,query}`，默认 `stream`，与标定入口一致。`main()` 把该值传给 `KunweiForceSensor(..., mode=args.sensor_mode)`。空中试手命令显式传 `--sensor-mode query`。
  2. CLI 增加可选 `--deadband-n`。未给时继续使用标定文件中的 `deadband_N`（当前为 0.0）。给出时，仅覆盖运行期补偿器死区，不改标定文件字节和 SHA256。硬急停仍使用未滤波、无死区补偿力。空中试手拟用 `0.10`，覆盖已测静态残余均值 0.065 N / 最大 0.072 N。
  3. 导纳阻尼保持现有 `AdmittanceConfig.damping_Ns_m=300`，本次不增加阻尼 CLI，不改核心阻尼。
  4. 其余保守项沿用现有入口，不改默认：`--target-force-n 0`、`--speed-scale 0.25`、导纳法向速度上限 2 mm/s、位移上限 ±3 mm、单拍位置限幅 0.3 mm、`--emergency-force-n 3.5`、帧龄上限 30 ms。
  5. `R_flange_sensor` 继续从 `--gravity-calib` 读取；`R_flange_tcp`、`force_scale_to_n`、`torque_scale_to_nm`、`T_base_planning_world`、`active_tcp_offset`、`normal_base` 继续只从 `--execution-config` 读取。入口不直接打开 `R_flange_sensor.json` / `R_flange_tcp.json`。
- 选择依据：query 模式已在标定链路验证，空中闭环必须使用同一采集模式，否则 30 ms 护栏会在 stream 空窗上误停。死区做成可选 CLI，避免改写已验收标定文件。阻尼保持 300 N·s/m。不在本次放宽来源门禁。
- 兼容性与风险：不传新参数时行为与现在一致。`--deadband-n` 只影响导纳输入，不影响 3.5 N 硬急停。即使入口补齐，没有合格轨迹和现场 execution-config 时 CLI 仍应拒绝运动。`q` 不是停止键；软件停止键是空格，实体急停仍是现场主停止手段。RTDEControl 连接会上载控制脚本，但不等于已授权运动。
- 实施步骤：
  1. 给 `run_real_force` 增加 `--sensor-mode`，默认 stream，query 传入传感器。
  2. 增加 `--deadband-n`；不增加阻尼 CLI，阻尼保持 300 N·s/m。
  3. 更新 README 中的空中试手命令与参数说明。
  4. 补充单测：默认 stream、显式 query、死区覆盖不改标定哈希、未滤波急停不受死区影响。
- 验证与验收：
  - `python -m unittest tests.test_real_force_core tests.test_real_force_transport_gravity tests.test_real_force_loop tests.test_keyboard_hardware -q`
  - `python -m control.real_force.run_real_force --help` 显示 `--sensor-mode`
  - 不连接机器人，不下发运动
  - 通过条件：默认仍为 stream；`--sensor-mode query` 传到传感器；30 ms / 3.5 N 断言保持原样
- 回退方式：撤回本方案修改的入口、README 和测试；保留 `outputs/new_calibration/` 标定结果。
- 审核记录：2026-12-19，本会话开发者 qy 明确批准本方案三项决策：给 `run_real_force` 补 `--sensor-mode`（默认 `stream`，支持 `query`）；空中试手死区 `0.10 N`；阻尼保持 `300 N·s/m`。批准范围仅限入口采集模式与运行期死区，不含下发机械臂运动、不含放宽 30 ms / 3.5 N 护栏、不含授予现有轨迹真机执行资格。
