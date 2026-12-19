# 接触导纳行程上限改为可审核配置
- 状态：已批准
- 问题与目标：`outputs/tooth9_contact_0p5N_1` 已完整跑完，但 4080 拍中有 3825 拍顶在 `-3.000 mm` 限幅，`Fn` 最大仅 `0.302 N`，未建立稳定 `0.5 N` 接触。当前 `AdmittanceConfig.max_displacement_m` 默认 `0.003`，`run_real_force.py` 构造核心时只传入 `target_force_N`，CLI 和 `execution-config` 都不能改这个上限。目标是允许本次重跑把行程放宽到 `0.007 m`，同时保持 `max_normal_speed_m_s=0.002`、30 ms 力帧龄和 3.5 N 硬急停不变。
- 范围：拟改 `control/real_force/run_real_force.py`、`control/real_force/README.md`、`tests/test_real_force_loop.py`，以及审核通过后的 `outputs/tooth9_prep/APPROVED_CONTACT_EXECUTION.json`。不改 `admittance_core.py` 默认值，不改轨迹姿态，不启动机械臂。
- 设计：
  1. `execution-config` 增加可选字段 `max_displacement_m`。缺省仍为 `0.003`，避免影响既有空中试手配置。
  2. Runner 用该值构造 `AdmittanceConfig(target_force_N=..., max_displacement_m=...)`。现有伺服行程检查继续读取 `self.core.config.max_displacement_m`。
  3. 本次接触配置写入 `max_displacement_m=0.007`。CLI 不新增可随意放宽行程的开关。
  4. `max_normal_speed_m_s`、`max_normal_accel_m_s2`、30 ms 力帧龄、3.5 N、0.3 mm/拍保持不变。
- 选择依据：行程上限属于每次接触审核项，放进已签字的 execution-config 比新增 CLI 更不容易被误用。保留 3 mm 默认值，旧配置行为不变。
- 兼容性与风险：放宽到 7 mm 后，器械可沿内法向多压入 4 mm。若实际牙面偏差大于 7 mm，仍会顶限。3.5 N 急停仍独立生效。进场 `moveJ` 仍是关节运动，需单独审核。
- 实施步骤：审核通过后改 runner 读取该字段；补默认 3 mm 与显式 7 mm 的离线测试；更新 README；再按新的退开位姿更新接触配置中的进场证据和 `max_entry_distance_m`。
- 验证与验收：`python -m unittest tests.test_real_force_core tests.test_real_force_transport_gravity tests.test_real_force_loop tests.test_keyboard_hardware -q` 全部通过。通过后只汇报，不自动启动真机。
- 回退方式：撤回 runner、README、测试和接触配置中的行程字段；保留 `outputs/tooth9_contact_0p5N_1` 日志。
- 审核记录：2026-12-19，本会话开发者 qy 批准按本方案实施：execution-config 支持可选 `max_displacement_m`，缺省 0.003，不新增 CLI；保持 2 mm/s、30 ms 帧龄和 3.5 N 不变；更新接触配置为 7 mm 行程、0.06 m 进场上限并重写进场证据；跑通离线回归；不启动机械臂。
