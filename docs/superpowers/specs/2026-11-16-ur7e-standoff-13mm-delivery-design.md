# UR7e 离面 13 mm 轨迹交付替换

- 状态：已批准，已实施并通过几何及离线交付验收
- 问题与目标：开发者要求沿用上一条轨迹的参数，将离面距离由 0.2 mm 改为 13 mm，替换 `control/employment/2026_11_16/trajectory.json`，明确“不用考虑碰撞”。初稿为 11 mm，开发者审核时明确改为“离面13mm吧，确认”，本方案据此更新，单位 mm。
- 范围：复用现有规划、ROS 导出及单文件构建入口生成新产物，更新交付 JSON、脚本的生成来源/配对哈希及 README。保留工作区已有自动就位实现。不修改算法、机器人/工具模型、标定、感知输入、默认保护或独立执行器的自动就位碰撞策略，不连接真机。

## 参数与流程

1. 输入仍为 `assets/perception/sessions/20261113_220209`，相机解释 `color_optical`，下颌 `outer_front`。基线为 `outputs/planning/session_straight_return_35_m20_15_20261116/` 的 request 与可复现命令。
2. 固定 `continuous` 姿态角 `[35, -20, 15]` 度；仅将 `standoff_mm` 改为 13。其余保持：`motion_mode=contact`（沿用原参数标签，不代表接触或力控）、工作区半径 2 mm、接触容差 0.5 mm（负间隙阈值 -0.5 mm）、非工作间隙 0 mm、姿态采样 0.05 mm、端部裁剪 1 mm、沿线速度 1 mm/s、进退场速度上限 150 mm/s、严格姿态审计。
3. 使用 `check_mode=geometry_only`，不调用碰撞检查。仍验证连续 IK、关节范围、插值几何与速率；不放宽失败阈值。保留 `straight_tcp_home_return_v1`：原拍摄 home 直线进场、沿线、直线返回同一 home。新时长、点数和导数由新路径重新求解，不能承诺与原轨迹相同。
4. 输出写入新的 `outputs/ur7e_standoff_13mm_20261116/` 下的 planning、export、build、acceptance 等目录；不覆盖旧规划和导出。
5. 用现有导出器核对实际 ROS 五次插值，再用 `standalone-pack --backend moveit --format plain --allow-geometry-only` 构建两文件。JSON 顶层仍仅 `joint_names/points`，点含 q/dq/ddq/t，单位依次 rad、rad/s、rad/s²、s。不得直接平移关节数值或手改哈希跳过核验。
6. 成功后先将原交付两文件保存至本次 outputs 的 `previous_delivery/`，再替换正式目录的 JSON 与配对脚本。更新 README 的离面距离、点数、时长、起终点和验证范围；原 MuJoCo 重放结果仅适用于旧 0.2 mm 轨迹，不能继续作为新文件的验收结论。

## 选择依据与风险

- 采用现有入口从同一感知输入重规划，能一致更新 IK、进退场和时序。直接改 JSON 的关节位置无法实现指定离面距离；只改轨迹文件也会触发脚本配对哈希拒绝，因此必须成对生成。
- 离面沿规划参考法向偏置，不是全局 Z 抬高 13 mm。原点到新点的差值为 12.8 mm；实际最终插值按既有几何容差核对。
- `geometry_only` 不等于避碰或硬件验收，报告保留其限制；独立客户端继续使用此前批准的几何回放策略。此次“不考虑碰撞”适用于所生成路径，不改上一方案中的现场自动就位策略。
- 新轨迹可能不可达或无法通过既有时序/几何核对。任一必要检查失败，则保留正式交付文件并报告具体原因，不改算法或伪造通过。

## 实施与验收

1. 先核对基线参数和本次有效参数，运行既有 planning 到新目录，要求状态 `geometry_only_verified`，角度、13 mm 离面和其他参数均与请求一致。
2. 核对 home、沿线参考、直线进退场、连续性和现有采样审计；必要的导出审计全部通过后才打包。
3. 核对明文 JSON 六关节、有限值、严格递增时间和静止端点；核对新旧 home 一致，原参考/源数据未被改写。不固定新轨迹点数或总时长。
4. 对生成脚本运行独立离线 inspect，核对 JSON 哈希配对，验证主轨迹 q/dq/ddq/t 完整保留。运行相关导出/打包/MoveIt Mock 回归，不连接 ROS/机器人。
5. 在验收通过后替换正式两文件，核对与构建输出逐字节一致，更新说明及验收记录，运行 `git diff --check`，检查最终工作区差异。

## 回退方式

若生成或核对失败，不替换正式文件。若替换后需回退，从本次 `outputs/.../previous_delivery/` 成对恢复原 JSON 与脚本，并恢复本次 README 相关说明；不得只恢复其中一个文件，不回滚他人改动。

## 审核记录

- 2026-11-16：开发者收到具体方案后回复“离面13mm吧，确认”，批准将离面距离更新为 13 mm，其余按本方案生成、核对并替换两文件及说明。

## 实施与验证记录

- 2026-11-16：使用现有 planning CLI，沿用交接命令，仅将 `--standoff-mm` 更新为 13、输出改为 `outputs/ur7e_standoff_13mm_20261116/planning`。新旧 request 的 config 差异只有 `standoff_mm: 0.2 -> 13.0`；session、世界变换、姿态角、采样、裁剪及其他参数一致。
- 规划状态 `geometry_only_verified`；1853 个目标姿态的方向和参数位置索引与旧版完全一致，目标位置差模长为 12.8 mm（浮点范围 `12.799999999999828` 至 `12.800000000000203` mm）。碰撞查询次数 0，未进行动力学积分。
- 规划总时长 `135.66402196658186 s`，进场 `55.118285798084294 s`、沿线 `71.36801032567305 s`、返回 `9.177725842824515 s`。沿线、直线进退场及速率核对全部通过；起终 home 与旧交付逐项一致。
- `python -B -m control.hardware export --plan outputs/ur7e_standoff_13mm_20261116/planning --out outputs/ur7e_standoff_13mm_20261116/export`：16983 点，135.664021967 s；16982 个区间各三个内部点的 FK 核对及 Bernstein 关节位置/速率界通过，相对源规划最大 TCP 位置误差约 `1.17e-9 mm`。几何来源及硬件执行限制如实保留。
- 通过既有 `standalone-pack --backend moveit --format plain --allow-geometry-only` 生成配对两文件。JSON 所有点的 q/dq/ddq/t 与导出逐项一致，严格递增时间、六关节有限数值及静止首末点通过。脚本与权威构建器一致，相对替换前版本仅配对哈希变化。
- `python -B -m unittest tests.test_ros1_hardware tests.test_standalone_hardware tests.test_plain_hardware tests.test_moveit_hardware tests.test_moveit_alignment -q`：136 项通过，跳过 1 项未配置路径的可选外部旧 JSON 读取器测试。
- 仓库外一次性验收脚本验证完整 16983 点发送字段、先就位后主轨迹、两个阶段分别停止、只读检查零发送、Python 3.8 语法及隔离 `-I` inspect。结果见 `outputs/ur7e_standoff_13mm_20261116/acceptance.json`，没有连接 ROS 或机器人。
- 核对通过后将旧 JSON、脚本及 README 保存到 `outputs/ur7e_standoff_13mm_20261116/previous_delivery/`，再替换正式两文件并更新说明。正式文件与 build 输出逐字节一致，正式脚本隔离 inspect 返回 `offline_checks_passed`，`git diff --check` 通过。
- 新 JSON SHA256：`cfa8bc16df65317cefdd3fbb5ecf179ba8afd6476ca5a22e211cc3178bafa320`；新脚本 SHA256：`559d871ea4971fdac954be73f0b6ba00f2eb3bbd06a1e4408bf1e9466cbccdb9`。
- 未新增依赖、未修改控制实现或现场自动就位策略，无批准范围外改动。所有结果限于采样几何、数据一致性和 Mock；碰撞、动力学、现场在线就位及硬件验收均未完成。旧 0.2 mm 轨迹动画不适用于新文件。
