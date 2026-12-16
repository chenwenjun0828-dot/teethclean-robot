# 输入一次真机配准结果，生成含 0、1、2、3 mm 四档轨迹的 UR7e 工作站文件夹

- 状态：已批准实施（仅离线流程）
- 审核记录：2026-12-16，开发者在本会话审阅四档修订稿后回复“好的，开始实施”。范围为单入口、0/1/2/3 mm 独立规划、按 `control/employment/2026_12_01/` 组织 MoveIt 文件夹和离线验证。不授权真机运动或改变来源放行规则。

## 使用方式与目标

感知同学完成采集、配准和区域发布。规划负责人只提供**本批配准结果目录**。在项目根目录运行一次拟新增的命令，路径含空格时加引号。

```powershell
.\.venv\Scripts\python.exe -m pipeline.real_robot "assets/perception/sessions/20261130_162655"
```

上面示例用于说明输入格式。该批次有真机执行限制，不能用来演示实机放行。

入口自动读取同一批次、同一颌和区域，对离面 **0、1、2、3 mm** 逐档独立仿真规划、定时、审计并导出完整轨迹，再生成一份通用脚本。无需输入四次、手工拼接 JSON 或指定输出路径。四档可分别回放和选用，不串联执行。

**交付成功时只需复制一个目录**。终端打印其绝对路径、批次、区域、离面距离、点数和时长。拟定目录如下。

```text
outputs/real_robot/<批次>_<运行时间>_<唯一编号>/
├── robot_package/                           整体复制到 Linux 工作站
│   ├── ur7e_saved_trajectory_executor.py     现有通用 MoveIt 执行器
│   ├── standoff_0mm/trajectory.json          0 mm 独立轨迹
│   ├── standoff_1mm/trajectory.json          1 mm 独立轨迹
│   ├── standoff_2mm/trajectory.json          2 mm 独立轨迹
│   ├── standoff_3mm/trajectory.json          3 mm 独立轨迹
│   ├── delivery_manifest.json               批次、参数、文件哈希及检查范围
│   └── README.md                            本包的环境要求、核对及现场启动说明
├── planning/standoff_<n>mm/                 各档仿真规划和回放文件，n 取 0、1、2、3
├── ros_export/standoff_<n>mm/               各档完整导出包与插值审计
└── pipeline_report.json                     总状态、失败原因、产物位置
```

目标工作站已具备 Python 3、NumPy、ROS 1、匹配的 UR7e 驱动和 MoveIt 环境。文件夹不依赖 Windows 项目源码、MuJoCo、原配准目录或绝对路径。操作者在工作站使用相对路径完成离线 `inspect`、只读 `check` 和获准后的独立启动。生成文件夹的电脑不连接设备，不发运动指令。现场自动就位若发生，属于保存轨迹之外的运动。

## 当前问题与可实现边界

现有 `pipeline.run` 从仿真采集开始。真实配准链已有独立规划、ROS 导出和 MoveIt 打包能力，手工串接可能混用批次。以下为 2026-12-16 实查结果。

- 现有 `config/planning_session_optical_preview.json` 通过输入检查，但会在 IK 和时序之前停止。12 月 1 日原参数的 `orientation_policy`、`orientation_deviation_deg`、`wrist_reference_deg` 已被当前 planning 拒绝。保留交付格式，使用当前算法重新规划，不能承诺历史轨迹逐点相同。
- 已对参考目录中四个 JSON 分别执行通用脚本的离线 `inspect`，均通过且未发送运动，SHA256 均与 `delivery_manifest.json` 一致。按 0、1、2、3 mm 顺序，参考点数为 14,800、14,794、14,798、14,790，时长约 116.026、116.501、117.100、117.789 s。新批次按实际规划结果确定点数和时长。原清单仅确认自碰撞，牙面环境避碰、动力学和硬件就绪均为 false。原 1 mm 导出包受保护入口返回 blocked。通用执行器不会自行核实原始来源。
- **现有代码无法仅凭任一新配准目录取得完整真机交付许可。** `planning/session.py` 固定写入 `robot_execution_allowed=false`，`planning/motion_planning/continuous.py` 固定写入 `simulation_only=true`。导出还要求相机状态为 `live_tf_verified`。当前 optical 包无该现场核验。即便 full 仿真成功，现有 MoveIt 完整检查分支也会拒绝。修改 JSON 标记、跳过来源检查或换用未经验证的轨迹均不能解决这一问题。

## 一次确定的参数与交付条件

日常唯一必填项是配准目录。由 `config/real_robot.json` 集中管理统一工况及四档列表 `[0, 1, 2, 3]`（mm），不绑定历史 session 或输出路径。拟沿用当前 `config/planning_pose_angles.json` 的下颌 `outer_front`、`simple`、三角度 `[6.37, 13.26, -0.4]` 度作为仿真试验起点，替换原单档离面值。这些角度尚未获四档或现场验证。参考目录约定输出布局和点表格式，旧规划参数不会自动迁移。

每档向规划器传入自己的 `standoff_mm`，保留零值。拟沿用当前 `planning.config.Config` 的模式推断，0 mm 采用 `contact` 几何目标，1、2、3 mm 采用 `non-contact`，记录各档实际模式。0 mm 不提供恒力控制或接触安全证明。各档独立求解姿态和 IK、进场、沿线、返程与时间参数，不平移或重命名其他档的结果。失败不自动调小间隙、改区、换角或切换检查模式。

| 结果 | 入口行为 |
| --- | --- |
| 四档完整检查与来源放行均通过 | 按 `full` 和严格姿态审计规划，要求四档碰撞、动力学、已验证加载、导出插值及完整来源检查全部通过，再一次性发布 `robot_package/`。现场状态仍须单独核对。 |
| 来源受限或任何一档失败 | 公共输入无效时整批停止。单档失败时停止该档后续阶段，保留诊断，其他有效档可继续离线核对。整批非零退出，列出各档状态、原因和报告路径，不留下不完整的 `robot_package/`，不借用旧批次补档。 |
| 需要复核 12 月 1 日同款文件格式 | 仅在开发者另行明确选择兼容测试时，复用现有 `self_collision` 审计和 MoveIt 明文打包能力，输出 `offline_unverified/`，保留全部阻断项。不得自动回退到此分支，不算真机交付成功。 |

**达到实际交付目标还需解决来源放行。** 先与感知和现场负责人核实是否已有可验证的相机现场 TF、配准批次、机器人和工具标定、适用工况及放行记录，明确这些记录如何绑定到本批输入和本次轨迹。若这些证据已存在，需补充其实际格式、校验方、有效期及错配拒绝规则，另行审核涉及感知、规划和硬件契约的改动。当前仓库尚未找到这条受信输入路径。该依赖解决前，只能验收离线生成和阻断行为，不能宣称单输入真机交付已完成。

## 范围与内部实现

新增 `pipeline/real_robot/` 包及中文说明、`config/real_robot.json`、根目录 `tests/` 集成测试，更新 pipeline、配置说明和项目结构索引。编排只传参数和管理产物，复用已有模块，不改现有入口、算法、模型、标定、硬件通信和安全门槛。保留工作区其他开发者对 pipeline、planning、control 等的改动。

1. **接收本批输入**。通过 `perception.sessions` 检查完整 optical session 的 `planning_input_manifest.json`、拍摄关节、双颌变换、引用的标定与配准文件、目标区 PreparedRegion 及来源指纹。缺项列出具体路径。单个矩阵、CSV 或某个区域子目录不具备现有建场所需信息。禁止自动选择最新批次、使用默认牙模替代或回退到仿真采集。
2. **规划**。复用 `pipeline.parameters` 和 planning 入口。由 `build_session_simulation` 恢复双颌和拍摄关节，`with_world_base` 将扫描局部几何映射到世界一次。基座和世界位置为 m，离面为 mm，输入姿态为度。调用 `planning.pipeline.run`，核对请求、报告、来源、区域和实际定时轨迹。禁止仅导几何、非严格审计和调用执行选项。
3. **逐档导出**。调用 `control.hardware.ros_export.export_plan`，最大点间隔 0.01 s，原速，保留关节顺序映射、起止点和阶段边界。复用来源、插值、进返程、路径与运动审计，使用 `load_bundle` 复核各档导出包。每个 JSON 顶层只含 `joint_names` 与 `points`。各点保留 `positions`、`velocities`、`accelerations` 和 `time_from_start`（rad、rad/s、rad/s²、s）。
4. **合并为一个交付目录**。逐档调用 `pack_standalone(backend='moveit', format='plain')`，分别核对每点与对应导出数据。确认四份生成脚本哈希一致，根目录只保留一份，并用该脚本逐档离线 `inspect`。清单沿用 `script` 和 `trajectories` 结构，每个 `standoff_mm` 唯一对应一条记录，含相对路径、哈希、点数、时长及审计结果。核对同一批次、区域、工具及源指纹和各档实际离面参数。全包通过后才将暂存目录改名发布。总报告分别记录各档阶段、源限制和 `motion_sent=false`、`hardware_validated=false`。中断或重复运行不得覆盖旧结果。

## 验证、验收与回退

- 只传一个含空格的 session 路径即可运行。同批运行两次不覆盖，换批后所有来源与报告同步更换。缺文件、指纹改变、仅几何、动力学失败、插值不通过、来源受限或脚本核对失败均不能发布正式包。
- 使用隔离目录与 Mock 验证四档齐全、零值未被默认值覆盖、单档失败、错放档位、重复档、脚本不一致、来源混批和无设备通信。用现有 optical 包实测下颌单区四档，记录实际阻断项。用 12 月 1 日四档分别回归明文格式。把生成文件夹复制到仓库外，使用同一脚本和相对路径逐档 inspect，逐点比对各自导出包，确认无额外根目录轨迹或重复执行器。Mock、旧包和离线检查不能代替新批次交付验收。
- 最终验收要求一份有真实、可验证放行依据的新批次，从单目录输入到生成独立文件夹全程无手工转存。现场运行由工作站负责人单独验收，本任务不驱动机器人。
- 实施后运行新增集成测试、session、ROS、MoveIt 和就位回归、根目录 unittest、原 pipeline dry-run 与 Git 差异检查。回退时仅撤销本次新增入口、配置、测试和文档增量，保留原命令、配准输入及所有既有交付。
