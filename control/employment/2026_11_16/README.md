# UR7e 轨迹运行说明

本目录保留一个通用 `ur7e_saved_trajectory_executor.py`，通过 `--trajectory` 读取任意路径和文件名的兼容六关节 JSON，不验证轨迹或脚本 SHA256。工作站需要脚本和所选轨迹文件，不需要克隆本项目、原始导出目录或 `deployment.json`。

**本目录的 `trajectory.json` 使用最终确认的 `scaler_1116.STL`，离面 1 mm**：姿态角 `35°、-20°、15°`，工作区半径 2 mm、负间隙阈值 -0.5 mm，连续局部严格姿态。共 16126 点，原速约 126.030 s，包含原 home 直线进场、沿线运动和直线返回原 home。生成时按要求不考虑碰撞。离面沿牙面参考法向偏置，不是沿全局 Z 轴抬高。

TCP 原点在仿真 `end_scaler_link` 中为 `(0.002215677500, 0.000026545489, 0.131960243225) m`；四元数 wxyz 为 `(0.589255622051, 0.589255622051, -0.390868023610, 0.390868023610)`。+X 沿工具轴向朝工作尖端。尖端到安装背面的法向距离为 131.960243 mm，与 CAD 图片一致。这是模型几何更新，尚未完成实物 TCP 标定。

本次升级只需替换根目录脚本，现有 1/2/3 mm JSON 保持不变。例如选择 2 mm 时使用 `--trajectory standoff_2mm/trajectory.json`，3 mm 使用 `--trajectory standoff_3mm/trajectory.json`。可改名或选择其他兼容轨迹，无需重新生成脚本。其他版本的点数和时长见 `README_standoff_2_3mm.md`。

另已新增离面 0 mm 版本，使用 `--trajectory standoff_0mm/trajectory.json`，共 16117 点、约 125.611 s，详见 `standoff_0mm/README.md`。同样使用本目录的通用脚本。

## 1. 工作站准备

- Linux、Python 3、NumPy，以及现场 ROS 1 / Catkin 环境。
- 已安装 `moveit_commander`、`rospy`、`actionlib` 和 `moveit_msgs / trajectory_msgs / sensor_msgs / geometry_msgs` 消息包。
- 先启动与实际 **UR7e** 匹配的驱动、机器人描述和 MoveIt `move_group`；在运行脚本的终端加载现场 ROS / Catkin 环境。只启动驱动还不够。
- 机器人程序、控制器和 MoveIt 执行通道应已按现场配置准备好。机器人 IP 由驱动配置，控制脚本不填写 IP。

本项目尚未核验这台 UR7e 的实际 launch 命令、模型和标定，不能直接沿用参考工程的 UR3e 启动配置。

默认接口沿用旧程序：规划组 `manipulator`、基座帧 `base_link`、末端帧 `tool0`；关节状态 `/joint_states`，执行 action `/execute_trajectory`。现场不一致时，使用 `--group`、`--base-frame`、`--tip-frame`、`--joint-states`、`--execute-action` 覆盖，完整选项见：

```bash
python3 ur7e_saved_trajectory_executor.py execute --help
```

自动直线就位需要现场 MoveIt 提供 `/compute_fk`、`/compute_cartesian_path` 服务和时间参数化能力；服务名可用 `--fk-service`、`--cartesian-service` 覆盖。就位的关节速度/加速度时间参数化沿用现场 MoveIt 的配置和缺省处理，脚本不再要求额外提供六关节加速度上限，也不修改现场 ROS 参数。

连接等待默认 **10 s**（`--connect-timeout-s`），运行时关节状态超时仍为 **1 s**（`--state-timeout-s`）。连接较慢时增大连接等待参数，无需放宽状态新鲜度。就位规划默认最多等待 30 s（`--planning-timeout-s`）。

## 2. 检查轨迹与起点

在两个文件所在目录运行，离线检查不连接 ROS 或机器人：

```bash
python3 ur7e_saved_trajectory_executor.py inspect --trajectory trajectory.json
```

启动现场驱动和 MoveIt 后，执行只读检查：

```bash
python3 ur7e_saved_trajectory_executor.py check --trajectory trajectory.json --out logs/check_001
```

`check` 不发送运动或停止命令，也不规划就位。如果机械臂已处于首点附近并停稳，报告 `read_only_checked`；默认各关节偏差不超过 `0.01 rad`（约 `0.573°`）。若当前关节姿态不在首点但状态有效且已静止，报告 **`alignment_required`**（退出码 2），表示需要就位，不代表已经完成就位或验证直线可达。

现在 `execute` 默认启用自动直线就位：不在首点时可以在当前静止姿态启动并等待 S；按 S 后先规划并执行就位，成功停稳且通过首点核对后，再执行 JSON 主轨迹。已经在首点则直接执行主轨迹。加 `--no-auto-start` 可恢复“起点不符就拒绝”的方式。

本目录 1 mm `trajectory.json` 的起始关节角如下，按 JSON 中的关节顺序排列；选择其他轨迹时，以所选文件首点为准：

| 关节 | 角度（°） | 弧度（rad，显示至六位小数） |
| --- | ---: | ---: |
| 基座 `shoulder_pan_joint` | 78.28 | 1.366244 |
| 肩部 `shoulder_lift_joint` | -46.01 | -0.803026 |
| 肘部 `elbow_joint` | 65.01 | 1.134639 |
| 腕部 1 `wrist_1_joint` | **-273.56** | -4.774523 |
| 腕部 2 `wrist_2_joint` | 29.12 | 0.508240 |
| 腕部 3 `wrist_3_joint` | -19.07 | -0.332834 |

腕部 1 保留 **-273.56°**。当前脚本直接比较实际关节角，不进行加减 `360°` 的归一化，因此不能用 `86.44°` 替代。

运行顺序：在当前静止姿态先运行 `check`，核对报告；再运行 `execute --keyboard`，显示就绪后按 S，程序按需直线就位并执行主轨迹。也可通过现场示教或已有控制程序预先到达上述姿态，从而跳过自动就位。本条轨迹的终点与起点完全一致，正常完整执行后会回到上述姿态；中途终止不会自动返回。

首点的原始数值可这样查看，数组顺序对应关节名，数值单位为 rad：

```bash
python3 -c 'import json; d=json.load(open("trajectory.json")); print(d["joint_names"]); print(d["points"][0]["positions"])'
```

关节状态必须包含六关节的位置、速度及有效时间戳。状态过期、未停稳或组内关节不匹配时，会拒绝执行。不要修改轨迹来凑当前姿态。

### 自动就位的直线与速度

直线指 **`base_frame` 中配置的 `tip_frame` 原点位置走直线**，同时姿态按最短旋转连续变化到 JSON 首点关节角在现场模型中对应的姿态。默认是 `tool0` 原点；若要求器械尖端走直线，应将 `--tip-frame` 指向现场模型中正确的尖端 TCP link。tool0 与尖端存在偏置、姿态变化时，两者的路径并不相同。

就位默认平移速度上限 **10 mm/s**、角速度上限 **5°/s**，分别可用 `--alignment-speed-m-s 0.01`、`--alignment-angular-speed-deg-s 5` 覆盖。采用 MoveIt 的笛卡尔规划和时间参数化，再对实际五次插值进行 FK 采样核对；速度是采样核对结果，不是连续解析证明。默认关节规划倍率为速度 0.1、加速度 0.075，分别由 `--alignment-velocity-scale`、`--alignment-acceleration-scale` 覆盖。

程序要求完整直线路径，开启现场规划场景碰撞检查，拒绝关节跳变和不同的末端关节分支。直线不可达、碰撞检查失败、关节位置界缺失或到位后未停稳，都不会继续执行主轨迹；不会自动改走普通关节路径。现场规划场景必须实际包含相关障碍，启用检查不代表真实环境避碰已完成验收。

## 3. 启动、停止与速度

原速运行：

```bash
python3 ur7e_saved_trajectory_executor.py execute --trajectory trajectory.json --keyboard --out logs/run_001
```

等终端显示 `Ready. Press S to start` 后：

- 按 **S / s**：按需先直线就位，成功停稳后发送一次 JSON 主轨迹。
- 按 **空格**：开始前取消；运动中取消并请求停止，随后核对执行状态和新的关节速度确认停稳。
- 按 **Ctrl+C**：中断并尝试停止。

保持 Linux 前台终端输入焦点；不需要按回车。空格是终止，不是暂停，不能续跑；规划期间按空格会丢弃规划结果，运动期间按空格停止当前阶段，不会进入下一阶段。再次执行前重新检查状态，并换一个日志目录。软件停止不能代替实体急停。没有 `--keyboard` 时，脚本通过预检后立即开始按需就位和执行流程。

两倍速运行：

```bash
python3 ur7e_saved_trajectory_executor.py execute --trajectory trajectory.json --keyboard --speed-factor 2 --out logs/run_2x_001
```

也可用 `--speed-factor 0.5` 半速运行。倍率只改变发送时的时间和导数，不修改 JSON：两倍速时间减半，速度乘 2，加速度乘 4。原速约 `126.030 s`，两倍速约 `63.015 s`，实际时长还受驱动速度缩放影响；按键监听不改变点间时序。

`--speed-factor` 只影响 JSON 主轨迹，**不改变自动就位速度**。总运行时间还需加上规划及就位耗时。

### 按时间均匀采样

指定 `--sample-points 200`，在原始完整轨迹的总时长内均匀取 200 点（包含起点和终点），按原五次插值计算每点的位置、速度和加速度，再将这 200 点发送给 MoveIt。未指定时发送全部原始点。参数可用于 `inspect/check/execute`，至少为 2；原 JSON 文件不变，自动就位的点数不受影响。

```bash
python3 ur7e_saved_trajectory_executor.py inspect --trajectory standoff_0mm/trajectory.json --sample-points 200
python3 ur7e_saved_trajectory_executor.py execute --trajectory standoff_0mm/trajectory.json --sample-points 200 --keyboard --out logs/run_0mm_200_001
```

这是按时间重新采样，不是按原始索引或 TCP 路径长度抽点。总时长不因采样改变；同时指定 `--speed-factor` 时先采样，再缩放时间和导数。报告 `original_points` 是原始点数，`points` 是发送点数，`sampling` 保存采样方式。

**减少点数可能改变新点之间的实际插值路径和运动速率，原完整轨迹的插值审计不直接适用。** 当前 0 mm / 200 点，在 16912 个检查时刻的最大 TCP 偏差约 0.085141 mm、姿态偏差约 0.029582 度，仅为采样比较结果，不是连续上界或真机精度验证。较少的点可能遗漏局部路径特征。

在本项目根目录直接重放相同 JSON 和相同采样结果，无需 `outputs` 内容：

```powershell
.\.venv\Scripts\python.exe -m planning.visualization.json_replay --trajectory control/employment/2026_11_16/standoff_0mm/trajectory.json --sample-points 200
```

绿色显示发送点之间五次重建的路径，紫色是原始路径，红点是当前 TCP；空格暂停/继续，R 从头播放。采样使用与执行器相同的实现，不连接 ROS/真机。JSON 没有牙模配准信息，因此不显示默认牙模。去掉 `--sample-points` 可重放原完整 JSON。`--snapshot path.png` 保存静态图，`--report path.json` 保存离线比较结果。

大于 1 倍速需要现场机器人模型 / MoveIt 提供六关节有效速度、加速度上限，缺失或超限会拒绝。可以用 `--joint-velocity-limits`、`--joint-acceleration-limits` 分别补充六个现场确认值，顺序与 JSON 一致、单位 rad/s 和 rad/s²；不填写猜测值，也不能放宽已知模型上限。旧程序的 `0.1 / 0.075` 是规划倍率，不能作为这些绝对限值。

## 4. 日志与常见问题

每次 `--out` 必须是新的目录。结果写入 `run_report.json` 和 `states.jsonl`，不要只看退出码：

| 状态 | 含义 |
| --- | --- |
| `completed` | 执行成功，末点和停稳检查通过 |
| `read_only_checked` | 只读检查通过，当前已在首点，无运动 |
| `alignment_required` | 只读检查发现需要就位，尚未规划或运动 |
| `operator_stopped` | 人工终止，并已确认停稳，不代表整条轨迹完成 |
| `cancelled_before_start` | 开始前人工取消，未发送轨迹 |
| `fault_latched` | 执行或停止确认异常，查看报告原因 |

若提示 `trajectory_changed_before_send`，说明所选文件在本次启动后发生变化，应停止当前运行并重新加载。脚本一次性读取 JSON，发送前用原始字节比较检测输入变化，不做 SHA256 验证。若缺少 ROS / MoveIt 模块，检查运行终端加载的环境和 Python 解释器。状态超时、起点不符和 action 不可用应按报告处理，不能以增大容差代替现场排查。

报告中的 `alignment` 保存就位规划、FK 采样、发送及完成情况；其中 `rate_audit.status=delegated_to_moveit` 表示关节时间参数化由 MoveIt 处理，不表示独立关节速率审计通过。`main_motion_sent` 单独表示主轨迹是否发送。顶层 `motion_sent` 表示任一运动阶段已发送，不能只看它判断主轨迹是否已经运行。

## 5. 数据和验证范围

本目录 1 mm `trajectory.json` 仅含六个 `joint_names` 和 16126 个 `points`。通用脚本接受任意不少于两个点的兼容轨迹；每点的 `positions / velocities / accelerations / time_from_start` 分别使用 rad、rad/s、rad/s²、s。六关节数据需有限、时间从零递增，首末点速度/加速度为零。脚本没有内嵌轨迹数组或配对哈希。当前三条轨迹包含规划好的进场、沿线和退场；现场直线就位独立生成并在主轨迹前执行，不写入或修改 JSON，也不增加执行后的返回运动。

这是已批准的 `geometry_only` 位置回放客户端，**不包含 TCP 跟踪、力阈值和独立看门狗监控，也不是恒力控制**。几何回放与 Mock 检查不能证明固定牙模接触运行、避碰、动力学或实机验证已通过。

当前新工具、1 mm 版本规划与核对记录位于项目 `outputs/scaler_1116_delivery_20261116/`，工作站只需要通用脚本和所选 JSON。交互查看当前场景与规划可在本项目根目录运行：

```powershell
.\.venv\Scripts\python.exe -m planning.view --plan outputs/scaler_1116_delivery_20261116/planning --speed 1
```

MuJoCo 查看器中空格是暂停 / 继续，N / P 切换路点，R 重新播放，与真机脚本空格终止的含义不同。该查看器用于查看保存的规划，不连接机器人。

2026-11-16 当前版本：网格替换为最终确认的 `scaler_1116.STL`，网格采用毫米到米的 0.001 缩放、Rx(180°) 旋转和 `(0,0,0.006) m` 平移，使 CAD 安装背面中心与工具 body 原点重合。TCP、1853 个姿态的关节解、时序和导数重新求解。进场约 55.568 s、沿线约 61.807 s、返回约 8.654 s；home 保持原值。

规划的连续 IK、实际插值沿线和直线进退场核对通过。ROS 导出在 16125 个区间各采样三个内部点核对 FK，并用 Bernstein 保守界检查关节范围及速率；相对原规划的最大 TCP 位置误差约 `1.18e-9 mm`。明文 JSON 全部点的位置、速度、加速度和时间与审计后的导出逐项一致，首末点静止且关节角完全相同。这些是有限采样的几何/数据一致性检查，不是连续避碰或实机精度证明。

按本轮缩减测试要求，运行工具安装的 2 项测试、新脚本独立离线 inspect，以及网格/TCP/资产指纹和完整导出数据一致性核对，均通过。实际场景编译后网格轴向极值与 TCP 的误差约 `1.95e-6 mm`。验收记录为 `outputs/scaler_1116_delivery_20261116/acceptance.json`。未重复完整回归或 Mock 运动，也没有运行碰撞、动力学积分或真机运动。

原交付 JSON、配对脚本和 README 已保留在 `outputs/scaler_1116_delivery_20261116/previous_delivery/`，模型及清单保存在 `previous_model/`；回退时应恢复对应模型和成对交付文件。旧模型或其他离面距离的动画、测试和报告不能作为本次验收。源 session 的相机坐标解释尚未现场验证，规划和导出仍保留 `simulation_only=true`、`robot_execution_allowed=false` 和 `execution_ready=false`；standalone 离线 inspect 通过不消除这些来源限制。

审核方案见项目 `docs/superpowers/specs/2026-11-16-replace-scaler1116-model-and-geometry-trajectory-design.md` 的最终模型修订；自动就位方案为 `docs/superpowers/specs/2026-11-16-ur7e-cartesian-start-alignment-design.md`。

2026-11-16 就位兼容性修订：按开发者要求移除就位阶段重复的独立关节速率审计，沿用 MoveIt 时间参数化；速度/加速度规划倍率仍为 0.1/0.075。保留末端直线与平移/角速度采样检查、到位停稳和空格停止；主轨迹大于 1 倍速的原有限值检查保持。轨迹 JSON 字节、点数与时长不变，本次仅需更新执行脚本。修订前脚本及说明保留在 `outputs/ur7e_alignment_moveit_compat_20261116/previous_delivery/`。

2026-11-16 通用脚本修订：取消轨迹绑定及脚本自 SHA256 验证，根目录脚本统一读取所选 JSON；2/3 mm 子目录仅保留各自轨迹。报告使用 `trajectory_file` 标明输入，`source_validation=not_checked_by_generic_executor`，不声明任意输入已有来源验收。修订前脚本和说明已归档至 `outputs/ur7e_shared_executor_20261116/previous_delivery/`，本次验收记录保存在同一输出目录。方案为 `docs/superpowers/specs/2026-11-16-ur7e-generic-trajectory-executor-design.md`。
