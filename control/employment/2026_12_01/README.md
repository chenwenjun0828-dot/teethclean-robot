# 四档小幅姿态调整、肘部朝上与绕转约束轨迹

2026-12-01；当前牙模与标定批次 `20261130_162655`。经本会话开发者批准的方案：
`docs/superpowers/specs/2026-12-01-bounded-orientation-no-winding-design.md`。

本目录已按批准的 `docs/superpowers/specs/2026-12-01-10ms-trajectory-export-design.md` 重新导出：最大点间隔 **10 ms**，四档各约 **1.48 万点、10.45 MB**；源路径、起终点和原时序保持不变。本目录文件为当前交付，旁边已有的 `2026_12_01.zip` 未更新，仍是旧版 1.25 ms 轨迹。

四档均保持原 1853 个尖端目标位置与连续曲线参数，原名义角度 35/-20/15°；允许总旋转测地角最多调整 5°，实际最大约 2.36°。第六轴参考角 100°，保留原工具/TCP、关节限位与速度/加速度上限。全程肘部朝上，沿用前牙区路径中点沿牙面外法向退开 100 mm 的起点位置与原中点工具朝向；直线 TCP 进场，结束后用关节五次曲线回到完全相同的六关节角。时长由现有 TOPPRA 机制重新计算。

| 离面 mm | 总时长 s | JSON 点数 | 最大姿态调整 ° | 第4/6轴范围 ° | 第4/6轴累计转动 ° |
| --- | --- | --- | --- | --- | --- |
| 0 | 116.026 | 14800 | 2.345 | 55.72 / 55.79 | 151.73 / 133.65 |
| 1 | 116.501 | 14794 | 2.348 | 55.69 / 55.80 | 151.64 / 133.74 |
| 2 | 117.100 | 14798 | 2.351 | 55.66 / 55.82 | 151.55 / 133.83 |
| 3 | 117.789 | 14790 | 2.354 | 55.63 / 55.83 | 151.46 / 133.92 |

范围和累计转动包含进场、完整沿线及返程。所有轴完整周期范围 ≤180°、累计转动 <360°；依据源三次/最终控制器五次多项式的导数根计算，不取模，也不只看路点或起终角度。

## 文件与预览

- `standoff_0mm/trajectory.json` 到 `standoff_3mm/trajectory.json`：原通用格式，仅 joint_names 与 points（时间、位置、速度、加速度）。角度 rad，时间 s。
- `ur7e_saved_trajectory_executor.py`：通用脚本，与原交付脚本字节一致，没有内嵌本次轨迹。
- `delivery_manifest.json`：来源、文件哈希、源及最终导出检查结果。
- 原始源轨迹、调整后姿态参考及原预览位于仓库 `outputs/bounded_wrist_paths_20261201/`；本次 10 ms 导出、重新验收和旧交付归档位于 `outputs/bounded_wrist_10ms_20261201/`。

从仓库根目录，在 MuJoCo 中预览 1 mm 档（仅显示，不控制机器人）：

```powershell
.\.venv\Scripts\python.exe -m planning.view --plan outputs/bounded_wrist_paths_20261201/standoff_1mm/planning --camera 6 --distance 1.45 --speed 4
```

把 `standoff_1mm` 改成 `standoff_0mm`、`standoff_2mm` 或 `standoff_3mm` 可预览其他档。Space 暂停/继续，R 重播，鼠标调整视角。

仅离线检查独立 JSON（不连接 ROS/MoveIt）：

```powershell
.\.venv\Scripts\python.exe control/employment/2026_12_01/ur7e_saved_trajectory_executor.py inspect --trajectory control/employment/2026_12_01/standoff_1mm/trajectory.json
```

重新生成某档时，使用对应 `outputs/bounded_wrist_paths_20261201/standoff_<n>mm/planning_parameters.json`，并把 out 改为新的空目录。规划入口为 `python -m planning --params <参数文件>`。

## 10 ms 导出与复现

10 ms 是相邻导出点的最大间隔，不是严格固定周期。导出器保留源路点、阶段边界及时间律边界，所以部分间隔更短；四档实际最大间隔约 9.998–10.000 ms。此次四档均无需自动细化（`refinements=0`）。JSON 每点仍包含六关节位置、速度、加速度和时间，单位为 rad、rad/s、rad/s²、s。

从仓库根目录可用现有源轨迹重新导出，例如 1 mm 档。以下两个输出目录均须尚不存在：

```powershell
.\.venv\Scripts\python.exe -m control.hardware export `
  --plan outputs/bounded_wrist_paths_20261201/standoff_1mm/planning `
  --out outputs/my_10ms_export_1mm `
  --step-s 0.01 --slowdown 1

.\.venv\Scripts\python.exe -m control.hardware standalone-pack `
  --trajectory outputs/my_10ms_export_1mm/trajectory.json `
  --backend moveit --format plain --allow-geometry-only `
  --out outputs/my_10ms_pack_1mm
```

`--step-s` 属于离线导出入口，真机通用执行器不接受该参数。现场直接运行本目录更新后的 JSON，默认发送全部约 1.48 万点，无需添加 `--sample-points`。`--allow-geometry-only` 是既有独立回放兼容打包选项，不改变实机未验收状态。

此次从源轨迹重新生成并审计最终五次插值，未修改规划算法或降低原精度/碰撞/绕转约束。四档完整运动审计各约 13.3 万个样本；另独立重放每个导出点和点间中点（每档约 2.96 万个样本），自碰撞和肘部高度检查通过，打包字段逐项一致，四档离线 `inspect` 通过。原源轨迹及模型指纹核对不变。

## 真机工作站部署与使用

以下命令在连接机器人的 **Linux ROS 1 工作站**上运行。使用本目录的通用 MoveIt 脚本；本节说明运行方法，不代表本批轨迹已通过实机验收。首次应在工具远离牙模的条件下核对运动。

### 1. 准备文件和现场环境

将本目录整体复制到工作站，保留根目录的 `ur7e_saved_trajectory_executor.py` 和四个 `standoff_<n>mm/trajectory.json` 的相对位置。终端进入复制后的 `2026_12_01` 目录，后续命令均从此处执行；不需要复制 Windows 虚拟环境，也不依赖 MuJoCo、TOPPRA 或本项目源码。

工作站需要 Python 3、NumPy、ROS 1、`moveit_commander` 及对应 ROS 消息包。先 source 现场实际的 ROS/Catkin 环境，启动正确的 **UR7e 驱动、机器人描述和 MoveIt move_group**，按现场驱动要求使机器人处于可接受外部轨迹的状态。仅启动驱动不足以使用本脚本。本仓库尚无已核验的现场 UR7e launch、工作空间路径或机器人 IP，因此这里不填写推测的启动命令。

核对实物工具安装、负载、机器人模型及牙模相对机器人基座的位置与本次规划一致。本次 TCP 平移为 UR 法兰坐标系下 `[-6.58, -2.09, 229.47] mm`；示教器中的 TCP 设置不会自动更新 MoveIt 的 URDF/TF。JSON 保存的是关节轨迹，执行时不会根据现场重新测得的牙模位置自动修正路径。

脚本默认接口如下；现场名称不同，应通过同名 CLI 选项覆盖，并在 `check` 和 `execute` 中保持一致：

| 选项 | 默认值 | 用途 |
| --- | --- | --- |
| `--group` | `manipulator` | MoveIt 六关节规划组，关节必须与 JSON 匹配 |
| `--base-frame` | `base_link` | 自动就位的参考坐标系 |
| `--tip-frame` | `tool0` | 自动就位的末端 link |
| `--joint-states` | `/joint_states` | 带有效时间戳的位置、速度反馈 |
| `--fk-service` | `/compute_fk` | 自动就位使用的正运动学服务 |
| `--cartesian-service` | `/compute_cartesian_path` | 自动就位使用的笛卡尔路径服务 |

默认自动就位的直线针对 **tool0 原点**。若要求器械尖端沿直线就位，需先在现场模型中配置与本次工具标定一致的 TCP link，再用 `--tip-frame` 指定其实际名称。

### 2. 离线检查与只读联机检查

以下以 1 mm 档为例。`inspect` 不连接 ROS/机器人；`check` 读取现场状态，不规划运动、不发送轨迹或停止命令：

```bash
python3 ur7e_saved_trajectory_executor.py inspect \
  --trajectory standoff_1mm/trajectory.json

python3 ur7e_saved_trajectory_executor.py check \
  --trajectory standoff_1mm/trajectory.json \
  --out ../check_1mm_001
```

- `offline_checks_passed`：JSON 离线检查通过，不代表现场避碰或实机验收通过。
- `read_only_checked`：联机检查通过，机器人已在 JSON 首点并停稳。
- `alignment_required`：机器人静止，但当前关节角与 JSON 首点不一致；退出码为 2，默认执行模式可另行规划自动就位。
- 其他阻断项应先排查，不通过放宽容差、忽略状态超时或修改轨迹点绕过。

### 3. 按键启动、低速回放与停止

现场核对完成后，可使用以下四分之一速度命令。**默认会先自动就位，停稳后再执行保存的完整轨迹**：

```bash
python3 ur7e_saved_trajectory_executor.py execute \
  --trajectory standoff_1mm/trajectory.json \
  --speed-factor 0.25 \
  --keyboard \
  --out ../run_1mm_001
```

在 Linux 前台交互终端运行并保持输入焦点。看到 `Ready. Press S to start` 后，按 `S` 或 `s` 启动，无需回车；按空格终止本次运行，不会续跑或自动返回。空格是软件停止，不能替代实体急停。未加 `--keyboard` 时，脚本预检后会立即开始按需就位和执行。

自动就位使用现场 MoveIt 的模型与规划场景，从当前姿态连接到 JSON 首点。**这段运动不包含在本批 MuJoCo 预览和离线自碰撞验收中**，必须单独核对现场工具、碰撞场景与可行性。默认就位平移速度上限为 `0.01 m/s`、角速度上限为 `5°/s`，独立于主轨迹的 `--speed-factor`；关节时间参数化由现场 MoveIt 配置处理。

若希望先用现场认可的方法移到 JSON 首点，再仅回放保存的轨迹，增加 `--no-auto-start`。此时起点不符会拒绝执行：

```bash
python3 ur7e_saved_trajectory_executor.py execute \
  --trajectory standoff_1mm/trajectory.json \
  --speed-factor 0.25 \
  --no-auto-start \
  --keyboard \
  --out ../run_1mm_no_alignment_001
```

### 4. 档位、速度和运行记录

将 `--trajectory` 中的 `standoff_1mm` 换为 `standoff_0mm`、`standoff_2mm` 或 `standoff_3mm` 即可切换档位，不需要修改脚本。每次运行使用新的 `--out` 目录，日志存放在交付目录外，不覆盖已有记录。

`--speed-factor 1` 为原时序，`0.25` 为四分之一速度。主轨迹在内存中按 `t/s`、`dq*s`、`ddq*s²` 缩放，JSON 不变；1 mm 档四分之一速度的主轨迹指令时长约 `466.004 s`，不含等待按键、自动就位及现场速度缩放。大于 1 的倍率还需通过现场关节速度/加速度上限检查，首次部署不建议加速。

默认发送所有原始点。不要直接添加 `--sample-points` 抽稀：稀疏点之间重新插值可能改变路径，原完整轨迹的插值验收不再直接适用。完整选项可查看：

```bash
python3 ur7e_saved_trajectory_executor.py execute --help
```

查看输出目录的 `run_report.json`，以 `status=completed` 确认完整执行结束。`cancelled_before_start` 和 `operator_stopped` 也可能返回退出码 0，分别表示启动前取消和人工停止，不能当作完整执行成功。

当前脚本提供关节状态、起点、执行结果及停止确认，**不包含恒力控制、力超限停止、TCP 跟踪监控或独立看门狗**。它不在运行时重新检查主轨迹的完整避碰，也不验证任意输入 JSON 的来源指纹。此交付的仿真/离线结果与下述实机未验收状态继续保留，不能用于宣称接触运行已获验证。接口与后端细节见[硬件模块说明](../../hardware/README.md)。

## 验证范围

源轨迹和最终导出插值均通过位置精度、相对调整参考的原 1° 插值精度、相对原朝向的 5° 范围、速率、现有 MuJoCo 自碰撞代理及肘部朝上检查。原源轨迹已有独立 MuJoCo 0.002 rad 重放记录；本次对 10 ms 导出的每个点及中点重新独立重放，检查自碰撞与肘部高度；逐字段核对打包前后 JSON，四档离线 inspect 通过。当前数值见 `outputs/bounded_wrist_10ms_20261201/standoff_<n>mm/delivery_validation.json` 和本目录总 manifest。

上次实现的回归记录：规划 188 项、契约/导出 136 项、最终打包门槛 78 项通过；pipeline dry-run 与 git diff --check 通过。根目录 504 项仍有原有 8 项失败及 1 项跳过：1 项场景高度、6 个接触曲面层子测试和 1 项工作段接触测试。这些历史测试日志保存在原输出目录，未修改测试预期或碰撞保护。本次只重导出数据，未重复运行源码回归；本次验收日志保存在新的 10 ms 输出目录。

此交付只完成上述仿真与离线检查。牙模/环境完整避碰、动力学及真机执行尚未验收；仍保留 execution_ready=false、hardware_execution_ready=false。轨迹可能平滑经过第五轴 0° 附近，不宣称避开所有奇异点。0 mm 是几何离面目标，不代表已实现接触力控制。
