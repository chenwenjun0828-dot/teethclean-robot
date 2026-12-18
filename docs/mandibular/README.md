# 下颌六区域运动规划全流程

首次运行：准备环境 → [选择或修改参数](#mandibular-params) → [规划八条路径](#mandibular-plan) → [MuJoCo 预览](#mandibular-view) → [位置控制仿真](#mandibular-replay) → [导出关节 JSON](#mandibular-json)。已有规划时，从第 1 节直接跳到第 4、5 或 6 节。

本流程直接读取 [20261217_231538 已配准的下颌数据](../../assets/perception/sessions/20261217_231538/)，无需重新采集或提取牙龈线。一次规划得到 **2 条整侧路径和 6 条单区独立往返**。内侧和外侧分开运行，不会自动串成一条六区路径。

| 整侧名称 | 第一区 | 第二区 | 第三区 |
| --- | --- | --- | --- |
| `inner` 内侧 | `inner_right` 右后牙 | `inner_front` 前牙 | `inner_left` 左后牙 |
| `outer` 外侧 | `outer_left` 左后牙 | `outer_front` 前牙 | `outer_right` 右后牙 |

整侧从拍摄关节位出发，每区连续扫掠一次，退出后在共同关节位停稳交接，最后返回拍摄位。单区各自从拍摄位出发并返回，**不能用三个独立往返拼成整侧路径**。

> 本批为局部牙面参考、非接触、单颌离线仿真。检查机器人自碰撞和工具、机械臂与实测下颌的碰撞，不包含上颌，不支持通过 `--check-mode` 关闭检测。TCP 旋转沿用工具模型。旧双颌 `planning --cycle` 和 `inner_preview --segments` 使用不同批次及文件格式，请勿混用。

## 1 准备环境与选择结果

在已安装完整依赖的 Linux 项目根目录打开 Bash。以下各节共用同一终端的 `P`（规划根目录），图形预览需要桌面环境。

```bash
cd /home/wqy/ros1/teethclean-robot
source .venv/bin/activate
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
P=outputs/mandibular_1217_local
CFG=config/mandibular_1217.json
```

- **查看已有结果**：若 `$P/inputs.json` 和 `$P/regions/` 均存在，直接跳至[预览](#mandibular-view)或[导出](#mandibular-json)。本机已导出的八份关节文件在 `outputs/mandibular_1217_offline_unverified/`。
- **重新规划**：使用默认参数可跳至[执行规划](#mandibular-plan)。若要调整参数，先按下一节准备配置。`outputs/` 通常不随 Git 分发。
- **重新打开终端**：再次激活环境，将 `P` 设为实际生成的目录，不能指向 `regions/`、`replay/` 或某个 JSON 文件。

<a id="mandibular-params"></a>

## 2 修改姿态、离面距离、TCP 和速度

主配置 [mandibular_1217.json](../../config/mandibular_1217.json) 通过 `region_params` 引用 [mandibular_regions.json](../../config/mandibular_regions.json)。路径相对于**项目根目录**。回放和导出会核对原配置指纹；要保留旧结果，请为新实验复制两份配置并保留副本：

```bash
EXP=config/mandibular_$(date +%Y%m%d_%H%M%S)
mkdir "$EXP"
cp config/mandibular_regions.json "$EXP/regions.json"
cp config/mandibular_1217.json "$EXP/params.json"
CFG="$EXP/params.json"
echo "$EXP/regions.json"
```

将 `$EXP/params.json` 中的 `region_params` 改为最后一行打印的实际路径，例如 `config/mandibular_20261218_153000/regions.json`。JSON 不会展开 `$EXP`。再编辑 `$EXP/regions.json`，保留六个区域，在对应条目修改参数。以下为外侧前牙的默认条目：

```json
{
  "outer_front": {"pose_angles_deg": [-17.5, 5, -18.12], "standoff_mm": 1.0}
}
```

| 参数 | 含义与约束 |
| --- | --- |
| `pose_angles_deg` | 依次为固定 Z 角、固定 Y 方位角、工具局部 X 翻转角，各为 `[-180, 180]` 度。相对局部牙面法向和重力参考系，不是机械臂基座 XYZ 欧拉角。 |
| `standoff_mm` | 基准离面距离，默认 1 mm。当前区域修正曲线允许外侧前牙 `1 ≤ d < 1.996`，其余区域 `1 ≤ d < 2.996`，不接受 0 mm 接触规划。 |
| `tcp_flange_mm` | 主配置中的法兰坐标系 TCP 位置 `[x, y, z]`，默认 `[-7.53, -0.94, 229.35]` mm。修改后重新规划，不能只平移已导出的关节点。 |
| `speed_mm_s` / `transfer_speed_mm_s` | 主配置中的沿面 / 进退场 TCP 速度上限，默认 `1.0 / 150.0` mm/s。与可视化的 `--speed` 倍速无关。 |
| `session` | 当前专用修正曲线限定 `20261217_231538`。更换牙模或标定批次不能仅替换目录。 |

规划器根据路径位置局部调整角度和离面距离，每轴角度修正上限为 20°。基准距离不是恒定间距，例如本机默认结果中内侧左后牙局部退让至约 6.39 mm。参数范围合法不代表一定存在连续无碰撞解。

<a id="mandibular-plan"></a>

## 3 执行六区域规划

第 1 节将 `CFG` 设为默认配置，第 2 节会将它切换为实验副本。先核对打印出的配置路径。规划器会创建新的 `P`，不用提前建目录。

```bash
echo "使用配置：$CFG"
P=outputs/mandibular_$(date +%Y%m%d_%H%M%S)
echo "规划目录：$P"
python -m pipeline.real_robot.mandibular --params "$CFG" --out "$P" --workers 6
```

`--workers` 允许 1 到 6，内存不足可降低。流程依次为：读取各区参考曲线与法向 → 修正局部姿态和离面距离 → 连续逆运动学 → 进退场及区域间绕障 → TOPPRA 时间规划 → 轨迹复核。此命令不打开窗口，也不运行位置控制。

确认 `$P/regions/<区域>/report.json` 六份报告的 `status` 均为 `planned` 后再继续。`segments.independent` 和 `segments.cycle` 分别对应 `independent.diagnostic.npz` 与 `cycle.diagnostic.npz`，各自的 `audit.normal_offset_mm`、`audit.max_abs_adjustment_deg`、`audit.minimum_clearance_mm` 记录实际离面范围、最大角度修正及最小净距。失败时先查看对应报告的 `error` 和终端报错；调整参数后用新目录重跑。

<a id="mandibular-view"></a>

## 4 MuJoCo 全局与局部预览

以下命令任选一条。`--diagnostic` 选择整侧或单区，`--distance` 单独控制镜头距离（米）。只播放规划关节轨迹，不运行控制器。窗口显示机械臂、洁牙器、实测下颌、扫掠线和 TCP 标记，隐藏牙椅。

```bash
# 全局：观察整臂运动、进退场和三区之间的衔接
python -m planning.visualization.inner_preview --root "$P" --diagnostic inner --speed 5 --distance 1.2
python -m planning.visualization.inner_preview --root "$P" --diagnostic outer --speed 5 --distance 1.2

# 局部：整侧近景，观察工作尖相对牙面的变化
python -m planning.visualization.inner_preview --root "$P" --diagnostic inner --speed 1 --distance 0.18
python -m planning.visualization.inner_preview --root "$P" --diagnostic outer --speed 1 --distance 0.18

# 单区：独立往返，暂停启动。outer_front 可换为表中任一单区名
python -m planning.visualization.inner_preview --root "$P" --diagnostic outer_front --speed 1 --distance 0.18 --paused
```

`--speed 5` 为 5 倍速，`1` 为原速，不改变保存轨迹。空格暂停或继续，`N` / `P` 逐点前进或后退，`R` 回到起点。双击牙模重新定位视角中心，滚轮缩放，左键拖动旋转。关闭当前预览窗口后再运行下一条。

<a id="mandibular-replay"></a>

## 5 MuJoCo 位置控制仿真与结果核对

需要查看实际仿真跟踪误差时使用 `mandibular_replay`。带窗口运行一条路径：

```bash
python -m pipeline.real_robot.mandibular_replay --plans "$P" --view outer_front
```

`--view` 同样接受 `inner`、`outer` 或六个单区名。整侧按区依次开窗，手动提前关闭会中断。日志自动写入 `$P/views/` 下的新目录。若只想在同一窗口连续看三区，使用上一节。

无窗口批量仿真八条路径，并可选运行关节速度与加速度诊断：

```bash
RUN=$(date +%Y%m%d_%H%M%S)
python -m pipeline.real_robot.mandibular_replay --plans "$P" --out "$P/replay_$RUN" --workers 6
python -m control.hardware.diagnostic_rates --plans "$P" --out "$P/rates_$RUN"
```

| 结果 | 查看内容 |
| --- | --- |
| `$P/replay_$RUN/summary.json` | `paths` 中八条记录是否均为 `completed`；各 `runs` 的最大位置误差、姿态误差、最小仿真净距。 |
| `$P/replay_$RUN/<名称>/<区域>/execution_trace.csv` | 按仿真时间记录的阶段、跟踪误差和关节位置。 |
| `$P/replay_$RUN/<名称>/<名称>.simulation_only.json` | 世界坐标系的规划 TCP 位姿预览（mm、四元数 xyzw），不是六轴关节点列。 |
| `$P/rates_$RUN/rate_report.json` | 离线解析和关节限值诊断。诊断可能增加采样点，不能视为下一节原始导出文件的验证报告。 |

本机已有结果位于 `outputs/mandibular_1217_local/replay/` 和 `outputs/mandibular_1217_local/rates/`，目录名不带时间戳。

<a id="mandibular-json"></a>

## 6 导出八份机械臂关节轨迹 JSON

从 `P` 中的规划文件直接导出，无需先开窗口或运行跟踪仿真。每次 `--out` 必须是不存在的新目录。

```bash
OUT="${P}_offline_unverified_$(date +%Y%m%d_%H%M%S)"
python -m pipeline.real_robot.mandibular_json --plans "$P" --out "$OUT"
find "$OUT" -name trajectory.json -print
```

```text
$OUT/
├── inner/trajectory.json
├── outer/trajectory.json
└── regions/
    ├── inner_right/trajectory.json
    ├── inner_front/trajectory.json
    ├── inner_left/trajectory.json
    ├── outer_left/trajectory.json
    ├── outer_front/trajectory.json
    └── outer_right/trajectory.json
```

每份文件仅含 `joint_names` 和 `points`。每点按 `joint_names` 的六轴顺序存储 `positions`（rad）、`velocities`（rad/s）、`accelerations`（rad/s²）及累计时间 `time_from_start`（s）。整侧交接点只保留一次。文件采用 `offline_unverified` 格式，来自规划曲线而非跟踪日志；不含真机授权信息，不代表已验证上颌避碰或实机可执行。
