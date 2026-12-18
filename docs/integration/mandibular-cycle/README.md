# 下颌内外侧三区：启动、调参与结果

适用扫描批次 `20261130_162655`。每侧是独立的三段非接触轨迹，各区域一次扫完，含进出场和口外转场。**本批只允许仿真，不是真机执行包。** 两侧之间没有另行验证的连续运动。

## 1. 环境

从仓库根目录运行以下 Bash 命令。当前工作区已有 `.venv`，只需设置 `py`。新环境使用 Python 3.11，需完整的 `assets/`、`config/` 和感知会话；图形回放需要可用显示环境。Windows 安装见[根 README](../../../README.md)。

```bash
# 仅新环境执行下面两行
python3.11 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt -c requirements-perception-lock.txt
```

```bash
py=.venv/bin/python
"$py" -m planning --help
```

## 2. 主入口：一条命令规划六区

```bash
cfg=config/planning_mandibular_cycle.json
run=outputs/jaw_$(date +%Y%m%d_%H%M%S)
"$py" -m planning --params "$cfg" --out "$run" --dry-run
"$py" -m planning --params "$cfg" --out "$run"
```

`--dry-run` 仅校验参数。正式命令默认 `cycle=both`，依次规划内侧和外侧，分别进行无窗口 MuJoCo 位置控制仿真及 JSON 回读。两侧各自回到采集姿态，并非一条连续六区指令。每次重跑都换新目录。某区失败时整次命令报错，查看终端、`$run/failure.json` 和最后生成的区域目录；不得把残留分段视为完成。

### 修改角度、距离和速度

1. [主配置](../../../config/planning_mandibular_cycle.json) 设置 `cycle`（`inner`、`outer`、`both`）、`speed_mm_s`（扫掠 TCP 速度上限，默认 1）、`transfer_speed_mm_s`（进退场上限，默认 150）及 `check_mode`。显式 CLI 参数覆盖主配置。
2. [分区配置](../../../config/mandibular_regions.json) 中修改对应区的 `pose_angles_deg` 和 `standoff_mm`。建议另存一份参数文件并用 `--region-params` 指向它。文件路径按仓库根目录解析。规划单侧时可提供完整六区表或该侧全部三区；`both` 必须提供六区。不要同时传入单区 `--region` 或 `--pose-angles-deg`。
3. 例如仅把内侧右后牙第一角从 -145.63 改成 -145.53°、离面基准改为 1.1 mm，该行变为 `"inner_right": {"pose_angles_deg": [-145.53, -106.25, 23.75], "standoff_mm": 1.1}`。其余区保持原值。基准范围为外侧前牙 `[1, 1.996)` mm、其余区域 `[1, 2.996)` mm。数值合法不代表一定能规划成功。
4. 仍以局部牙面为参考，`pose_angles_deg` 顺序见第 4 节。离面数值是基准，不是恒定距离；增大基准时压缩一般退让区的增量，保留较高的绕行段。内前牙参考参数 49–57 mm 上限 4.3 mm，内左后牙 7–13 mm 上限 6.5 mm。改动后须整侧重算。

```bash
# 已修改默认分区文件时，单独规划内侧；速度可以在此覆盖
"$py" -m planning --params "$cfg" --cycle inner --speed-mm-s 1 --transfer-speed-mm-s 150 --out "${run}_inner"
# 只运行外侧几何诊断，无碰撞检查、无仿真或执行包
"$py" -m planning --params "$cfg" --cycle outer --check-mode geometry_only --out "${run}_diag"
```

`full` 为默认值。`self_collision` 仅检查机械臂与器械自碰撞，`geometry_only` 跳过碰撞；这两种诊断只写单区结果和单侧 `diagnostic.json`，没有联播、位置控制或执行 JSON。主入口不接受 `--execute`，`full` 自行完成仿真。其他标定、牙模、工具或 TCP 不能直接套用本批轨迹。

### 查看刚生成的结果

```bash
"$py" -m planning.visualization.inner_preview --segments --root "$run/inner" --speed 5 --distance 1.2
"$py" -m planning.visualization.inner_preview --segments --root "$run/outer" --speed 5 --distance 1.2
```

`--cycle inner --out "${run}_inner"` 的回放目录是 `"${run}_inner/inner"`。已有旧结果可直接回放：

```bash
"$py" -m planning.visualization.inner_preview --segments --root outputs/inner_continuous_1217 --speed 5 --distance 1.2
"$py" -m planning.visualization.inner_preview --segments --root outputs/outer_continuous_1217 --speed 5 --distance 1.2
```

依次打开，关闭前一个窗口后运行下一条。看口内细节用 `--distance 0.18`，原速用 `--speed 1`，初始暂停加 `--paused`。这里读取原始 `summary.json` 和 `preview.npz`，不是下文的 JSON 采样文件。回放不重新验证动力学。

## 3. 兼容入口：固定默认参数、分区调试

```bash
run=outputs/jaw_$(date +%Y%m%d_%H%M%S)
"$py" -m planning.tools.outer_cycle --inner --out "${run}_inner"
"$py" -m planning.tools.outer_cycle --out "${run}_outer"
```

每次使用新目录。也可分区生成后再合并，以下是内侧的替代命令，勿与上面的整侧输出混用：

```bash
root=outputs/inner_parts_$(date +%Y%m%d_%H%M%S)
"$py" -m planning.tools.outer_cycle --inner --region inner_right --out "$root"
"$py" -m planning.tools.outer_cycle --inner --region inner_front --out "$root"
"$py" -m planning.tools.outer_cycle --inner --region inner_left --out "$root"
"$py" -m planning.tools.outer_cycle --inner --assemble --out "$root"
```

外侧去掉所有 `--inner`，依次使用 `outer_left`、`outer_front`、`outer_right`。单区生成不运行控制器。相邻区共享交接位姿，更改输入后需在同一配置下重做整侧，不能混用历史分段。

| 顺序 | 区域 | 局部基准三角度 (°) | 本批参考离面峰值 (mm，约) |
|---|---|---|---:|
| 内 1 | `inner_right` | -145.63, -106.25, 23.75 | 2.105 |
| 内 2 | `inner_front` | -136.25, -81.25, 8.75 | 4.205 |
| 内 3 | `inner_left` | 143.75, -101.87, -26.25 | 6.390 |
| 外 1 | `outer_left` | -46.87, 46.88, -98.13 | 2.998 |
| 外 2 | `outer_front` | -17.5, 5, -18.12 | 1.998 |
| 外 3 | `outer_right` | 135, -116.88, -60 | 2.998 |

旧工具 `outer_cycle` 固定全工具非接触检查，包括工作尖、双颌和机械臂相关碰撞检查。它复用主入口实现，但不读取可编辑的六区参数文件，也不自动导出 JSON。基准角度与退让逻辑见 `planning/pose_search/outer_profile.py`。旧分段如缺少当前来源记录需重新生成，历史预览仍可播放。

## 4. 更改参数进行单区试算

可先在浏览器查看姿态：`"$py" -m planning.visualization.pose_angles --params config/planning_pose_angles.json`，打开终端显示的地址，选对应区域和局部牙面。实际试算使用以下通用入口，**不是第 3 节的三区算法**：

```bash
region=inner_right
angles=(-145.63 -106.25 23.75)
gap=1.0
check=full
trial=outputs/${region}_${check}_$(date +%Y%m%d_%H%M%S)
args=(--perception-session assets/perception/sessions/20261130_162655
      --session-camera-frame color_optical --jaw mandibular --region "$region"
      --planning-mode local_surface --pose-angles-deg "${angles[@]}"
      --motion-mode non-contact --standoff-mm "$gap" --check-mode "$check"
      --headless --out "$trial")
"$py" -m planning "${args[@]}" --dry-run
# 确认输入后实际规划
"$py" -m planning "${args[@]}"
```

每次改前四个变量后重新运行整个代码块，包括构建 `args`。例如外侧前牙用 `region=outer_front`、`angles=(-17.5 5 -18.12)`；试算 1.5 mm 用 `gap=1.5`。`--dry-run` 只校验输入，不检验可达性。

- `angles` 按 `ANGLE AZIMUTH FLIP` 排列，单位度。前两项为局部重力参考架的倾角、方位角，第三项为工具 X 轴翻转；不是机械臂关节角。`local_surface` 默认允许 ±5° 修正；严格跟随局部输入可改为 `continuous`。
- `gap` 沿牙面外法向，单位 mm，不是器械所有部位的最小净距。
- `check=full` 用于完整检查；`self_collision` 仅自碰撞；`geometry_only` 关闭碰撞，仅分析几何可达性。后两者不能执行。`--export-geometry-only` 则在姿态和 IK 前就停止，不是同一选项。
- 单区入口没有三区特定的退让与交接策略，同样的角度也可能无解。检查 `$trial/planning_report.json` 和终端异常；失败时可能没有完整文件。本会话禁用 `--execute`。

## 5. 输出与验收

第 2 节 `full` 模式的每侧输出（`$run/inner` 或 `$run/outer`）：

| 文件 | 用途 |
|---|---|
| `cycle_parameters.json` | 本侧实际使用的参数快照 |
| `<region>/0/request.json`、`planning_report.json`、`trajectory.npz` | 请求、审计和单段时序；不是可单独执行的标准单区计划 |
| `simulation_only.json` | 全侧分区采样结果，仅仿真；保留两个交接点各自的前后端点 |
| `preview_report.json` | JSON 的 SHA256、拼接去重后的点数、时长和最大时间间隔 |
| `summary.json` | 区域顺序、时间、指纹、交接检查；只使用 `segments` 列出的目录 |
| `simulation_summary.json` | 顶层及三个 `reports` 均应为 `status=completed`；检查 `minimum_actual_clearance_mm` 和 `max_position_error_mm` |
| `<region>/0/preview.npz` | 含进退场的关节计划与插值信息 |
| `<region>/0/reference.npz` | `parameter_m` 曲线参数、`angles_deg` 局部角度、`standoff_mm` 参考离面 |
| `<region>/0/audit.json` | 规划采样检查、会话、工具及轨迹指纹 |
| `<region>/0/execution_report.json`、`execution_trace.csv` | 位置控制仿真结果和日志，不是指令源 |

```bash
"$py" -m json.tool "$run/inner/preview_report.json"
"$py" -m json.tool "$run/outer/simulation_summary.json"
```

主入口按清单从各段原始计划调用 `control.hardware.ros_export.export_points` 采样，最大间隔 0.01 s，含额外时序节点，非固定频率。不是仿真实测值。默认参数的 `preview_report.json` 内侧 40070 个、外侧 33791 个独立时刻：

| 文件 | 含分区端点的采样数 | 计划时长 | 原仿真最小采样净距 |
|---|---:|---:|---:|
| `inner/simulation_only.json` | 40072 | 339.861 s | 0.01857 mm |
| `outer/simulation_only.json` | 33793 | 251.912 s | 0.03440 mm |

`joint_names` 决定六轴顺序。`segments[].samples[]` 中的 `positions`、`velocities`、`accelerations` 分别为 rad、rad/s、rad/s²。`time_from_start` 每区从 0 秒开始；整侧时间为 `segment.start_s + sample.time_from_start`，相邻段各保留一次交接端点。查看摘要：

```bash
"$py" - "$run" <<'PY'
import json, pathlib, sys
for path in pathlib.Path(sys.argv[1]).glob('*/simulation_only.json'):
    data = json.loads(path.read_text())
    print(path.parent.name, data['duration_s'], data['robot_execution_allowed'])
    for part in data['segments']:
        print(part['region'], part['start_s'], len(part['samples']))
PY
```

## 6. 真机限制

本批 `robot_execution_allowed=false`、`simulation_only=true`、`execution_ready=false`。没有真机标定与误差余量验收、控制器重插值复核或接触力控验证。采样净距为正不能证明连续避碰。旧版仅接受 `joint_names/points` 的执行脚本不能验证这些条件，禁止将快照改名或扁平化交给它。

标准 [ROS 导出器](../../../control/hardware/README.md) 现可识别整侧目录。以下是离线拒绝测试，不连接 ROS，当前来源应返回 2 且不生成包：

```bash
"$py" -m control.hardware export --plan "$run/inner" --out "${run}_export_inner" --step-s 0.01
```

只有独立授权、可由 `load_verified` 重载且通过最终控制器轨迹验证的标准计划才有资格生成受保护的 `trajectory.json`、`source_manifest.json` 和 `export_report.json`。当前六区算法的变角度、变离面分段不是该类输入，不能将 `planning_report.json` 文件存在视为放行。未验证任何真机操作。见[已审核设计](../../superpowers/specs/2026-12-18-mandibular-cycle-export-design.md)。

## 7. 回归检查

```bash
"$py" -m unittest tests.test_mandibular_cycle tests.test_outer_cycle tests.test_circle_trajectory \
  tests.test_planning_parameters tests.test_ros1_hardware tests.test_standalone_hardware \
  tests.test_moveit_hardware tests.test_plain_hardware tests.test_pipeline_parameters \
  tests.test_mandibular_screen tests.test_view tests.test_hardware_backend tests.test_keyboard_hardware \
  tests.test_pipeline_planning tests.test_contracts tests.test_perception_session -q
```

2026-12-18：270 项中 269 项通过、1 项跳过。默认六区的关节节点、时间、阶段与多项式系数和整合前一致。第 2 节的右后牙调参示例已完成内侧三区 MuJoCo 仿真和 JSON 回读；未改动其他五区基准。外侧 `geometry_only`（0.9 mm/s）、内侧 `self_collision` 分别完成诊断。旧版明文格式只用隔离的零运动合成数据验证打包和逐字段回读；真实牙模来源的受保护导出按预期拒绝。
