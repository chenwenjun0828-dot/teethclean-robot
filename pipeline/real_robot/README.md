# 下颌八路径：MuJoCo 离线仿真

使用批次 `20261217_231538`，法兰坐标系 TCP 位置为 `[-7.53, -0.94, 229.35]` mm，旋转沿用工具模型。检查机器人自碰撞和实测下颌，未检查上颌。不会连接硬件，不能把结果当作真机指令。

## 查看已有轨迹

在有图形桌面的终端中运行。若 `inputs.json` 不存在，请先执行下节规划。

```bash
cd /home/wqy/ros1/teethclean-robot
source .venv/bin/activate
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
P=outputs/mandibular_1217_local
python -m pipeline.real_robot.mandibular_replay --plans "$P" --view outer_front
```

把 `outer_front` 换成下表任一名称。整侧依次播放三个区域，每段结束时窗口关闭并自动打开下一段；手动提前关闭会中断回放。双击牙模可将视角中心移到牙模，滚轮缩放，左键拖动旋转。每次回放独立写入 `$P/views/`，具体目录打印在终端。

| 整侧 | 按实际顺序列出的独立往返 |
| --- | --- |
| `inner` | `inner_right`、`inner_front`、`inner_left` |
| `outer` | `outer_left`、`outer_front`、`outer_right` |

## 单窗口快速预览

```bash
python -m planning.visualization.inner_preview --root "$P" --diagnostic inner --speed 5 --distance 1.2
```

`inner` 可换为上表任一名称。只读播放规划关节轨迹，不运行位置控制。与旧 `--segments` 一样隐藏牙椅，保留地面、扫掠轨迹线和 TCP 标记；未测上颌不显示。空格暂停或继续，R 重播，N/P 逐点；牙模近景可用 `--distance 0.18`。

## 八份离线关节 JSON

在项目根目录运行，`--out` 指定一个不存在的新目录：

```bash
.venv/bin/python -m pipeline.real_robot.mandibular_json \
  --plans outputs/mandibular_1217_local \
  --out outputs/mandibular_1217_offline_unverified
```

`inner/trajectory.json`、`outer/trajectory.json` 使用整侧分段并去重交接点；`regions/<区域>/trajectory.json` 使用各自独立往返。`joint_names` 指定六轴顺序，`points` 每点包含 `positions` (rad)、`velocities` (rad/s)、`accelerations` (rad/s²)、`time_from_start` (s)。

直接采样已保存的规划曲线，不重新规划、不使用限速诊断额外插入的点，也不读取 TCP 预览或控制跟踪日志。文件沿用 `offline_unverified` 格式，没有真机授权字段；仅供单颌离线分析，不能据此认定实机可执行。

## 重新规划与批量验证

在项目根目录激活上面的环境后运行。输出目录必须不存在；如需保留既有轨迹可视化，请使用新的参数文件和区域表，回放会核验原始文件指纹。

```bash
P=outputs/mandibular_$(date +%Y%m%d_%H%M%S)
python -m pipeline.real_robot.mandibular --params config/mandibular_1217.json --out "$P" --workers 6
python -m pipeline.real_robot.mandibular_replay --plans "$P" --out "$P/replay" --workers 6
python -m control.hardware.diagnostic_rates --plans "$P" --out "$P/rates"
```

- `config/mandibular_1217.json`：批次、TCP、区域表路径、沿面与转移速度（mm/s）。
- `config/mandibular_regions.json`：各区局部牙面 `pose_angles_deg`（倾角、方位角、翻转角，度）与基准 `standoff_mm`（毫米）。规划允许局部退让，不保证任意参数可行。此入口固定检查自碰撞和下颌，不提供关闭开关。
- `$P/regions/<区域>/`：`report.json`、独立往返 `independent.diagnostic.npz`、整侧分段 `cycle.diagnostic.npz`。整侧交接与独立进退场不同。
- `$P/replay/summary.json`：八条仿真状态、跟踪误差与最小净距。`$P/replay/<名称>/<名称>.simulation_only.json` 是世界坐标系 TCP 预览（秒、毫米、四元数 xyzw），不是关节执行文件。
- `$P/rates/rate_report.json`：双解析及关节限值离线检查，不代表实机授权或完整双颌避碰。
