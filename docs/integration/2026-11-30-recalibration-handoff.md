# 感知模块交接说明：2026-11-30 重新标定批次

本文明确本批**输出了什么、放在哪、每个文件是什么、怎么读、哪些状态保留**。坐标链原理、配准原理和通用操作步骤见[真机感知：操作流程与计算原理](perception-workflow-and-principles.md)，本文不重复。

采集：2026-11-30 16:26:55（北京时间）。重标与发布：2026-11-30。交付对象：路径规划、运动控制同事。

**本批替代 `20261113_220209`。** 机械臂、牙模位置和 D405 相机安装相对 11-13 批次都已改变，旧批次的 Base 坐标不能再用于实机定位。旧目录保留仅供追溯，不要混用两批的任何矩阵或点坐标。

## 1. 什么变了，什么没变

坐标链 `T_B_S = T_B_E @ T_E_Co @ T_Co_D @ T_D_S`（定义见流程文档 §3.1）：

| 环节 | 含义 | 本批处置 |
| --- | --- | --- |
| `T_D_S` | 口扫 → 深度光学，人工同名点 + ICP | **重做**：新采集一帧，上下颌分别配准 |
| `T_E_Co` | 手眼，彩色光学 → wrist_3 | **重做**：相机重新安装，easy_handeye 重标，新标签 `30` |
| `T_B_E` | 拍摄位姿关节角 → UR7e 标称 FK | **重算**：新关节角 |
| `T_Co_D` | D405 内部深度/彩色外参 | 沿用：同一台相机（SN `335122273144`），未重新安装内部 |
| 区域源线 / 分割 / 口扫 | `assets/regional_paths/`、`assets/perception/tooth_segmentation/`、`assets/source_cad/teeth/` | 沿用：都在口扫局部坐标，与机械臂无关 |

## 2. 输出清单

### 2.1 正式规划输入（下游读这里）

```text
D:/teethclean-robot/assets/perception/sessions/20261130_162655/
├── README.md                          本包说明与读取示例
├── planning_input_manifest.json       机器可读清单：相对路径 + SHA-256；含 supersedes_session、handeye_label
├── robot_joint_observation.json       本批拍摄位姿的六关节角（度/弧度）、来源、时间对齐条件
├── fk_report.json                     标称正运动学结果与内部校验记录
├── regional_export_report.json        十二区点数、保留长度
├── transforms/                        两颌共享的固定/位姿矩阵（npy + txt，米）
│   ├── T_controller_base_wrist3_nominal_m      拍摄位姿：控制器 Base ← wrist_3
│   ├── T_base_link_wrist3_nominal_m            同上，ROS base_link 版
│   ├── T_wrist3_color_optical_m                手眼 30：wrist_3 ← 彩色光学
│   ├── T_color_optical_depth_optical_m         设备外参：彩色光学 ← 深度光学
│   ├── T_controller_base_depth_optical_nominal_m  组合：控制器 Base ← 深度光学
│   └── T_base_link_depth_optical_nominal_m     同上，ROS base_link 版
├── mandibular/                        下颌
│   ├── T_depth_optical_scan_m                      口扫 → 深度光学（本批配准）
│   ├── T_controller_base_scan_nominal_m            口扫 → 控制器 Base（原始数值链）
│   ├── T_controller_base_scan_nominal_rigid_m      同上，最近正交旋转；**六区使用此版本**
│   ├── T_base_link_scan_nominal_m                  ROS base_link 版，勿与 controller_base 混用
│   ├── regional_transform_normalization.json       rigid 化的修正量记录
│   ├── shared/region_mesh.npz                      下颌共享网格
│   └── regions/<区域>/                            六区，见 2.2
└── maxillary/                         上颌，结构同下颌
```

`planning_input_manifest.json` 是唯一入口：先读它，按 `jaws.<颌>.regions.<区>.files` 的路径和指纹找文件，不要按修改时间找。`calibration_sources` 指向 `assets/calibration/ur7e_d405/20261130/`。

### 2.2 每个区域目录里有什么

`mandibular/regions/<区名>/` 和 `maxillary/regions/<区名>/`，区名依次为 `outer_left`、`outer_front`、`outer_right`、`inner_right`、`inner_front`、`inner_left`。

| 文件 | 内容 | 单位 / 坐标系 | 下游是否需要 |
| --- | --- | --- | --- |
| `points_controller_base_nominal_m.csv` | N×3 位置点，按区域曲线方向排列 | 米，控制器 Base | **是**，主要输入 |
| `region_controller_base_nominal.npz` | `points_m`、`normals`、`tangents`、`parameters_m`、`tooth_ids`、`T_controller_base_scan_m` | 位置米；方向无量纲 | **是** |
| `perception_region.json` | 现有规划框架 `PreparedRegion` 入口，含口扫局部几何、来源指纹、`world_from_scan`（本批 world = controller_base） | — | 用 `PreparedRegion` 接口时 |
| `base_coordinates.json` | 坐标定义、裁剪量、变换来源与指纹、状态标记 | — | 审核用 |
| `continuous_gingival_line.npz` / `.json` | 曲线在口扫局部坐标的点和法向 | 米，**口扫坐标，不是 Base** | 仅 `PreparedRegion` 内部 |
| `continuous_gingival_line_world_m.csv` | 曲线点的 Base 坐标 | 米，controller_base | 与 CSV 等价 |
| `geometry.npz` / `geometry.json`、`tooth_lookup.npz`、`tooth_planes.json` | B 样条曲线、牙位归属、牙面支撑 | 口扫坐标 | 仅 `PreparedRegion` 内部 |

`region_controller_base_nominal.npz` 字段：

```text
points_m                    N×3，控制器 Base 下的位置
normals                     N×3，Base 下的表面参考单位法向
tangents                    N×3，Base 下沿当前区域方向的单位切向
parameters_m                N，曲线采样参数；不是时间，不要据此算进给速度
tooth_ids                   N，最近 CrossTooth 标签，用于姿态支持，不是已认证 FDI 牙位
T_controller_base_scan_m    4×4，口扫局部米制坐标 → 控制器 Base（即 _rigid 版）
```

`points_m` 已在 Base 中，**不要再乘 `T_controller_base_scan_m`**；只有下游接口明确要毫米时才 `points * 1000`。法向和切向是几何参考，不是工具姿态。

### 2.3 固定标定归档

```text
D:/teethclean-robot/assets/calibration/ur7e_d405/20261130/
├── README.md                 归档说明与帧解释
├── handeye_30.yaml           手眼原始 YAML，原样保留（eye_on_hand，parent wrist_3_link，child camera_color_frame）
├── handeye_inventory.json    标签 30 的来源、SHA-256、4×4 矩阵；与 _25 的对比
├── camera_extrinsics.json    D405 SDK 深度/彩色外参，与 20261113 归档相同
└── provenance.json           发布器写入的来源记录（selected_handeye_label=30）
```

`assets/calibration/ur7e_d405/20261113/`（含 `handeye_25.yaml`）描述**旧相机安装**，只供追溯。

### 2.4 本地实验产物（不是下游依赖）

```text
outputs/perception/real/20261130_162559_527224/       原始采集（capture/ 完整深度、点图、RGB）+ 下颌配准（registration/）
outputs/perception/real/20261130_163927_382738/       同一帧重裁上颌 ROI（capture/）+ 上颌配准（registration/）
outputs/perception/real/20261130_163626_887546/       上颌第一次尝试（选点数不一致，未配准），可删
outputs/perception/recalibration_20261130/
├── robot_joint_observation.json                      关节记录工作副本
├── fk/                                               FK 输出
├── calibration_20261130/                             发布前的手眼归档暂存
├── conversion/                                       两颌转换 + 六区完整输出（含逐牙预览等诊断文件）
├── conversion_mandibular_only_interim/               仅下颌的中间结果，已作废
└── superseded_old_handeye_25/                        用旧手眼 _25 算过一版的 session/归档/转换，已作废
```

## 3. 最小读取示例

从项目根目录运行，不需要机械臂或相机：

```python
from pathlib import Path
import numpy as np
from perception.regions import PreparedRegion

root = Path('assets/perception/sessions/20261130_162655')
region = root / 'mandibular/regions/outer_front'   # 上颌改成 maxillary

points = np.loadtxt(region / 'points_controller_base_nominal_m.csv', delimiter=',')
with np.load(region / 'region_controller_base_nominal.npz', allow_pickle=False) as data:
    normals = data['normals'].copy()
    tangents = data['tangents'].copy()
    T_base_scan = data['T_controller_base_scan_m'].copy()
assert points.ndim == 2 and points.shape[1] == 3
assert points.shape == normals.shape == tangents.shape

prepared = PreparedRegion.load(region)   # 核对源文件与产物指纹
s = prepared.reference.samples(0.00025)
points_scan = np.array([prepared.reference.evaluate(x) for x in s])
T = prepared.world_from_scan             # 本批 world = controller_base
points_base = points_scan @ T[:3, :3].T + T[:3, 3]
```

交付到另一台电脑时应复制项目源码及匹配的 `assets/`，保留相对目录结构；只拷单个 JSON/CSV 不含全部几何和标定来源。

## 4. 本批实际数值

矩阵约定 `p_A = R_A_B p_B + t_A_B`，平移单位米；NumPy N×3 行数组用 `P_A = P_B @ R.T + t`。显示精度 9 位，计算请读 `.npy`。

拍摄位姿 `T_B_E`（`transforms/T_controller_base_wrist3_nominal_m`）：

```text
[[ 0.632206018  -0.123615399   0.764875666   0.118294823]
 [-0.079337894  -0.992329919  -0.094798891  -0.595594563]
 [ 0.770727611  -0.000751196  -0.637164332   0.324529322]
 [ 0            0             0             1          ]]
```

关节角（度，基座/肩/肘/腕1/腕2/腕3）：`[-72.78, -111.37, -101.82, -30.36, 134.63, -144.64]`。示教器手抄两位小数，拍后机械臂静止，无硬件同步时间戳。

手眼 `30` `T_E_Co`（`transforms/T_wrist3_color_optical_m`）：

```text
[[ 0.010852236  -0.999940514   0.001094332   0.074174408]
 [ 0.999903123   0.010842278  -0.008728643  -0.008232775]
 [ 0.008716259   0.001188951   0.999961306   0.023641921]
 [ 0             0             0             1          ]]
```

相对 `_25`：平移变化 43.2 mm（Δ ≈ [+21.4, +0.7, −37.5] mm），旋转变化 1.22°。旋转基本不变说明帧约定未变，沿用 `color_optical` 解释；原标定现场 TF 仍未独立核实。

设备外参 `T_Co_D`（`transforms/T_color_optical_depth_optical_m`）：SDK 读取值，与采集元数据 `T_color_depth_m` 一致（校验通过）。

口扫到 Base（六区实际使用的 `_rigid` 版）：

```text
下颌 mandibular/T_controller_base_scan_nominal_rigid_m
[[-0.130779212   0.538940611  -0.832129687   0.307857475]
 [-0.987742322  -0.142975038   0.0626358    -0.56441032 ]
 [-0.085216797   0.83012117    0.551032614   0.147653776]
 [ 0             0             0             1          ]]

上颌 maxillary/T_controller_base_scan_nominal_rigid_m
[[-0.09184212    0.879069671  -0.467762268   0.307181902]
 [-0.995309778  -0.066704937   0.070063525  -0.57091982 ]
 [ 0.030388668   0.472003142   0.8810726     0.174216626]
 [ 0             0             0             1          ]]
```

两颌来自**同一帧、同一拍摄位姿**，共享 `T_B_E`、手眼和设备外参；`T_D_S` 各自独立。

## 5. 六区域点数

| 区域 | 下颌点数 | 上颌点数 | 端点裁剪（下/上） |
| --- | ---: | ---: | --- |
| `outer_left` | 416 | 323 | 1 / 0.25 mm |
| `outer_front` | 430 | 315 | 1 / 0.25 mm |
| `outer_right` | 479 | 486 | 1 / 0.25 mm |
| `inner_right` | 416 | 305 | 1 / 0.25 mm |
| `inner_front` | 553 | 279 | 1 / 0.25 mm |
| `inner_left` | 417 | 276 | 1 / 0.25 mm |
| 合计 | 2711 | 1984 | |

点数与 11-13 批次逐区相同：源线和裁剪没变，只有坐标系变了。六区相互独立，无跨区连接。

## 6. 本批做过的检查

| 检查 | 结果 |
| --- | --- |
| FK：URDF 链 vs 独立 DH 链、2π 环绕不变、旋转正交 | 通过 |
| 两颌采集身份：同 `acquisition_id`、同时间戳、相机 SN 与 SDK 外参一致 | 通过 |
| 配准输入指纹：口扫、相机点云、`T_D_S` 与配准报告一致 | 通过 |
| 坐标链逐级变换 = 组合矩阵；逆变换还原口扫点 | 1e-12 m 内 |
| 12 区 `PreparedRegion` 保存/加载；发布后 61 个文件指纹 | 通过 |
| 六区在口扫局部坐标的几何 vs 11-13 批次 | 最大差 3.9e-13 mm |
| 人工配准 ICP 内点 RMSE（0.75 mm 门限） | 下颌 0.40 mm / 上颌 0.39 mm；fitness 0.43 / 0.54 |
| 上下颌相对位姿 vs 11-13 批次 | 差约 10°（牙弓两端 ≈6 mm）；两批数据交叉 ICP 各自收敛回自身结果（0.95° / 0.63°），判定为牙模关系真实改变 |

## 7. 保留的状态与限制

- 标称运动学，未加该台机械臂出厂修正；关节角手抄、以机械臂静止为对齐条件。
- 手眼 `30` 的帧解释沿用 `_25` 的用户确认，没有独立精度验证。
- 上颌相机 ROI 只覆盖前牙唇侧，绕牙弓轴的倾斜约束弱于下颌；上颌远端（磨牙区）的 Base 坐标不确定度大于 ICP RMSE 所示。需要高置信度时应在能看到腭侧/咬合面的位姿补拍。
- 下颌 7 个相机同名点近似共线，初值旋转约束弱，由 ICP 补足；结果已交叉验证。
- 上颌六区沿用候选源线；上下颌 `region_boundaries_approved=false`。
- 所有交付 `robot_execution_allowed=false`。
- `tests/test_handeye_frames.py`、`tests/test_perception_session_assets.py` 仍指向旧 session `20261113_220209`，未改为新批次。

## 8. 复现命令

```powershell
cd D:\teethclean-robot
$py = 'D:\python\python.exe'
$W  = 'outputs/perception/recalibration_20261130'

& $py -m perception.coordinate_conversion.ur7e_fk `
  --joint-observation $W/robot_joint_observation.json --out <新FK目录>

& $py -m perception.coordinate_conversion.convert_points `
  --mandibular-run outputs/perception/real/20261130_162559_527224 `
  --maxillary-run  outputs/perception/real/20261130_163927_382738 `
  --fk-report <新FK目录/fk_report.json> `
  --handeye-inventory assets/calibration/ur7e_d405/20261130/handeye_inventory.json `
  --handeye-label 30 --handeye-frame color_optical `
  --camera-extrinsics assets/calibration/ur7e_d405/20261130/camera_extrinsics.json `
  --out <新转换目录>

& $py -m perception.regions --jaw mandibular --trim-mm 1 `
  --world-from-scan <新转换目录>/mandibular/T_controller_base_scan_nominal_rigid_m.npy `
  --out <新转换目录>/mandibular/regions
& $py -m perception.regions --jaw maxillary --trim-mm 0.25 `
  --world-from-scan <新转换目录>/maxillary/T_controller_base_scan_nominal_rigid_m.npy `
  --out <新转换目录>/maxillary/regions
& $py -m perception.coordinate_conversion.export_regions --conversion-dir <新转换目录>
& $py -m perception.coordinate_conversion.publish_session `
  --conversion-dir <新转换目录> --out <新session目录> --calibration-out <新标定目录>
```

`_rigid` 矩阵由对 `T_controller_base_scan_nominal_m` 的旋转块做 SVD 最近正交投影得到，平移不变，修正量约 1.7e-8，记录在 `regional_transform_normalization.json`。`planning_input_manifest.json` 没有生成脚本，按本批清单结构手工构建。

## 9. 下游责任

与 11-13 交接说明 §6 相同：核对基座定义 → 工具 TCP 标定 → 由法向/切向生成完整姿态 → 逆解、限位、碰撞、进出场与跨区转移 → 速度/加速度/时间参数化 → 实机或独立参考验证后再决定执行。感知交付不包含控制器通信、力控或运动执行。
