# 本批正式规划输入：2026-11-30 16:26:55

**本批为重新标定批次。** 机械臂、牙模位置及 D405 相机安装相对 2026-11-13 批次均已改变，因此口扫到相机的配准（`T_D_S`）、拍摄位姿正运动学（`T_B_E`）和手眼（`T_E_Co`，新标签 `30`）全部重算；仅 D405 设备内部外参沿用。本目录**替代** `assets/perception/sessions/20261113_220209/`，旧批次保留仅供追溯，两者 Base 坐标不可混用。

**运控/规划读取本目录，不读取 `outputs/`。**
文件格式、坐标链与接口边界说明：[docs/integration/2026-11-13-perception-handoff.md](../../../../docs/integration/2026-11-13-perception-handoff.md)；
重算流程：[docs/integration/perception-workflow-and-principles.md](../../../../docs/integration/perception-workflow-and-principles.md)。

## 读取位置

```text
assets/perception/sessions/20261130_162655/
├── planning_input_manifest.json      相对路径清单和文件指纹
├── robot_joint_observation.json      本批拍摄位姿对应的关节角记录
├── fk_report.json                    本批标称正运动学结果
├── transforms/                      共享手眼与拍摄位姿组合矩阵
├── mandibular/regions/<区域>/        下颌六区
└── maxillary/regions/<区域>/          上颌六区
```

六区依次为 `outer_left`、`outer_front`、`outer_right`、`inner_right`、`inner_front`、`inner_left`。
下颌共 2711 点，上颌共 1984 点。每区独立，无跨区连接。

每区读取：

- `points_controller_base_nominal_m.csv`：机器人控制器 Base 下的 N×3 位置，单位**米**，无需再乘变换矩阵。
- `region_controller_base_nominal.npz`：同一组位置 `points_m`、单位法向 `normals`、单位切向 `tangents`、曲线参数和牙齿标签。
- `perception_region.json`：现有 `PreparedRegion` 接口；其局部曲线仍在口扫坐标，`world_from_scan` 在本批定义为 controller_base。
- `base_coordinates.json`：坐标、状态、裁剪量、变换来源和指纹。

```python
from pathlib import Path
import numpy as np
from perception.regions import PreparedRegion

root = Path('assets/perception/sessions/20261130_162655')
region = root / 'mandibular/regions/outer_front'  # 上颌用 maxillary
points = np.loadtxt(region / 'points_controller_base_nominal_m.csv', delimiter=',')
with np.load(region / 'region_controller_base_nominal.npz', allow_pickle=False) as data:
    normals = data['normals'].copy()
    tangents = data['tangents'].copy()
prepared = PreparedRegion.load(region)  # 核对源文件、几何和产物指纹
```

固定标定记录在 `assets/calibration/ur7e_d405/20261130/`，清单使用相对路径引用。
本包依赖项目中 `assets/source_cad/`、`assets/perception/`、`assets/regional_paths/` 的匹配源资产，
应随仓库一起复制；单拷一个区域目录并不包含全部来源。

## 本批来源

- 原始帧：`outputs/perception/real/20261130_162559_527224/capture/`（北京时间 2026-11-30 16:26:55，D405 序列号 `335122273144`）。
- 下颌配准：`outputs/perception/real/20261130_162559_527224/`；上颌配准：同一帧重裁 ROI，`outputs/perception/real/20261130_163927_382738/`。
- 关节角（度，基座/肩/肘/腕1/腕2/腕3）：`[-72.78, -111.37, -101.82, -30.36, 134.63, -144.64]`，示教器手抄，拍后机械臂静止。
- 手眼：`handeye_30.yaml`，相机重新安装后用 easy_handeye 重标（与 `_25` 相同流程），数值按 `color_optical → wrist_3_link` 解释。相对 `_25`：平移变化 43.2 mm，旋转变化 1.22°。
- 转换与六区中间结果：`outputs/perception/recalibration_20261130/`。

## 数据状态

- 两颌来自同一原始 RGB-D 帧，共用拍摄位姿、手眼和设备外参；两颌的口扫配准矩阵各自独立。
- 使用 UR7e **标称**运动学；未包含该台机械臂的出厂修正，未加入工具 TCP 偏置。
- 人工配准 ICP 内点 RMSE：下颌 0.40 mm、上颌 0.39 mm（0.75 mm 门限）。该数值不是独立绝对精度。
- 手眼 `30` 的帧解释沿用 `_25` 的用户确认，原标定现场 TF 未独立核实；新手眼本身没有独立的精度验证。
- 上颌相机 ROI 仅覆盖前牙唇侧，绕牙弓轴的倾斜约束弱于下颌；同帧上下颌相对位姿与 11-13 批次相差约 10°（牙弓两端约 6 mm），经两批数据交叉 ICP 验证为牙模本身关系改变，而非配准错误。
- 上颌六区沿用候选源线；区域边界尚未批准。
- 位置和参考方向是后续规划输入，不是工具 TCP 的最终执行位姿或已定时轨迹。
- `robot_execution_allowed=false`。工具 TCP、姿态、偏置、碰撞、可达性、时间参数化和实机验收由下游处理。
