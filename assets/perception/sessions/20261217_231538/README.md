# 本批正式规划输入：2026-12-17 下颌，配套 2026-12-18 上颌

下颌和上颌是同一套手眼（标签 `1217`）下的配套采集，放在同一个 session。两次冻结的关节角不同，不能共用一个拍摄位姿。

| 颌 | 冻结时间（UTC） | 位姿记录 |
| --- | --- | --- |
| 下颌 | 2026-12-17 15:15:48 | 根目录 `robot_joint_observation.json`、`fk_report.json`、`transforms/` |
| 上颌 | 2026-12-18 12:04:37 | `maxillary_robot_joint_observation.json`、`maxillary_fk_report.json`、`maxillary/capture_pose/` |

根目录 `transforms/` 里的 `T_controller_base_wrist3_nominal_m` 只解释下颌那次冻结。上颌区域点已经乘过自己的拍摄位姿，直接读上颌 CSV。手眼 `T_wrist3_color_optical_m` 和相机内部外参两次相同。

本目录的下颌 Base 坐标替代 `assets/perception/sessions/20261130_162655/` 的下颌。旧批次保留供追溯，两批 Base 坐标不能混用。

规划读取本目录的 `planning_input_manifest.json`，不读取 `outputs/`。
流程说明见 [docs/integration/perception-workflow-and-principles.md](../../../../docs/integration/perception-workflow-and-principles.md)。

## 读取位置

```text
assets/perception/sessions/20261217_231538/
├── planning_input_manifest.json
├── robot_joint_observation.json          下颌冻结
├── fk_report.json                        下颌冻结
├── maxillary_robot_joint_observation.json
├── maxillary_fk_report.json
├── transforms/                           下颌拍摄位姿；手眼与相机外参两颌共用
├── mandibular/regions/<区域>/
└── maxillary/regions/<区域>/
    maxillary/capture_pose/               上颌自己的拍摄位姿
```

六区依次为 `outer_left`、`outer_front`、`outer_right`、`inner_right`、`inner_front`、`inner_left`。下颌 2711 点，上颌 1984 点。每区独立，无跨区连接。下颌每端裁 1 mm，上颌每端裁 0.25 mm。

固定标定在 `assets/calibration/ur7e_d405/20261217/`。

每区读取：

- `points_controller_base_nominal_m.csv`：控制器 Base 下的 N×3 位置，单位米，不要再乘变换矩阵。
- `region_controller_base_nominal.npz`：`points_m`、`normals`、`tangents`、`parameters_m`、`tooth_ids`、`T_controller_base_scan_m`。
- `perception_region.json`：`PreparedRegion` 接口。`world_from_scan` 的 world 是控制器 Base。
- `base_coordinates.json`：坐标、裁剪和来源指纹。

本批是标称运动学，没有工厂校准、工具 TCP、工具姿态、时间或逆解。配准没有独立测量验证。
