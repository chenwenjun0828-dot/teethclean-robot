# 本批正式规划输入：2026-12-17 23:15:38

本批只发布下颌。拍摄位姿、手眼（标签 `1217`）和口扫到相机的配准都是 2026-12-17 这次采集。D405 内部外参沿用同一台相机 `335122273144` 的既有 SDK 读数。

本目录替代 `assets/perception/sessions/20261130_162655/` 里的下颌 Base 坐标。旧批次保留供追溯。两批 Base 坐标不能混用；本批没有上颌。

规划读取本目录的 `planning_input_manifest.json`，不读取 `outputs/`。
流程说明见 [docs/integration/perception-workflow-and-principles.md](../../../../docs/integration/perception-workflow-and-principles.md)。

## 读取位置

```text
assets/perception/sessions/20261217_231538/
├── planning_input_manifest.json
├── robot_joint_observation.json
├── fk_report.json
├── transforms/
└── mandibular/regions/<区域>/
```

六区依次为 `outer_left`、`outer_front`、`outer_right`、`inner_right`、`inner_front`、`inner_left`。下颌共 2711 点。每区独立，无跨区连接。

固定标定在 `assets/calibration/ur7e_d405/20261217/`。

每区读取：

- `points_controller_base_nominal_m.csv`：控制器 Base 下的 N×3 位置，单位米，不要再乘变换矩阵。
- `region_controller_base_nominal.npz`：`points_m`、`normals`、`tangents`、`parameters_m`、`tooth_ids`、`T_controller_base_scan_m`。
- `perception_region.json`：`PreparedRegion` 接口。`world_from_scan` 的 world 是控制器 Base。
- `base_coordinates.json`：坐标、裁剪和来源指纹。

本批是标称运动学，没有工厂校准、工具 TCP、工具姿态、时间或逆解。配准没有独立测量验证。
