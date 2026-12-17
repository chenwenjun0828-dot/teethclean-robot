# 离线基座坐标转换与 Optical Session 组装

本目录实现从真实 D405 双颌配准、UR7e 拍摄时刻关节角与手眼标定到标准 `color_optical` session 的完整离线转换，无需 ROS 或 MuJoCo。

默认采用 `--handeye-frame color_optical`：
`T_controller_base_scan = T_controller_base_wrist3 @ T_wrist3_color_optical @ T_color_optical_depth_optical @ T_depth_optical_scan`

## 模块说明

1. `ur7e_fk.py`：UR7e 标称 URDF 正运动学（并用独立标准 DH 与 $2\pi$ 周期交叉校验），显式区分控制器 `controller_base` 与 ROS `base_link`（绕 Z 轴差 180°）。
2. `handeye_frames.py`：显式选择 `color_optical` 或历史 `declared` 手眼帧解释，不修改原始手眼标定文件。
3. `convert_points.py`：校验双颌来自同一采集（`acquisition_id` 与时间戳）、同一相机及一致的 SDK 外参，组合基座变换并执行有界 SVD 刚体正交化（写出 `T_controller_base_scan_nominal_rigid_m.npy` 与 `regional_transform_normalization.json`）。
4. `export_regions.py`：将六区 `PreparedRegion` 导出为显式 `controller_base` 米制 CSV/NPZ 与元数据。
5. `session_builder.py`：自动调用 `perception.regions.prepare_regions`（默认下颌裁剪 1.0 mm、上颌 0.25 mm）、生成共享颌网格与 `planning_input_manifest.json`，并通过 `perception.sessions` 全量自检。

所有输出矩阵平移与 Base 位置均使用米（m），保留 `robot_execution_allowed=false` 与标称运动学限制。
