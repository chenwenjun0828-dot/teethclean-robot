# UR7e / D405 标定记录

这是一份有日期的固定标定归档，不是所有拍摄姿态通用的相机到基座矩阵。

- `handeye_30.yaml`：D405 在腕上重新安装后重标的手眼记录，原始声明为 `wrist_3_link` ← `camera_color_frame`，easy_handeye 流程与 20261113 归档相同，原样保留。
- `handeye_inventory.json`：标签 `30` 的来源、矩阵，以及与 20261113 归档中标签 `25` 的对比（平移差 43.2 mm、旋转差 1.22°；是安装变化量，不是精度）。
- `camera_extrinsics.json`：D405 序列号 `335122273144` 的深度/彩色 SDK 内部外参，与 20261113 归档相同。
- `provenance.json`：本批 session 发布时写入的来源说明。

矩阵平移单位米。手眼相机安装发生变化后需重新标定；本归档不包含工具 TCP 标定。
相机到基座的关系还需要对应拍摄时的末端位姿，保存在 `assets/perception/sessions/20261130_162655/` 中。

当前 session 按沿用 `_25` 的确认使用 `color_optical` 解释：同一组手眼数值直接作为彩色光学帧到末端的矩阵，不额外加入 ROS 轴转换。有效记录在 session 的 `planning_input_manifest.json` 的 `handeye_frame_interpretation` 字段。原始 YAML、inventory、SDK 数值均未改写；原标定现场 TF 尚未独立核实。
