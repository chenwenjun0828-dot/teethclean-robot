# 真机全流程融合：D405 感知、配准、坐标链与四档规划打包一体化

- 状态：已批准实施（选项 A，保持现有安全门禁不变）
- 日期：2026-12-17
- 问题与目标：
  - **当前行为**：当前 `cwj` 分支的 [pipeline/real_robot](../../../pipeline/real_robot/README.md) 仅接收**已经发布的 optical session 目录**（如 `assets/perception/sessions/20261130_162655`），完成四档（0、1、2、3 mm）独立规划、五次样条导出、MoveIt / `ur_rtde` 双执行器打包及离线 `inspect`。真实相机采集、ROI 裁剪、人工选点+多尺度 ICP 配准、UR7e 标称正运动学、手眼坐标链组合及六区 session 导出均位于 `origin/wyh-multimodal` 分支（说明见 `origin/wyh-multimodal:docs/integration/perception-workflow-and-principles.md`），当前 `cwj` 分支在 2026-12-02 退役独立 D405 工具后已不含这些模块。
  - **问题证据**：
    1. 现场每次重新拍摄牙模后，无法在当前 `cwj` 分支内完成 D405 采集、上下颌配准与 Base 坐标转换，需要跨分支人工执行 `perception.real`、`ur7e_fk`、`convert_points`、`perception.regions`、`export_regions`、`publish_session` 等多条分散命令。
    2. 实查 `origin/wyh-multimodal` 源码及 `2026-11-30-recalibration-handoff.md`，原感知链路还存在两处手工断档：① `T_controller_base_scan_nominal_m` 的 SVD 刚体正交化（`_rigid` 矩阵与 `regional_transform_normalization.json`）未在 `convert_points.py` 中自动生成；② `planning_input_manifest.json` 没有自动化生成脚本，过去需按清单结构手工拼装后再交由 `publish_session.py` 发布。
    3. 下游 `planning/session.py` 与 `pipeline/real_robot/sources.py` 在建场避碰时强制加载**下颌与上颌双颌**变换链（对颌为必需碰撞体），同时要求两颌来自同一次采集与同一拍摄关节姿态。
  - **预期结果**：
    1. 保持现有 `python -m pipeline.real_robot <session目录>` 行为与契约 100% 向后兼容。
    2. 按 `origin/wyh-multimodal` 的手眼光学链原理（`T_B_S = T_B_E @ T_E_Co @ T_Co_D @ T_D_S`）将真实 D405 采集、双颌人工+三尺度 ICP 配准、UR7e 标称 FK、坐标链组合、刚体正交化、双颌六区导出与 `planning_input_manifest.json` 自动化组装融入本仓库 `perception/` 模块，并在 `pipeline/real_robot/` 中串联为一体化的真机全流程。
    3. 支持从 **D405 现场采集**、**已有原始采集复裁**、**已有双颌配准目录**、**已有发布 session** 四种起点平滑切入，支持 `--perception-only`（仅产出经校验的 session 供选角与复核），全程保留完整 SHA256 来源指纹与安全门禁，不绕过任何既有执行限制。

## 范围

- **涉及模块/文件**：
  - `perception/acquisition/`（新增，适配 `cwj` 现有 `perception/infrastructure/`，不引入旧 `global_camera.py` / `frames.py`）：
    - `__init__.py`、`realsense.py`（D405 枚举、`RealSenseCamera` 原生深度点云与纹理映射，延迟导入 `pyrealsense2`）
    - `capture.py`（`RGBDFrame`、`depth_roi_mask`、`save_real_capture`、`recrop_saved_capture`、交互预览/冻结/ROI 采集辅助）
    - `camera_extrinsics.py`（按需读取 D405 出厂深度到彩色光学外参并保存报告）
  - `perception/registration/`（增量扩展，复用现有 `algorithms.py`、`registration_math.py`、`registration_workflow.py`、`landmark_selection.py`）：
    - `manual_real.py`（真实点云预处理、三尺度 Tukey Point-to-Plane ICP `refine_manual`、人工选点配准与米制 `transforms/T_camera_scan_m.npy` 导出）
    - `legacy_landmark_picker.py`、`landmark_reference.py`（顺序兼容选点器、编号参考图独立窗口与 camera-only 检查点续选）
    - `view_overlay.py`（上下颌注册点云与全头彩色相机点云叠加核查）
  - `perception/coordinate_conversion/`（新增）：
    - `__init__.py`、`README.md`
    - `ur7e_fk.py`（UR7e 标称 URDF FK + 独立标准 DH 交叉校验，区分 `controller_base` 与 ROS `base_link`）
    - `handeye_frames.py`（显式 `color_optical` 解释与矩阵校验，保持原始手眼标定不篡改）
    - `convert_points.py`（校验双颌同采集/同设备/同外参，组合 `T_controller_base_scan_nominal_m` 并自动执行 SVD 刚体正交化写出 `T_controller_base_scan_nominal_rigid_m.npy` 与 `regional_transform_normalization.json`）
    - `export_regions.py`（结合 `perception.regions.prepare_regions` 导出六区 `points_controller_base_nominal_m.csv`、`region_controller_base_nominal.npz`、`base_coordinates.json`）
    - `session_builder.py`（自动化组装完整 compact `color_optical` session：自动生成 `planning_input_manifest.json`、共享颌网格 `<jaw>/shared/region_mesh.npz`、复制/关联标定与关节观测、并用 `perception.sessions` 全量自检）
  - `config/real_robot_perception.json`（新增）：集中管理 D405 流配置、深度范围、统计滤波参数、选点器默认（`legacy`）、标定归档路径（默认 `assets/calibration/ur7e_d405/20261130/`）、`handeye_label="30"`、`handeye_frame="color_optical"`、口扫路径与下颌/上颌端点裁剪（`1.0 / 0.25 mm`）。
  - `pipeline/real_robot/`（扩展编排，保持原有接口与 `config/real_robot.json` 严格契约不变）：
    - `perception_stage.py`（新增）：编排拍摄关节角获取、D405 冻结/ROI 与双颌配准、FK、坐标链转换及 `session_builder` 组装，产出可供 `workflow.run_batch` 消费的标准 session 目录及感知报告。
    - `workflow.py`、`__main__.py`、`__init__.py`、`README.md`（扩展）：支持从采集/已有采集/已有配准/已有 session 任一起点运行全流程；新增 `--perception-only` 与可选 `--publish-session`；同步更新流程说明。
  - 测试与文档：
    - `tests/test_real_perception_conversion.py`（新增）：覆盖 `ur7e_fk`、`handeye_frames`、`convert_points`、SVD 刚体正交化、`export_regions`、`session_builder` 输出经 `perception.sessions` 全量加载校验、Mock D405 采集/重裁与 `manual_real` 离线配准。
    - `tests/test_real_robot_pipeline.py`（扩展）：覆盖全流程编排（从 Mock 采集/已有采集/已有配准到 session 构建再到四档规划打包）、`--perception-only`、缺失关节角/双颌不同帧/非法配置拒绝，以及既有 12 项测试零回归。
    - 更新 `docs/PROJECT_STRUCTURE.md`、`perception/README.md`、`config/README.md`。
- **本次不涉及的内容**：
  - **不恢复** 2026-12-02 已退役的固定外置相机标定（`perception/calibration/eye_to_hand.py` 及 `T_base_camera_m` / `base_calibration` 固定外置相机旧配置继续保持拒绝）。
  - **不修改** `planning/` 算法、碰撞/动力学检查逻辑、`control/hardware/` 轨迹契约与执行器、`assets/` 已有正式标定和历史 session（如 `20261130_162655`）。
  - **不修改或绕过** 现有真机放行门禁（`simulation_only`、`robot_execution_allowed`、`camera_frame_status == 'live_tf_verified'` 保持原样）。
  - **不引入** 新的强依赖到 `requirements.txt`（本机 `.venv` 已含 `pyrealsense2`、`cv2`、`open3d`、`scipy`；可选的 `--robot-ip` 只读关节采集延迟导入 `rtde_receive`，未安装或未传入时不加载）。
  - **不实现** 恒力控制，不驱动真实机器人运动。

## 设计

### 1. 真机端到端全流程总览

```text
[阶段 0：感知与配准（perception/，可选起点）]
  起点 A：D405 实时采集 (--source camera)
    实时预览 → S/Space 冻结同一帧 (+ 同步获取/记录该静止姿态的 UR7e 6 轴关节角)
    → 框选下颌 ROI → 6+ 同名点 → 刚体初配准 + 三尺度 Point-to-Plane ICP → 下颌 T_D_S
    → 复用同一冻结帧 (同 acquisition_id) 框选上颌 ROI → 6+ 同名点 → 三尺度 ICP → 上颌 T_D_S
    → (可选 --view 叠加核查双颌与彩色点云)
  起点 B：已有原始采集 (--source capture --capture <capture_dir>)
    不插相机，对已保存原生 RGB-D 帧分别选下颌/上颌 ROI + 同名点 + 三尺度 ICP
  起点 C：已有双颌配准目录 (--mandibular-run <dir> --maxillary-run <dir>)
    跳过采集与选点，直接校验并读取双颌配准产物
           │
           ▼
[阶段 0.5：正运动学、坐标链与 Optical Session 自动组装（perception/coordinate_conversion/）]
  1. UR7e 标称 FK（ur7e_fk）：关节角(deg/rad) → T_controller_base_wrist3_nominal_m (+ DH 交叉校验)
  2. 坐标链组合（convert_points）：
       T_B_S = T_B_E @ T_E_Co @ T_Co_D @ T_D_S   （color_optical，全部平移单位 m）
     强制校验：双颌同 acquisition_id / host_received_at_utc、相机序列号及 SDK 外参一致、分步=组合(1e-12 m)
  3. SVD 刚体正交化：保留平移不变，投影旋转块为严格 SO(3)，写出 T_controller_base_scan_nominal_rigid_m.npy
     与 regional_transform_normalization.json（不放宽刚体校验，不掩盖大旋转误差：超过阈值直接拒绝）
  4. 双颌六区准备与导出（perception.regions + export_regions）：
       mandibular (trim_mm=1.0) & maxillary (trim_mm=0.25)
     → 共享颌网格 <jaw>/shared/region_mesh.npz + 每区 points_controller_base_nominal_m.csv /
       region_controller_base_nominal.npz / base_coordinates.json
  5. 自动生成 planning_input_manifest.json（相对路径 + 全量 SHA256），并用 perception.sessions 自检通过
           │  (保存到 <run>/session/；若 --perception-only 则在此结束并打印 session 路径)
           ▼
[阶段 1～3：现有 pipeline.real_robot 离线规划、导出与双执行器打包（起点 D 直接从已有 session 切入）]
  1. sources.py 校验 session 清单 SHA256、拍摄关节、双颌链、目标区 PreparedRegion 及 config/real_robot.json
  2. workflow.py 对 0、1、2、3 mm 独立执行 planning（full + strict 或显式 --offline-self-collision）与 ros_export
  3. delivery.py 复核四档指纹与审计 → 打包 MoveIt + ur_rtde 双执行器 → 隔离 inspect → 原子发布
           ▼
[阶段 4：真机工作站执行（不变）]
  inspect（离线验文件）→ check（只读验机器人）→ execute（状态机保护下执行与停机确认）
```

### 2. 模块职责与数据/单位契约

严格保持 `perception -> planning -> control` 单向依赖与 `pipeline` 仅编排的原则：

| 模块 | 新增/扩展职责 | 输入 | 输出 | 单位与坐标系 |
| --- | --- | --- | --- | --- |
| `perception/acquisition/` | D405 连接、预览/冻结/ROI、原始帧保存与离线重裁、SDK 外参读取 | D405 相机或已有 `capture/`、`real_robot_perception.json` | `capture/`（`rgb.png`、`depth_raw.npy`、`points_camera_mm.npy`、`point_colors.npy`、`camera_mm.ply`、`capture_metadata.json`） | 深度原始 `uint16` + `depth_scale_m`(m)；点云 `mm`，`camera_cv` / `depth_optical`（右、下、前） |
| `perception/registration/` | 真实云人工选点（`legacy`/`paired`）、三尺度 Tukey ICP `(1/3, 0.5/1.5, 0.25/0.75)` mm、双颌叠加查看 | 相机点云 `mm`、口扫 `.ply`（`mm`）、可选历史 `landmarks.json` | `registration/`、`transforms/T_camera_scan_m.npy`、`run_report.json` | 配准内部 `mm`（`oral_scan -> camera_cv`）；`transforms/T_camera_scan_m.npy` 平移 `m` |
| `perception/coordinate_conversion/` | UR7e 标称 FK、手眼 `color_optical` 组合、SVD 刚体投影、六区准备与 Base 导出、optical session 清单生成与自检 | 双颌配准运行目录、6 轴关节观测、手眼清单与标签、相机外参 | 完整 `session/`（与 `20261130_162655` 布局与契约完全一致，直接通过 `perception.sessions` 加载） | 全部矩阵与 Base 坐标平移 `m`；关节角观测同时保留 `deg`/`rad` 并与 `fk_report.json` 一致（`atol=1e-10`）；ROS `base_link` 与 `controller_base` 显式区分 `Rz(pi)` |
| `pipeline/real_robot/` | 统一 CLI 与端到端编排，管理单次运行目录 `outputs/real_robot/<run_id>/` 与 `pipeline_report.json` | Session 目录或感知输入参数 + `config/real_robot.json` + `config/real_robot_perception.json` | `<run>/perception/`、`<run>/session/`、`<run>/planning/`、`<run>/ros_export/`、`<run>/robot_package/` 或 `<run>/offline_unverified/` | 不做几何计算，仅传递与校验产物指纹 |

### 3. 拍摄时刻机器人关节角的三种显式获取方式

按 `perception-workflow-and-principles.md` 要求，关节角必须与冻结帧静止姿态对应，且顺序严格为 `UR_JOINTS`（`shoulder_pan_joint` 至 `wrist_3_joint`）。支持以下三种互斥来源（不猜单位、不复用旧批次角度）：

1. **`--joint-observation <path>`**：直接读取已有 `robot_joint_observation.json`（校验 6 轴有限值与关节名顺序）。
2. **`--joint-positions-deg j1 j2 j3 j4 j5 j6`**（或现场 `--source camera` 冻结帧后在终端提示输入示教器 6 个度制角度）：记录 `source="cli_or_operator_deg"`，同时保存精确转换后的 `joint_positions_rad` 并写入 `robot_joint_observation.json`。
3. **`--robot-ip <ip>`（可选只读读取）**：仅当本机安装了 `rtde_receive` 且用户显式传入 `--robot-ip` 时，在冻结帧瞬间仅实例化 `rtde_receive.RTDEReceiveInterface(ip)`（**严禁实例化 `RTDEControlInterface`**），确认连接有效、机器人静止（`max(|dq|) <= 0.01 rad/s`）后读取 `getActualQ()`，同步记录采集时间戳与机器人/安全模式，并换算写入 `joint_positions_deg` / `joint_positions_rad`。未安装 `ur_rtde` 时显式报错提示改用前两种方式。

### 4. CLI 入口与向后兼容设计

保留原有位置参数用法不变，同时新增显式感知参数：

```powershell
# 模式 1（完全兼容现有用法）：从已有发布 session 直接规划四档并打包
.\.venv\Scripts\python.exe -m pipeline.real_robot "assets/perception/sessions/20261130_162655" [--offline-self-collision]

# 模式 2：现场 D405 采集 + 双颌配准 + 坐标链 + session 组装 + 四档规划打包
.\.venv\Scripts\python.exe -m pipeline.real_robot --source camera `
  --joint-positions-deg -72.78 -111.37 -101.82 -30.36 134.63 -144.64 `
  [--picker legacy] [--view] [--perception-only] [--offline-self-collision]
# （或用 --robot-ip 192.168.1.102 在冻结帧时只读获取关节角，或省略角度参数由终端在冻结帧后交互输入）

# 模式 3：从已保存的 D405 原始采集目录重新框选上下颌 ROI + 配准 + 全流程
.\.venv\Scripts\python.exe -m pipeline.real_robot --source capture `
  --capture "<原capture目录>" --joint-observation "<robot_joint_observation.json>" `
  [--picker legacy] [--view] [--perception-only] [--offline-self-collision]

# 模式 4：从已完成双颌配准的目录直接执行坐标转换 + session 组装 + 四档规划打包（无 GUI）
.\.venv\Scripts\python.exe -m pipeline.real_robot --source registrations `
  --mandibular-run "<下颌配准运行目录>" --maxillary-run "<上颌配准运行目录>" `
  --joint-observation "<robot_joint_observation.json>" `
  [--perception-only] [--offline-self-collision]
```

额外显式控制选项：
- `--perception-config <path>`：默认 `config/real_robot_perception.json`（覆盖相机、标定目录、手眼标签、裁剪量等）。
- `--perception-only`：完成采集/配准/坐标链/session 组装与 `perception.sessions` 自检后停止，方便先用 `planning.visualization.pose_angles --perception-session <run>/session` 检查位姿与选角，再以模式 1 规划。
- `--publish-session <new_dir>`：可选将通过校验的 session 额外发布一份到指定新目录（目录必须不存在，绝不覆盖已有资产），同时重写清单中指向标定目录的相对路径。
- `--landmarks-mandibular <path>` / `--landmarks-maxillary <path>`：复用匹配哈希的已选同名点，支持离线无窗口复现与自动化回归。
- 参数互斥校验：位置参数 `session` 与 `--source` 互斥；`--source` 缺省时必须提供 `session`。

### 5. SVD 刚体正交化与自动化 Session 清单组装

针对 `wyh-multimodal` 中的两处手工断档：
1. **有界 SVD 刚体正交化**：在 `convert_points.py` 中对每颌 `T_controller_base_scan_nominal_m` 的旋转块 $R$ 计算最近正交矩阵 $R_{\text{rigid}} = U V^T$（保证 $\det(R_{\text{rigid}})=+1$），平移向量保持绝对不变。强制检查正交修正量 $\|R_{\text{rigid}} - R\|_F$ 与 $\|R^T R - I\|_\infty$：仅允许极小浮点误差（如 $\le 10^{-5}$），若超出阈值直接报错拒绝（绝不用正交化掩盖非刚体或损坏矩阵）。同步写出 `T_controller_base_scan_nominal_rigid_m.npy/.txt` 和 `regional_transform_normalization.json`。
2. **自动化 `planning_input_manifest.json` 组装（`session_builder.py`）**：
   - 使用当前 `cwj` 的 `perception.regions.prepare_regions` 分别为 `mandibular`（`trim_mm=1.0`）与 `maxillary`（`trim_mm=0.25`）生成六区（已实测 `cwj` 上两颌在该裁剪值下均通过，保留长度与 `20261130_162655` 一致）。
   - 将颌共享网格置于 `<session>/<jaw>/shared/region_mesh.npz`，更新各区 `perception_region.json` 的 `artifact_paths` 为 `../../shared/region_mesh.npz`（与 `20261130_162655` 布局完全一致），调用 `export_regions` 写出 `points_controller_base_nominal_m.csv`、`region_controller_base_nominal.npz`、`base_coordinates.json`。
   - 标定文件（`handeye_<label>.yaml`、`handeye_inventory.json`、`camera_extrinsics.json`）通过 `os.path.relpath` 引用（或复制到 `<session>/calibration/` 以保证运行目录完全自包含——拟默认在运行目录 `<run>/session/calibration/` 保存只读快照并记录原始路径和 SHA256，防止外部归档变动破坏历史运行可追溯性；若使用 `--publish-session` 发布到 `assets/perception/sessions/` 则指向仓库 `assets/calibration/...` 归档）。
   - 写出 `planning_input_manifest.json` 后，立即调用 `perception.sessions.load_session_robot_observation`、双颌 `load_session_scan_transform_chain` 与全部 12 个区域的 `load_session_region` 完成闭环自检；任一项失败立即中止，不进入规划阶段。

### 6. 单次运行目录布局

```text
outputs/real_robot/<标签>_<运行时间>_<唯一编号>/
├── perception/                              仅当通过 --source 运行感知阶段时生成
│   ├── capture/                             原始冻结帧（含 raw depth/points/colors 与 SHA256）
│   ├── mandibular_registration/             下颌 ROI 重裁、同名点、三尺度 ICP、叠加图与 T_camera_scan_m
│   ├── maxillary_registration/              上颌 ROI 重裁（同帧）、同名点、三尺度 ICP、叠加图与 T_camera_scan_m
│   ├── fk/                                  UR7e 标称 FK 报告与矩阵
│   └── conversion/                          整颌 Base 转换报告、矩阵与整颌诊断点云
├── session/                                 自动组装并通过 perception.sessions 自检的 optical session
│   ├── planning_input_manifest.json
│   ├── robot_joint_observation.json
│   ├── fk_report.json
│   ├── calibration/                         本次使用的手眼与相机外参快照（供运行目录自包含追溯）
│   ├── transforms/
│   ├── mandibular/                          含 shared/region_mesh.npz 与六区
│   └── maxillary/                           含 shared/region_mesh.npz 与六区
├── planning/standoff_<0..3>mm/              各档独立规划与动力学验证（--perception-only 时跳过）
├── ros_export/standoff_<0..3>mm/            各档 10 ms 五次样条导出与插值审计
├── robot_package/ 或 offline_unverified/    全部核验通过后原子发布的双执行器交付包
└── pipeline_report.json                     含 perception、session、trajectories、blockers 全链路状态
```

## 选择依据

1. **为什么保留 `config/real_robot.json` 不变并新增 `config/real_robot_perception.json`**：现有 `pipeline/real_robot/sources.py` 和 `tests/test_real_robot_pipeline.py` 强制校验 `config/real_robot.json` 仅含 5 个规划字段以防参数越权渗透（如误入 `execute=true` 或 `check_mode=geometry_only`）。配置解耦可保证规划配置契约零破坏，同时让感知、相机、标定参数独立可配置。
2. **为什么适配 `cwj` 的 `perception/infrastructure/` 而不直接整文件拷贝 `wyh-multimodal`**：`cwj` 已将公共 IO、矩阵校验与相机几何收敛到 `perception/infrastructure/` 并删除了重复的 `global_camera.py`、`frames.py` 和固定外置相机 `eye_to_hand` 标定。按 `cwj` 基础设施适配导入可维护单一权威实现，避免重复代码回流。
3. **为什么不跳过上颌配准**：`planning/session.py` 需要同时加载下颌与上颌变换到 MuJoCo 场景中做对颌避碰，且 `perception.sessions` 强制双颌链完整。在单次冻结帧上连续完成下颌与上颌 ROI 裁剪及配准，既保证了双颌同帧同位姿一致性，又避免二次拍摄引入相对漂移。
4. **为什么将 `session/` 作为感知与规划的标准交付边界**：复用已验证的 `perception.sessions` 契约与全量 SHA256 校验，使感知产物既能无缝进入 `pipeline.real_robot` 四档规划，也能直接交给 `planning.visualization.pose_angles`、`planning.visualization.view` 及其他下游工具，无需在 `planning/` 侧新增任何非标接口。

## 兼容性与风险

- **现有入口兼容性**：`python -m pipeline.real_robot <session目录> [--offline-self-collision]`、所有 `planning` / `perception.sessions` / `control.hardware` 入口及 `assets/` 内容均保持完全兼容。
- **重要安全边界与真机放行说明（需开发者确认）**：
  - 按当前仓库安全策略，`planning/session.py` 固定输出 `robot_execution_allowed=False`，`planning/motion_planning/continuous.py` 固定输出 `simulation_only=True`，`perception/sessions/loader.py` 固定输出 `camera_frame_status='published_optical_chain_live_tf_unverified'`（1130 标定现场 TF 未独立核实、UR7e FK 为标称模型且无出厂运动学修正）。
  - 因此，本方案打通“感知→配准→建场→规划→导出”全链路后：
    - 默认 `full` 模式下，即使四档完整避碰与动力学验证全部通过，受上述三个来源门禁约束，`pipeline_report.json` 仍将如实报告 `status="blocked"` 及具体 `execution_blockers`，不会伪造放行发布 `robot_package/`；
    - 显式传入 `--offline-self-collision` 时，可端到端生成 `offline_unverified/`（含 MoveIt + `ur_rtde` 双脚本及四档明文轨迹，标注禁止上机）；
    - 若后续现场完成真实 TF 核验、标定与工具 TCP 标定并具备受信签发依据，应另行设计并审核来源放行契约，本次不通过修改标志绕过门禁。
- **已知数据与算法限制**：
  - 上颌六区源线（`assets/regional_paths/maxillary/`）的 `region_boundaries_approved` 仍为 `false`，属于候选边界；
  - 人工选点及 ICP 指标（inlier RMSE / fitness）不能单独证明真实机器人定位精度，叠加确认与现场独立核查不可省略；
  - 拍摄时刻若采用人工输入关节角，依赖“冻结帧到读数期间机器人与牙模均未移动”的操作前提。

## 实施步骤

1. **步骤 1（采集与外参模块）**：新增 `perception/acquisition/{__init__,capture,realsense,camera_extrinsics}.py`，基于 `perception/infrastructure/` 适配 `wyh-multimodal` 的 D405 采集、预览/冻结/ROI 保存、离线重裁与出厂外参读取，不恢复退役的固定外置相机标定。
2. **步骤 2（真实点云配准模块）**：在 `perception/registration/` 新增 `manual_real.py`、`legacy_landmark_picker.py`、`landmark_reference.py`、`view_overlay.py`，复用现有 `algorithms.py`、`registration_math.py`、`registration_workflow.py` 与 `infrastructure/io.py`。
3. **步骤 3（正运动学、坐标链与 Session 自动组装）**：新增 `perception/coordinate_conversion/{__init__,ur7e_fk,handeye_frames,convert_points,export_regions,session_builder,README}.py`，实现 UR7e 标称 FK、手眼 `color_optical` 组合、有界 SVD 刚体正交化、双颌六区准备与 Base 导出、自动化 `planning_input_manifest.json` 生成及 `perception.sessions` 闭环自检。
4. **步骤 4（配置与全流程编排）**：新增 `config/real_robot_perception.json` 与 `pipeline/real_robot/perception_stage.py`，扩展 `pipeline/real_robot/{workflow,__main__,__init__}.py`，实现 4 种起点无缝串联、`--perception-only`、`--publish-session` 及三种拍摄关节角输入（含可选只读 `--robot-ip`）。
5. **步骤 5（测试与文档更新）**：新增 `tests/test_real_perception_conversion.py`，扩展 `tests/test_real_robot_pipeline.py`，更新 `pipeline/real_robot/README.md`、`perception/README.md`、`config/README.md`、`docs/PROJECT_STRUCTURE.md`，完成全套自动化测试与离线验证。

## 验证与验收

- **单模块与跨模块测试（全部隔离在临时目录，不连接真实相机或机器人）**：
  1. `ur7e_fk`：用 `20261130_162655/robot_joint_observation.json` 的关节角重算，与已归档 `20261130_162655/fk_report.json` 及 `T_controller_base_wrist3_nominal_m.npy` 数值逐项一致（`atol <= 1e-12`），且通过独立标准 DH 与 $2\pi$ 周期校验。
  2. `handeye_frames` + `convert_points` + SVD 正交化：用隔离的 Mock 采集和配准结果验证双颌同采集校验（异采集/异序列号/异外参必须拒绝）、分步与组合一致性（`1e-12 m`）、逆变换还原、SVD 正交修正量超限时拒绝。
  3. `session_builder` 闭环验收：从双颌模拟配准产物 + 2026-11-30 标定归档 + 关节角自动构建完整 `session/`，验证 `perception.sessions` 的 `load_session_robot_observation`、双颌 `load_session_scan_transform_chain` 与全部 12 个区域的 `load_session_region` 全部零错误通过，且 `mandibular/maxillary` 各区保留长度与已有资产一致。
  4. `acquisition` & `manual_real`：Mock `pyrealsense2` 帧验证保存/SHA256 校验/离线 `recrop_saved_capture`；使用隔离点云与预设 `landmarks.json` 验证三尺度 ICP、米制 `T_camera_scan_m.npy` 导出与错误哈希拒绝；验证旧固定外置相机配置仍被拒绝。
  5. `pipeline.real_robot` 全流程集成测试：
     - `--source registrations` 端到端串联（Mock 规划与导出），验证产出 `session/`、`planning/`、`ros_export/` 与交付包及全链路 `pipeline_report.json`；
     - `--source capture` 与 `--source camera`（Mock 相机与选点）端到端串联，包括 `--perception-only`、`--publish-session`、三种关节角输入（含 Mock 只读 `RTDEReceiveInterface` 且断言不调用 `RTDEControlInterface`）；
     - 既有位置参数 `python -m pipeline.real_robot <session>` 全部测试零修改通过。
- **回归命令**：
  ```powershell
  $py = ".\.venv\Scripts\python.exe"
  & $py -m unittest tests.test_real_perception_conversion tests.test_real_robot_pipeline tests.test_perception_session tests.test_perception_regions tests.test_registration_evaluation tests.test_ur_rtde_hardware -q
  & $py -m unittest discover -s tests -t . -p 'test_*.py' -q
  & $py -m pipeline.run --params config/pipeline_outer_front.json --dry-run
  git diff --check
  ```
- **通过条件**：新增及受影响测试全部通过（注明仓库已有历史接触测试状态，不新增任何失败）；`--dry-run` 与 `git diff --check` 通过；`assets/` 原有文件零改动；无临时文件残留。

## 回退方式

本次所有新增能力均位于独立子模块（`perception/acquisition/`、`perception/coordinate_conversion/`、`perception/registration/` 新增文件、`pipeline/real_robot/perception_stage.py`、`config/real_robot_perception.json`）及增量扩展的 `pipeline/real_robot/` 编排代码。若实施失败或需回退，只需通过 Git 撤回本次新增文件与 `pipeline/real_robot/`、测试及文档增量，不影响原有 `pipeline.real_robot <session>` 流程、`planning/`、`control/` 与所有正式 `assets/` 数据。

## 审核记录

- 2026-12-17：开发者在本会话审阅方案及风险说明后明确回复“先按方案a执行吧，完成后告诉我如何使用”。批准范围为方案 A 全部内容：新增 `perception/acquisition/`、`perception/coordinate_conversion/`、扩展 `perception/registration/` 与 `pipeline/real_robot/` 及 `config/real_robot_perception.json`，配套测试与文档；保持现有安全门禁（`simulation_only`、`robot_execution_allowed`、`camera_verified`）与 `config/real_robot.json` 契约不变，不恢复已退役的固定外置相机标定。
