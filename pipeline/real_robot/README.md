# 真机全流程：D405 感知配准到四档 UR7e 轨迹打包

在项目根目录使用项目虚拟环境运行 `python -m pipeline.real_robot`。路径含空格时保留引号。

本入口现已融合**真机感知/配准/坐标链**与**四档离线规划/双执行器打包**，支持从以下 **4 种起点**切入：

1. **现场 D405 采集起步（`--source camera`）**：实时预览 → 冻结同一帧 + 获取 UR7e 拍摄关节角 → 同帧下颌/上颌 ROI 裁剪与人工选点 + 三尺度 ICP → UR7e 标称 FK 与 `color_optical` 坐标链 → 自动组装校验 `session/` → 0/1/2/3 mm 四档规划与双执行器打包。
2. **已有原始采集起步（`--source capture --capture <dir>`）**：不插相机，对保存的原始 RGB-D 帧重新框选上下颌 ROI 并完成配准与后续全流程。
3. **已有双颌配准起步（`--source registrations --mandibular-run <dir> --maxillary-run <dir>`）**：无 GUI，直接从双颌配准目录 + 拍摄关节角执行 FK、坐标转换、自动建 `session/` 与四档规划打包。
4. **已有发布 Session 起步（原有默认用法）**：直接传入已发布的 optical session 目录，跳过感知阶段直接四档规划与打包。

> **安全边界说明**：当前规划仍记录 `simulation_only=true`，session 记录 `robot_execution_allowed=false`，示例手眼标定的现场 TF 仍为 `published_optical_chain_live_tf_unverified`。因此默认 `full` 模式下，四档完整规划与导出完成后仍会被这 3 项来源门禁阻断（`status=blocked`，不发布 `robot_package/`）；显式 `--offline-self-collision` 可输出仅供离线/格式核对的 `offline_unverified/`。不得修改来源标记绕过限制。

---

## 快速上手命令

以下均在项目根目录 PowerShell 中执行：

```powershell
$py = ".\.venv\Scripts\python.exe"
```

### 方式 1：现场 D405 采集 + 双颌配准 + 全流程（推荐现场操作）

1. 先确认相机在线（可选）：
   ```powershell
   & $py -c "from perception.acquisition import list_devices; print(list_devices())"
   ```
2. 运行全流程（**拍摄关节角 3 选 1**：命令行传入 6 个度制角度、冻结后终端手工输入、或用 `--robot-ip` 通过只读 `RTDEReceiveInterface` 在冻结瞬间自动读取）：
   ```powershell
   # 1A) 命令行直接提供示教器 6 轴角度（单位：度，顺序：机座/肩/肘/腕1/腕2/腕3）
   & $py -m pipeline.real_robot --source camera `
     --joint-positions-deg -72.78 -111.37 -101.82 -30.36 134.63 -144.64 `
     --picker legacy --view

   # 1B) 省略角度参数：冻结画面后在终端提示下输入 6 个度制角度
   & $py -m pipeline.real_robot --source camera --picker legacy --view

   # 1C) 控机已安装 ur_rtde 且直连 UR7e：冻结瞬间只读采集当前静止关节角（绝不发运动指令）
   & $py -m pipeline.real_robot --source camera --robot-ip 192.168.1.102 --picker legacy --view
   ```
3. **只做到感知配准与生成 `session/`（便于先开滑块看姿态选角，再规划）**：追加 `--perception-only`（还可附 `--publish-session <新目录>` 归档一份）：
   ```powershell
   & $py -m pipeline.real_robot --source camera `
     --joint-positions-deg -72.78 -111.37 -101.82 -30.36 134.63 -144.64 `
     --picker legacy --view --perception-only
   ```
   完成后终端打印 `<run>/session`，可直接用于姿态滑块查看与规划：
   ```powershell
   & $py -m planning.visualization.pose_angles --perception-session "<run>/session" --model-scope both
   & $py -m pipeline.real_robot "<run>/session"
   ```

交互操作步骤（与 `perception-workflow-and-principles.md` 一致）：
1. 实时预览窗口调整相机与牙模，按 **`S` / `Space`** 冻结（`Q` / `Esc` 退出）。
2. 在冻结帧上拖框选**下颌** ROI，按 **`Enter`** 确认（取消返回实时预览）。
3. 下颌三维选点：先在相机点云按 **`Shift + 左键`** 选至少 6 个分散特征点（`Shift + 右键` 撤销，`Q` 完成），再对照弹出的编号参考图在口扫按相同顺序选点，`Q` 完成自动三尺度 ICP。
4. 自动复用**同一冻结帧**弹出框选窗口，拖框选**上颌** ROI 并按同样方式完成上颌选点与三尺度 ICP。
5. 若带 `--view`，弹出双颌 + 彩色相机点云叠加核查窗口（`1/2/3` 切换图层，`R` 复位，`Q` 关闭后继续自动建 `session/` 与规划）。

### 方式 2：从已有原始 D405 采集目录复裁并跑全流程（无需插相机）

```powershell
& $py -m pipeline.real_robot --source capture `
  --capture "<原运行目录>/perception/mandibular_registration/capture" `
  --joint-observation "<原运行目录>/perception/robot_joint_observation.json" `
  --picker legacy --view
```

### 方式 3：从已完成双颌配准的目录直接建 Session 并规划（无 GUI）

```powershell
& $py -m pipeline.real_robot --source registrations `
  --mandibular-run "<下颌配准目录>" `
  --maxillary-run "<上颌配准目录>" `
  --joint-observation "<robot_joint_observation.json>"
```

### 方式 4：从已有发布 Session 直接规划四档（原有用法，完全兼容）

```powershell
$session = "assets/perception/sessions/20261130_162655"
& $py -m pipeline.real_robot $session

# 如需在流程开始前先按新标定的法兰 TCP 偏移（mm）更新仿真模型（适用于全部 4 种方式及 --perception-only）：
& $py -m pipeline.real_robot "assets/perception/sessions/20261217_231538" `
  --tcp-mm -7.53 -0.94 229.35 --offline-self-collision
```

> **TCP 偏移输入说明（`--tcp-mm X Y Z`）**：单位为 **mm**，坐标系为 **UR7e 法兰坐标系**（对应 MuJoCo `attachment_site` / 示教器 TCP 法兰基准，`Z > 0`）。传入后流程会在基础输入校验通过后自动调用 `assets.tools.fit_tool_tcp.run_fit(..., apply=True)`，输出 `<run>/tcp_fit/report.json` 与 `comparison.png`，并原子更新 `assets/simulation/robot/ur7e_with_tool.xml` 与 `assets/manifest.json`（与当前值相同时为无变化操作）。省略 `--tcp-mm` 时沿用当前仿真模型，不修改资产。位置几何适配不等同于 TCP 姿态标定或硬件验收。

> 更换 D405 相机或需要重读出厂外参时，可独立运行：
> `& $py -m perception.acquisition.camera_extrinsics --out outputs/perception/d405_extrinsics_new`

---

## 配置文件说明

两份独立配置文件分别管理感知/标定与四档规划，互不混用：

- [config/real_robot_perception.json](../../config/real_robot_perception.json)：D405 流分辨率与深度范围（70–300 mm）、统计滤波、默认选点器（`legacy`）、上下颌口扫路径、手眼标定清单与标签（默认 `assets/calibration/ur7e_d405/20261130/`、标签 `30`、`handeye_frame="color_optical"`）、相机出厂外参及端点裁剪（下颌 `1.0 mm`、上颌 `0.25 mm`）。可用 `--perception-config` 指定自定义文件。
- [config/real_robot.json](../../config/real_robot.json)：严格只管理规划工况的 5 项参数——`jaw`、`region`、`planning_mode`、`pose_angles_deg`（默认 `[6.37, 13.26, -0.4]` 度）和 `standoffs_mm`（固定 `[0, 1, 2, 3]`）。0 mm 为 `contact` 几何目标（未实现恒力控制），1/2/3 mm 为 `non-contact`。

---

## 全流程阶段与输出目录结构

```text
[阶段 0：可选标定 TCP 仿真适配（传入 --tcp-mm X Y Z 时执行，先完成输入/配置校验）]
  复用 assets.tools.fit_tool_tcp.run_fit(..., apply=True)
  -> 校验当前工具网格与安装面 Z=0 -> 等比缩放 + 安装面内平移 -> 校验候选模型
  -> 输出 <run>/tcp_fit/report.json 与 comparison.png，原子更新 ur7e_with_tool.xml 与 assets/manifest.json
       │
       ▼
[阶段 0.5：感知与配准（--source camera / capture / registrations）]
  D405 冻结帧 (+ 拍摄时刻 UR7e 6 轴关节角)
  -> 同帧下颌 ROI + 6+ 同名点 + 三尺度 Tukey ICP -> 下颌 T_D_S
  -> 同帧上颌 ROI + 6+ 同名点 + 三尺度 Tukey ICP -> 上颌 T_D_S
  -> UR7e 标称 FK (T_B_E) + 手眼 color_optical (T_E_Co @ T_Co_D) -> T_B_S
  -> 有界 SVD 刚体正交化 (T_controller_base_scan_nominal_rigid_m)
  -> 双颌六区准备与导出 + 自动生成 planning_input_manifest.json + perception.sessions 全量自检
       │
       ▼  (--perception-only 在此结束，产出 <run>/session/)
[阶段 1～3：四档独立规划、导出与双执行器打包]
  1. 校验 session 清单 SHA256、拍摄关节、双颌链、目标区与 config/real_robot.json
  2. 对 0、1、2、3 mm 逐档独立规划（IK、完整避碰、进出场、TOPPRA 时序、动力学）并导出 10 ms 五次样条
  3. 复核四档指纹与审计 -> 打包 MoveIt / ur_rtde 双执行器 -> 隔离子进程离线 inspect -> 原子发布
       │
       ▼  (人工核对 delivery_manifest.json 与现场授权后，拷贝到工作站)
[阶段 4：真机工作站执行]
  inspect（离线验文件）-> check（只读验机器人）-> execute（状态机保护下执行与停机确认）
```

每次运行自动新建 `outputs/real_robot/<标签>_<时间>_<编号>/`，绝不覆盖旧结果：

```text
outputs/real_robot/<标签>_<时间>_<编号>/
├── tcp_fit/                                 传入 --tcp-mm 时生成：report.json 与 comparison.png
├── perception/                              通过 --source 运行时生成
│   ├── mandibular_registration/             下颌 capture、同名点、三尺度 ICP、叠加图与 T_camera_scan_m
│   ├── maxillary_registration/              上颌 capture（同帧）、同名点、三尺度 ICP、叠加图与 T_camera_scan_m
│   ├── robot_joint_observation.json         本次拍摄时刻 6 轴关节观测
│   ├── fk/                                  UR7e 标称正运动学矩阵与 fk_report.json
│   └── conversion/                          整颌 Base 转换矩阵、SVD 刚体归一化报告与诊断点云
├── session/                                 自动组装并通过 perception.sessions 自检的 optical session
├── planning/standoff_<0..3>mm/              各档独立规划、轨迹与检查报告（可分别用 view 回放）
├── ros_export/standoff_<0..3>mm/            各档 10 ms 导出原包与插值审计
├── robot_package/ 或 offline_unverified/    全部核验通过后原子发布的双执行器工作站包
└── pipeline_report.json                     含 perception、session、四档状态与 execution_blockers 的总报告
```

---

## 真机工作站执行命令示例

将发布包拷贝到工作站并核对 `delivery_manifest.json` 批次与 SHA256 后，按 `inspect -> check -> execute` 三段式运行：

Windows / Linux 直连控机（无 ROS，使用 `ur_rtde`，如 125 Hz 可加 `--rtde-frequency-hz 125 --control-dt-s 0.008`）：

```powershell
$file = "standoff_1mm/trajectory.json"
$ip = "192.168.1.102"
python ur7e_ur_rtde_trajectory_executor.py inspect --trajectory $file
python ur7e_ur_rtde_trajectory_executor.py check --trajectory $file --robot-ip $ip --out ..\check_rtde_001
python ur7e_ur_rtde_trajectory_executor.py execute --trajectory $file --robot-ip $ip --keyboard --no-auto-start --out ..\run_rtde_001
```

Linux 工作站（ROS 1 + MoveIt）：

```bash
file=standoff_1mm/trajectory.json
python3 ur7e_saved_trajectory_executor.py inspect --trajectory "$file"
python3 ur7e_saved_trajectory_executor.py check --trajectory "$file" --out ../check_001
python3 ur7e_saved_trajectory_executor.py execute --trajectory "$file" --keyboard --no-auto-start --out ../run_001
```

## 仅离线格式/自碰撞兼容测试

追加 `--offline-self-collision`（显式独立测试，不会从 `full` 失败自动回退），输出 `offline_unverified/`（跳过牙面避碰与动力学，禁止真机执行）：

```powershell
& $py -m pipeline.real_robot $session --offline-self-collision
# 或与 --source 组合测试端到端离线格式打包：
& $py -m pipeline.real_robot --source registrations `
  --mandibular-run "<下颌目录>" --maxillary-run "<上颌目录>" `
  --joint-observation "<robot_joint_observation.json>" --offline-self-collision
```

## 回归测试

```powershell
& $py -m unittest tests.test_real_perception_conversion tests.test_real_robot_pipeline tests.test_perception_session tests.test_perception_regions tests.test_registration_evaluation tests.test_ur_rtde_hardware tests.test_ros1_hardware tests.test_moveit_hardware tests.test_moveit_alignment tests.test_keyboard_hardware -q
```
