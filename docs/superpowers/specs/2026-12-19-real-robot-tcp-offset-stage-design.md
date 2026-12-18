# 真机流程新增标定 TCP 偏移前置适配步骤并重跑 20261217 轨迹

- 状态：已批准实施
- 日期：2026-12-19

## 问题与目标

- **当前行为**：
  - 仿真侧已在 [assets/tools/fit_tool_tcp.py](../../../assets/tools/fit_tool_tcp.py) 实现末端洁治器 TCP 偏移适配：输入 UR 法兰坐标系（`attachment_site`）下的实测 TCP 平移（mm），对 `assets/simulation/robot/ur7e_with_tool.xml` 中的 `end_scaler_mesh`（等比缩放）、`end_scaler_geom`（安装面内平移）与 `scaler_tcp` 位置执行几何适配、MuJoCo 候选校验（尖端/安装面/全网格误差 `< 1e-6 m` 与工作面/非工作面分区非空校验），并通过 `--apply` 原子更新 XML 与 `assets/manifest.json`（失败自动回滚，相同目标为无变化操作）。当前模型 TCP 为 `[-6.58, -2.09, 229.47]` mm。
  - 真机全流程入口 `pipeline.real_robot` 目前只接收配准/采集输入与规划工况，尚未接入 TCP 偏移输入与前置适配步骤；每次真机实验前重新标定 TCP 后需要人工单独先跑 `fit_tool_tcp --apply`，容易漏执行或缺少与当次运行报告、导出包的追溯关联。
- **问题证据**：
  - 实查 [pipeline/real_robot/__main__.py](../../../pipeline/real_robot/__main__.py) 与 [pipeline/real_robot/workflow.py](../../../pipeline/real_robot/workflow.py)，无 `--tcp-mm` 入口参数及 TCP 适配阶段。
  - 只读预检本次新标定目标 `[-7.53, -0.94, 229.35]` mm（基于 `fit_tool_tcp` 内存校验，未改动任何文件）：`scale_ratio = 0.9994770558242907`，安装面内平移 `[-0.953441, +1.148907, 0.0]` mm，候选尖端误差 `1.26e-10` m、安装面误差 `1.81e-9` m、全网格对应误差 `1.47e-8` m（均远小于 `1e-6` m），工作面 `127` / 非工作面 `60103` / 混合禁止面 `46`，完全满足现有仿真适配约束。
  - 实查 `assets/perception/sessions/20261217_231538/planning_input_manifest.json`，该 1217 批次仅发布下颌（`jaws_published: ["mandibular"]`），按既有安全规则须在显式 `--offline-self-collision` 模式下规划并导出 `offline_unverified/`（与此前运行记录 `outputs/real_robot/20261217_231538_20261218_000736_576464cd` 一致）。
- **预期结果**：
  1. 在 `pipeline.real_robot` 中新增可选输入 `--tcp-mm X Y Z`（单位 mm，UR 法兰 / `attachment_site` 坐标系），作为真机流程开始前的独立前置步骤；省略时 100% 兼容既有行为，不改动模型资产。
  2. 传入 `--tcp-mm` 时，先完成基础输入与配置校验，确认无误后复用 `assets.tools.fit_tool_tcp.run_fit(..., apply=True)` 在当次运行目录 `<run>/tcp_fit/` 输出 `report.json` 与 `comparison.png`，原子更新仿真机器人模型与清单，并将适配摘要和 `robot_model` 指纹写入 `pipeline_report.json` 与 `delivery_manifest.json`，随后继续原有感知/四档规划/导出/打包流程。
  3. 获批实施后，使用改好的完整流程以 `--tcp-mm -7.53 -0.94 229.35` 和 `assets/perception/sessions/20261217_231538`（`--offline-self-collision`）重跑 0、1、2、3 mm 四档轨迹并导出双执行器交付包（`offline_unverified/`）。

## 范围

- **涉及模块/文件**：
  - `pipeline/real_robot/__main__.py`：新增可选参数 `--tcp-mm X Y Z`（`nargs=3, type=float, metavar=('X', 'Y', 'Z')`），传给 `run_full_pipeline`，并在终端打印 TCP 适配状态与目标坐标。
  - `pipeline/real_robot/workflow.py`：
    - `run_batch` 与 `run_full_pipeline` 新增可选关键字参数 `tcp_mm=None` 与 `repo_root=PROJECT_ROOT`（后者供隔离单元测试指定临时副本，不触碰正式资产）。
    - 新增校验函数 `_validate_tcp_mm(tcp_mm)`（检查 3 个有限数值且 `Z > 0`）与编排步骤 `_apply_tcp_offset(root, path, report, tcp_mm, *, repo_root=PROJECT_ROOT)`，直接复用 `assets.tools.fit_tool_tcp.run_fit(repo_root, tcp_mm, root / 'tcp_fit', apply=True)`，不复制任何几何/XML 逻辑。
    - 严格执行“先校验输入、再应用 TCP 适配”：
      - 已有 session 模式：先校验 `tcp_mm` 格式、`load_settings(config)` 与 `check_session(session, settings, offline=offline)`，再执行 `tcp_fit`，随后执行四档规划与导出。
      - `--source` 感知模式：先校验 `tcp_mm` 格式、`load_perception_settings(perception_config)`、关节角来源互斥及必需路径存在性，再执行 `tcp_fit`，随后执行感知阶段与规划（含 `--perception-only`，便于完成后立即用 `pose_angles` 查看器按新 TCP 选角）。
    - 将 `tcp_fit` 摘要（`status`、`applied`、`changed`、`target_tcp_mm`、`scale_ratio`、`planar_shift_mm`、`robot_sha256_before`、`robot_sha256_after`、`report`、`comparison_image`、`physical_calibration_verified: False`）写入 `pipeline_report.json`。
  - `pipeline/real_robot/delivery.py`：
    - 在 `delivery_manifest.json` 中记录本次生效的 `tool_tcp_flange_mm`（优先取 `report['tcp_fit']['target_tcp_mm']`，若未传 `--tcp-mm` 则在可读时记录当前模型 TCP）以及 `robot_model_sha256`（当 `request['robot_model']` 为指纹字典时记录其 `sha256`），兼容既有 mock 单元测试。
    - 在交付包 `README.md` 中补充本次仿真使用的 TCP 法兰偏移数值与“仅位置适配、不等同于 TCP 姿态标定或硬件放行”的提示。
  - `pipeline/real_robot/README.md`：更新命令示例、阶段流程图、输出目录结构（新增 `tcp_fit/`）与 `--tcp-mm` 坐标系/单位说明。
  - `tests/test_real_robot_pipeline.py`：在仓库外临时目录（复制 `assets/simulation/robot/` 与 `assets/manifest.json` 到临时根目录，绝不修改正式资产）中补充隔离回归测试。
  - **本次 20261217 实测运行产生的资产与运行产物**（仅在批准后执行）：
    - `assets/simulation/robot/ur7e_with_tool.xml` 与 `assets/manifest.json` 由 `fit_tool_tcp` 原子更新至 `[-7.53, -0.94, 229.35]` mm。
    - 新建 `outputs/real_robot/20261217_231538_<timestamp>_<id>/`（不覆盖已有 `20261217_231538_20261218_000736_576464cd`）。
- **本次不涉及的内容**：
  - 不修改 `assets/tools/fit_tool_tcp.py` 的数学变换、校验容差与写回事务逻辑。
  - 不修改 `config/real_robot.json` 的 5 字段严格契约（`jaw`、`region`、`planning_mode`、`pose_angles_deg`、`standoffs_mm`）。
  - 不修改 `planning/`、`perception/`、`control/` 算法、碰撞检查策略、动力学验证或真机来源门禁（`simulation_only`、`robot_execution_allowed`、`camera_frame_status`、`hardware_execution_ready`）。
  - 不修改源 STL（`end_scaler.stl` 字节保持不变）与已有 `assets/perception/sessions/20261217_231538/` 数据。

## 设计

### 1. 流程编排与运行目录

```text
[阶段 -1：前置输入与参数校验（不改任何文件）]
  校验 --tcp-mm（若提供：3 个有限浮点数且 Z > 0）
  校验 config/real_robot.json 与 session（或 --source 感知配置与互斥参数）
       │
       ▼
[阶段 0：标定 TCP 仿真适配（仅在显式提供 --tcp-mm 时执行）]
  调用 assets.tools.fit_tool_tcp.run_fit(repo_root, tcp_mm, <run>/tcp_fit, apply=True)
  -> 校验当前网格尖端与法兰安装面 (Z=0)
  -> 绕法兰 Z=0 等比缩放 + 安装面内平移 -> 编译并校验候选 MuJoCo 模型
  -> 输出 <run>/tcp_fit/comparison.png 与 <run>/tcp_fit/report.json
  -> 原子更新 assets/simulation/robot/ur7e_with_tool.xml 与 assets/manifest.json（同值则 no-op）
       │
       ▼
[阶段 0.5：可选感知与配准（--source camera / capture / registrations）]
       │
       ▼
[阶段 1～3：四档独立规划（0/1/2/3 mm）、10 ms 导出、指纹一致性核验与双执行器打包]
  planning 自动加载更新后的 ur7e_with_tool.xml：
  - Robot.__init__ 从 ur_scaler_tcp 动态计算 tcp_to_wrist 用于解析 IK
  - CollisionChecker / SelfCollisionChecker 使用同一缩放/平移后的完整工具网格
  - request.json 记录更新后的 robot_model SHA256；delivery.py 校验四档一致并写入 delivery_manifest.json
```

命令行示例：

```powershell
$py = ".\.venv\Scripts\python.exe"
# 已有发布 session（20261217 单颌示例）+ 新标定 TCP
& $py -m pipeline.real_robot "assets/perception/sessions/20261217_231538" `
  --tcp-mm -7.53 -0.94 229.35 --offline-self-collision

# 现场 D405 采集全流程 + 新标定 TCP
& $py -m pipeline.real_robot --source camera --tcp-mm -7.53 -0.94 229.35 `
  --joint-positions-deg ... --picker legacy --view
```

单次运行目录新增 `<run>/tcp_fit/`（仅在传入 `--tcp-mm` 时生成）：

```text
outputs/real_robot/<标签>_<时间>_<编号>/
├── tcp_fit/
│   ├── report.json
│   └── comparison.png
├── perception/                # 仅 --source 模式
├── session/                   # 仅 --source 模式
├── planning/standoff_<0..3>mm/
├── ros_export/standoff_<0..3>mm/
├── robot_package/ 或 offline_unverified/
└── pipeline_report.json
```

### 2. 坐标系与单位约定

- `--tcp-mm X Y Z` 单位为 **mm**，坐标系为 **UR7e 法兰坐标系**（对应 MuJoCo `attachment_site` 与 `end_scaler_link` 局部系，即 UR 示教器设置的末端 TCP 相对法兰偏移；`end_scaler_link` 刚性固连在 `wrist_3_link` 上 `[0, 0.1, 0]` m、`quat="-1 1 0 0"` 处）。
- 当前 `ur7e_with_tool.xml` 的 `scaler_tcp` 为 `[-6.58, -2.09, 229.47]` mm，本次输入 `[-7.53, -0.94, 229.35]` mm 与之同属该法兰坐标系（差值 `[-0.95, +1.15, -0.12]` mm）。
- 仅拟合 TCP 平移位置，保持工具旋转四元数、安装面 `Z=0` 共面、近似相机、虚拟力传感器参考与合并惯性不变；不声称已完成 TCP 姿态标定或硬件验收。

### 3. 失败方式

- `--tcp-mm` 非有限值或 `Z <= 0`：在前置校验阶段直接报错（`failed_stage='checking_input'`），不写回模型、不进入感知或规划。
- session / 配置无效：在 `tcp_fit` 执行前报错，不改写 `ur7e_with_tool.xml` 与 `assets/manifest.json`。
- `fit_tool_tcp.run_fit` 校验或写回失败（如网格错位、并发修改、重载校验失败）：`fit_tool_tcp` 事务自动回滚已触及文件，`pipeline_report.json` 记录 `failed_stage='fitting_tcp'`、状态 `failed` 并中止后续阶段。

## 选择依据

1. **直接复用 `assets.tools.fit_tool_tcp.run_fit(..., apply=True)` 更新正式模型并由 `pipeline.real_robot` 编排（采用）**：
   - 保持单一权威实现，零重复几何/XML 代码；
   - 与下游 `planning`、`planning.visualization.view`、`planning.visualization.pose_angles`、`control.hardware.ros_export` 及 `tests/test_tool_mount.py` 完全无缝衔接，运行结束后可直接按新 TCP 预览和回放轨迹，所有 `robot_model` SHA256 一致。
2. **备选方案：仅在单次运行目录生成临时 XML 副本，不改动正式模型（不采用）**：
   - 需穿透修改 `pipeline/simulation.py`、`planning/session.py`、`planning/pipeline.py`、`planning/visualization/view.py`、`planning/visualization/pose_angles.py`、`control/hardware/ros_export.py` 等多个核心加载与指纹校验契约；
   - 且用户需求明确为“每次实验前重新标定 TCP，并在仿真中按该偏移同步实现、复用已有仿真代码并串联成流程”，更新模型后同步 `assets/manifest.json` 更契合项目既有设计。
3. **以 CLI `--tcp-mm` 传入而非写入 `config/real_robot.json`**：
   - 保持 `config/real_robot.json` 仅包含 5 项固定规划工况的严格契约；TCP 标定值与配准 session、拍摄关节角一样属于每次实验的现场测量输入，通过 CLI 显式传入可避免误复用旧实验的标定值。

## 兼容性与风险

- **向后兼容**：不传 `--tcp-mm` 时，所有既有命令、API、配置与测试 100% 兼容。
- **正式模型更新对历史规划目录的影响**：传入新 `--tcp-mm` 会原子更新 `assets/simulation/robot/ur7e_with_tool.xml` 与 `assets/manifest.json`。先前基于旧 TCP（`[-6.58, -2.09, 229.47]` mm）生成的历史规划目录在回放/加载时会因 `robot_model` 指纹变化被拒绝（预期防误用保护；如需回放旧轨迹，重新传入旧 TCP 或用 Git 恢复这两个文件即可）。
- **单颌 20261217 批次的安全边界**：`20261217_231538` 仅含下颌，无法在 `full` 模式下做双颌牙面避碰，必须显式传入 `--offline-self-collision` 产出 `offline_unverified/`，其 `dental_environment_collision_verified=false`、`dynamics_verified=false`、`hardware_execution_ready=false` 保持不变。
- **新 TCP 下的规划可达性**：TCP 位置调整约 1.5 mm 后，0/1/2/3 mm 四档将独立重新求解 IK、自碰撞与时序；如任何一档失败，按现有规则中止打包并如实报告，不放宽限位或自动换角。

## 实施步骤

1. 在 `pipeline/real_robot/workflow.py` 中新增 `_validate_tcp_mm` 与 `_apply_tcp_offset`，为 `run_batch` 和 `run_full_pipeline` 增加 `tcp_mm=None` 与 `repo_root=PROJECT_ROOT`，确保输入校验先于 `tcp_fit`、`tcp_fit` 先于感知与规划。
2. 在 `pipeline/real_robot/__main__.py` 中新增 `--tcp-mm X Y Z` 参数与终端输出摘要。
3. 在 `pipeline/real_robot/delivery.py` 中将 `tool_tcp_flange_mm` 与 `robot_model_sha256` 写入 `delivery_manifest.json` 并在交付 `README.md` 注明当前仿真 TCP 偏移与限制。
4. 更新 `pipeline/real_robot/README.md`，并在 `tests/test_real_robot_pipeline.py` 中补充仓库外隔离副本的完整回归测试。
5. 运行单元测试与回归验证（含 `test_tool_tcp_fit`、`test_tool_mount`、`test_real_robot_pipeline`、`test_real_perception_conversion`、根 `tests/`、`pipeline.run --dry-run`、`git diff --check`）。
6. 使用改好的完整流程执行本次实测命令：
   ```powershell
   .\.venv\Scripts\python.exe -m pipeline.real_robot "assets/perception/sessions/20261217_231538" `
     --tcp-mm -7.53 -0.94 229.35 --offline-self-collision
   ```
   核验 `tcp_fit/report.json`、`ur7e_with_tool.xml` 与 `assets/manifest.json` 更新结果、四档规划与导出点数/时长、`offline_unverified/delivery_manifest.json` 及双执行器离线 `inspect`，并复跑 `tests.test_tool_mount` 确认更新后的模型与清单通过全部资产安装检查。

## 验证与验收

- **隔离单元测试（全部在仓库外临时副本运行）**：
  - 非法 `--tcp-mm`（`Z <= 0`、`NaN`/`Inf`）在修改资产前拒绝；
  - 非法 session / config 时传入合法 `--tcp-mm` 也不改写模型；
  - 合法 `--tcp-mm` 真实更新隔离副本 XML 与 manifest、产出 `tcp_fit/report.json` 与 `comparison.png`，`pipeline_report.json` 与 `delivery_manifest.json` 准确记录坐标与更新后 SHA256；
  - 相同目标重复运行返回 `status='unchanged'`、`applied=False`；
  - 省略 `--tcp-mm` 时不改动资产且既有 20 项 `test_real_robot_pipeline` 全部通过；
  - `--source` + `--perception-only` + `--tcp-mm` 正常工作。
- **回归命令**：
  ```powershell
  $py = ".\.venv\Scripts\python.exe"
  & $py -m unittest tests.test_real_robot_pipeline tests.test_tool_tcp_fit tests.test_tool_mount tests.test_real_perception_conversion tests.test_perception_session -q
  & $py -m unittest discover -s tests -t . -p 'test_*.py' -q
  & $py -m pipeline.run --params config/pipeline_outer_front.json --dry-run
  git diff --check
  ```
- **20261217 实测导出验收**：
  - `tcp_fit/report.json` 显示 `status="applied"`、`target_tcp_mm=[-7.53, -0.94, 229.35]`、各项几何误差 `< 1e-6 m`；
  - `assets/simulation/robot/ur7e_with_tool.xml` 的 `scaler_tcp` 为 `-0.00753 -0.00094 0.22935` 且通过 `tests.test_tool_mount`；
  - 0、1、2、3 mm 四档均通过 `self_collision` 规划、10 ms 导出与双执行器隔离离线 `inspect`，原子发布至新目录的 `offline_unverified/`，且四档 `request.json["robot_model"]["sha256"]` 与 `tcp_fit` 写入后的 `robot_sha256_after` 一致；
  - 完整记录运行目录、各档点数/时长、总耗时及与旧 1217 轨迹的对比。

## 回退方式

- 撤回 `pipeline/real_robot/`、`tests/test_real_robot_pipeline.py` 的本次代码与文档修改；
- 如需恢复旧 TCP 模型，运行 `git checkout -- assets/simulation/robot/ur7e_with_tool.xml assets/manifest.json`（或重新运行 `fit_tool_tcp --tcp-mm -6.58 -2.09 229.47 --apply`）；
- 本次实测输出位于独立新建的 `outputs/real_robot/20261217_231538_<timestamp>_<id>/`，不影响已有任何历史输出目录。

## 审核记录

- 2026-12-19：开发者在本会话审阅本方案及三项确认项（UR 法兰坐标系、`ur7e_with_tool.xml` 与 `assets/manifest.json` 原子更新、`20261217_231538` 单颌沿用 `--offline-self-collision`）后明确回复“批准”。据此按批准范围实施并执行 20261217 四档重跑导出。
