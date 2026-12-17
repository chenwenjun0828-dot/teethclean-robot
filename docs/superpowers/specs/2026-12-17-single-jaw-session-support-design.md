# 支持单颌（仅下颌）Optical Session 接入 `planning.session` 与 `pipeline.real_robot`

- 状态：已批准实施
- 日期：2026-12-17
- 问题与目标：
  - **当前行为**：`planning/session.py`（`build_session_simulation` / `_session_record`）与 `pipeline/real_robot/sources.py`（`check_session`）均硬编码遍历 `('mandibular', 'maxillary')`，强制要求每个 optical session 同时包含下颌与上颌的配准变换链。
  - **问题证据**：`origin/wyh` 分支新发布的 `assets/perception/sessions/20261217_231538/`（配套标定 `assets/calibration/ur7e_d405/20261217/`，手眼标签 `1217`）仅发布了下颌（`planning_input_manifest.json` 中 `jaws_published=["mandibular"]`、`jaws` 仅含 `mandibular`，README 明确注明“本批没有上颌，两批 Base 坐标不能混用”）。实查其口扫/分割/六区源线 SHA256 与当前 `cwj` 一致，拍摄关节角 `[99.97, -66.5, 103.22, -134.19, 306.6, -164.39]°` 全部在 MuJoCo UR7e 限位内，但当前代码会在校验阶段因缺少 `maxillary` 直接报 `KeyError`。
  - **预期结果**：
    1. 支持按 `planning_input_manifest.json` 实际发布的颌集合（单颌或双颌）加载 session，不伪造、不借用其他批次的对颌坐标。
    2. 保持双颌避碰安全边界不降级：单颌 session 允许在显式 `--offline-self-collision`（`check_mode='self_collision'`）或 `geometry_only` / 预览模式下规划并导出 `offline_unverified/`；在 `check_mode='full'`（完整牙面环境避碰）下，若缺少对颌实测位姿则**明确拒绝**，绝不用默认仿真上颌位姿冒充实测对颌通过完整环境避碰。
    3. 检出 `origin/wyh` 的 `assets/perception/sessions/20261217_231538/` 与 `assets/calibration/ur7e_d405/20261217/` 后，完整运行 `python -m pipeline.real_robot assets/perception/sessions/20261217_231538 --offline-self-collision`，产出 `offline_unverified/` 并记录各阶段及总耗时。

## 范围

- **涉及模块/文件**：
  - `perception/sessions/loader.py`（轻量新增查询函数 `load_session_published_jaws(session_root)`）：从 `planning_input_manifest.json` 解析并校验已发布颌列表（须为 `('mandibular',)`、`('maxillary',)` 或 `('mandibular', 'maxillary')` 且与 `jaws_published` 若存在时一致），不改变现有单颌 `load_session_scan_transform_chain` 与 `load_session_region` 契约。
  - `perception/sessions/__init__.py`：导出 `load_session_published_jaws`。
  - `planning/session.py`：
    - `build_session_simulation` 按 `load_session_published_jaws(session_root)` 加载实际发布的颌变换链（要求目标 `jaw` 必须已发布），只对已发布颌调用 `apply_dental_transforms`；
    - `_session_record` 如实记录 `published_jaws` 与 `opposing_jaw_measured`（单颌为 `False`，双颌为 `True`），保持 `robot_execution_allowed=False`；
    - `rebuild_session_simulation` 同步校验 `published_jaws` 与 `opposing_jaw_measured` 未变化。
  - `planning/__main__.py`：当 `cfg.check_mode == 'full'` 且 `session_info['opposing_jaw_measured'] is not True` 时直接拒绝（报错说明缺少对颌实测位姿，无法进行完整双颌牙面避碰，仅允许 `self_collision` / `geometry_only`）。
  - `pipeline/real_robot/sources.py`：`check_session(session, settings, *, offline=False)` 按实际发布的颌校验变换链与目标区；当 `not offline`（`full` 模式）且缺少对颌时在规划前直接拒绝，明确提示缺少对颌；`offline=True`（`--offline-self-collision`）允许单颌继续。
  - `pipeline/real_robot/workflow.py`：传递 `offline=offline` 给 `check_session`。
  - 测试：`tests/test_perception_session.py`、`tests/test_real_robot_pipeline.py` 补充单颌 session 在 `self_collision` 通过与 `full` 拒绝的回归用例。
  - 资产检出（仅按用户本次运行需求）：从 `origin/wyh` 检出 `assets/perception/sessions/20261217_231538/` 与 `assets/calibration/ur7e_d405/20261217/`（不改动既有 `20261113` / `20261130` 资产；是否提交到 `cwj` 分支另待用户决定）。
- **本次不涉及的内容**：
  - 不修改 IK、姿态搜索、碰撞检测算法、TOPPRA 时序或 `control/hardware/` 执行器逻辑。
  - 不放宽 `full` 模式的双颌避碰要求，不修改 `robot_execution_allowed` / `simulation_only` / `camera_verified` 来源门禁。
  - 不修改 `20261217_231538` 或任何既有资产文件的内容。

## 选择依据

1. **不借用旧批次 `20261130` 上颌拼假双颌**：两批拍摄的牙模、相机和机器人位姿完全不同，混用坐标会产生完全错误的对颌几何关系，严重误导避碰。
2. **仅在 `self_collision` / `geometry_only` 放行单颌、`full` 继续要求双颌**：`self_collision` 本身只检验机器人自碰撞并输出标注 `offline_unverified/` 的文件夹，诚实反映“未检验对颌/牙面碰撞”；而 `full` 承诺了完整牙面与对颌避碰，必须保留双颌实测门槛。

## 兼容性与风险

- 既有双颌 session（如 `20261130_162655`）行为与所有现有测试 100% 兼容（`published_jaws=('mandibular', 'maxillary')`、`opposing_jaw_measured=True`）。
- 风险：`20261217_231538` 为全新实拍位姿，默认 [config/real_robot.json](../../../config/real_robot.json) 的三角度 `[6.37, 13.26, -0.4]°` 为旧批次仿真试验角，在 `20261217_231538` 新位姿下可能出现某档 IK 不可达或自碰撞失败——若发生将如实报告失败档位与原因，不自动换角或放宽限位。

## 实施步骤

1. 在 `perception/sessions/` 新增 `load_session_published_jaws` 并导出。
2. 更新 `planning/session.py`、`planning/__main__.py`、`pipeline/real_robot/sources.py`、`pipeline/real_robot/workflow.py` 支持单颌校验与 `full` 门禁。
3. 补充 `tests/test_perception_session.py` 与 `tests/test_real_robot_pipeline.py` 单颌回归测试并运行验证。
4. 从 `origin/wyh` 检出 `assets/perception/sessions/20261217_231538/` 与 `assets/calibration/ur7e_d405/20261217/`，运行 `python -m pipeline.real_robot assets/perception/sessions/20261217_231538 --offline-self-collision`，记录各档及总耗时并核验生成的 `offline_unverified/`。

## 验证与验收

- 单元测试覆盖：单颌 session 的 `load_session_published_jaws`、`build_session_simulation` / `rebuild_session_simulation`、`full` 模式明确拒绝、`self_collision` 模式正常通过。
- 实测运行 `assets/perception/sessions/20261217_231538 --offline-self-collision`，记录总耗时与 0/1/2/3 mm 各档规划、导出、打包耗时及点数/时长；如成功则验证 `offline_unverified/` 下双执行器离线 `inspect` 通过。
- 既有回归测试与 `git diff --check` 全部通过。

## 回退方式

撤回 `perception/sessions/`、`planning/session.py`、`planning/__main__.py`、`pipeline/real_robot/` 与测试文件的本次增量，删除本地检出的 `20261217` 资产目录即可完全恢复原状。

## 审核记录

- 2026-12-18：开发者在本会话审阅单颌 session 支持方案后明确回复“好的，批准”。批准范围为支持 `planning.session` 与 `pipeline.real_robot` 按 `planning_input_manifest.json` 实际发布的颌加载（单颌仅在 `self_collision`/`geometry_only` 放行，`full` 仍要求双颌），检出 `origin/wyh` 的 `20261217_231538` 与 `20261217` 标定并在 `--offline-self-collision` 下运行导出与耗时记录。
