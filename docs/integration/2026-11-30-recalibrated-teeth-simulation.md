# 2026-11-30 新标定批次的仿真接入验证

- 方案：[已审核设计](../superpowers/specs/2026-11-30-recalibrated-teeth-simulation-design.md)。开发者在本会话明确回复“实施”。
- 来源：`wyh` 提交 `489f064bf8d577d6b26af237067a88a945988cce`，session `20261130_162655`，手眼 `30`。
- 结果：本地默认 MuJoCo 双颌与新 session 位姿一致，预览入口、几何导出及回放可用。本次不进行完整轨迹规划、动力学、力控或真机执行验收。

## 数据与实现

定向引入新 session、日期标定归档、原始 YAML、本批交接说明及必需的上颌区域源数据，共 183 个文件、30,240,669 字节；另补入上游交接说明引用的两份文档。185 个文件均核验 Git blob SHA 并保留原始字节；新 session 清单的 61 个 SHA-256 指纹全部匹配。未合并 `wyh` 的其他代码。

`perception/session.py` 识别完整且未混用的 stream / optical 文件布局。本批直接核验发布 optical 链和 SDK 外参，两颌使用 `_rigid` 矩阵，不再次进行 optical 转换。旧 session 保留其原解释；新包保存版本 `session_published_optical_chain_v1`，回放拒绝换用旧解释版本、改变的基座、双颌变换或来源指纹。

本批 `robot_joint_observation.json` 仅有角度值，加载时转为 rad 并与 `fk_report.json` 交叉核对。12 区全部可加载，点数为下颌 2711、上颌 1984；局部曲线没有重拟合，已发布的 Base 点、法向和切向保持原值。

`assets/simulation/dental_static_component.xml` 保留下颌世界姿态与上颌独立相对姿态；`scene_ur7e_dental.xml` 中的虚拟采集相机按下颌位姿差同步移动，保持原相对视角和 FOV。相机是合成采集视角，不代表 D405 实测安装位姿。机器人安装位置、工具模型、TCP、控制器和保护阈值均未由本任务调整；已有工作区修改保留。资产总清单仅局部更新本任务改动的三个已有场景/说明条目。

## 位姿和可见性

| 项目 | 下颌 | 上颌 |
| --- | --- | --- |
| 口扫原点世界位置，m | `[1.260393167955, -0.683438294028, 0.917653776165]` | `[1.266902667621, -0.684113867087, 0.944216626357]` |
| 默认场景与 session 推导姿态最大元素差 | `1.9984e-15` | `1.9984e-15` |
| 虚拟采集有效点 | 68,730 | 82,968 |
| 有效点深度范围，m | 0.155194–0.219153 | 0.143905–0.202565 |

以上位置是口扫坐标原点，不是牙冠中心或 TCP。默认机器人 home 与 session 拍摄关节姿态下的采集均通过原 40–300 mm 筛选。默认零张口表示本批测得的双颌关系，显式张口是合成覆盖；session 继续拒绝额外张口覆盖。

两颌的 scan frame 不同，沿用原有 `save_capture(..., jaw='both')` 拒绝混用保护，采集和配准应分别指定颌。根目录 RGB-D 回归现分别检查两颌保存、重新加载和防篡改，并检查合并保存被拒绝，未修改采集实现。

已检查总览、双颌近景及虚拟采集图；近景的青色/橙色线分别是两颌 `outer_front` 路径。实际 HTTP 页面和 `/api/scene` 返回新 session、有效双颌网格及六个下颌区域，各区姿态预览均保持 `execution_ready=false`。

## 运行入口与实际验证

从项目根目录运行：

```powershell
$py = '.\.venv\Scripts\python.exe'
& $py -m planning.visualization.pose_angles --params config/planning_pose_angles.json

# 重复运行导出时必须另选一个新的空目录
& $py -m planning --params config/planning_session_optical_preview.json `
  --out outputs/recalibration_20261130_simulation_01/geometry_preview
& $py -m planning.view --plan outputs/recalibration_20261130_simulation_01/geometry_preview --paused
```

预览参数已切换到本批并显示双颌，恢复拍摄关节角。原生 XML 保留机器人 home。上述持久化几何导出已通过实际 `load_scene` 重建；它没有进行 IK、碰撞或动力学验收。

| 实际检查 | 结果 |
| --- | --- |
| `python -m unittest tests.test_perception_session.RecalibratedSessionTests -q` | 新批次 7 项通过 |
| `python -m unittest discover -s planning -t . -p 'test_*.py' -q` | 146 项通过 |
| `python -m unittest discover -s tests -p 'test_*.py' -q` | 493 项，10 个失败断言、1 项跳过；见下文基线对照 |
| 缺失数据隔离测试、预览参数传递测试 | 两项单独验证通过；也已纳入上述最终根目录回归 |
| `python -m pipeline.run --params config/pipeline_outer_front.json --dry-run` | 输入和配置检查通过，不代表可执行 |
| 独立矩阵链、12 区来源、原生 XML / session 位姿、离屏采集、HTTP 页面、几何导出重建 | 通过 |
| `git diff --check` | 通过 |

根目录回归尚未全绿。剩余失败涉及旧工具/TCP 的既有断言：旧 session 相对 TCP 高度、旧工具 TCP 位置、6 个旧接触邻域子测试、旧穿透证明以及工具工作面数量。在仓库外用 `git show f76e512:assets/simulation/<文件>` 恢复本次修改前的场景及牙模 XML，保留本次之前已有的工具资产，对照运行 7 项相关测试，复现相同的 10 个失败断言、0 个错误。未放宽这些断言或任何保护。原先假定上颌数据缺失的测试，已改成临时空目录，继续验证缺失输入在仿真前被拒绝。

## 产物与边界

本次产物位于 `outputs/recalibration_20261130_simulation_01/`：

- `verification.json`：双颌完整世界姿态、误差、有效点和深度。
- `session_scene.json`、`geometry_preview/`：保存的来源、帧版本及几何预览。
- `session_overview.png`、`teeth_paths_closeup.png`、`default_global_camera.png`、`capture_joints_global_camera.png`：已检查的渲染。
- `capture_mandibular/`、`capture_maxillary/`：独立保存的仿真 RGB-D 输入。
- `preview_http.json`、`imported_upstream_files.json`：实际 HTTP 结果和逐文件来源核验。
- `root_regression.log`、`original_scene_baseline.log`：最终全量回归与旧场景对照。首次运行记录另存 `root_regression_initial.log`。

一次性下载和诊断代码置于仓库外，未加入生产调用链；未新增依赖。本次在 `cwj` 工作区实施，未切换或整体合并分支，未推送 GitHub。

旧 `20261113_220209` 和旧轨迹只供追溯，使用新场景必须重新规划验收。新上颌远端几何、手眼现场 TF、标称运动学和手抄关节角仍保留[感知交接](2026-11-30-recalibration-handoff.md)的限制。所有本批输入及报告保留 `robot_execution_allowed=false`。
