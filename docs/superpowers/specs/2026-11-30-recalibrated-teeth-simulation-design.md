# 2026-11-30 新手眼批次接入与仿真牙齿位姿更新

- 状态：已实施；位姿、采集、预览与规划目录回归通过，既有工具/TCP 失败单列
- 日期：2026-11-30
- 需求范围：默认场景和 session 预览都更新；开发者在本会话审阅本方案后回复“实施”，批准按本方案执行。

## 问题与目标

远端 `wyh` 的提交 `489f064bf8d577d6b26af237067a88a945988cce` 包含新 session `20261130_162655`、手眼标签 `30`、原始 YAML 和重新标定交接文档。本地当前分支为 `cwj`，缓存的 `origin/wyh` 尚停在 `d0daf2f`。常规 Git 访问受本机失效代理和直连重置影响，已通过 GitHub API 固定到上述提交读取文件。

本批重新计算了拍摄关节 FK、手眼和双颌配准，不能只替换手眼 YAML，也不能沿用旧批次的 Base 点坐标。新包约 30.17 MB，双颌共 12 区，下颌 2711 点、上颌 1984 点。

当前 `perception/session.py` 硬编码旧版 `T_wrist3_color_frame_m.npy` 和 `T_color_frame_depth_optical_ros_convention_m.npy`，新包则直接发布 optical 链，且两颌区域都使用 `_rigid` 矩阵。现有实现不能直接更换 session 路径后使用。共享网格布局已由本地 `PreparedRegion.load` 支持，不需要另写加载器。

目标：默认 MuJoCo 场景和指定参数启动的 session 预览使用新批次独立双颌位姿，保留来源检查、旧 session 显式加载能力和现有执行限制。

## 调查证据

1. 在仓库外临时目录读取了远端清单、双颌 `_rigid` 矩阵、链上 4 个矩阵及区域元数据；下载的矩阵文件已校验 Git blob SHA。两颌组合链经最近正交投影后与发布矩阵最大元素差分别为 `8.88e-16`、`5.00e-16`。
2. 下颌区域引用的扫描、预测及三个源路径输入与本地 SHA-256 一致；上颌扫描和预测一致，但本地缺少 `assets/regional_paths/maxillary/`。依赖必须按指纹补齐，不能取消检查。
3. 用当前工作区实际 MuJoCo 模型求得 `T_world_controller_base`，新口扫原点位置如下，单位 m：

   | 颌 | X | Y | Z |
   | --- | ---: | ---: | ---: |
   | 下颌 | 1.260393167955 | -0.683438294028 | 0.917653776165 |
   | 上颌 | 1.266902667621 | -0.684113867087 | 0.944216626357 |

   这些是口扫坐标原点，不是牙冠中心或 TCP；完整姿态以 `.npy` 为准。当前默认两颌原点均为 `[0.303957707326, -1.315007576439, 1.248000638011] m`，需更新平移和旋转。
4. 当前基线运行 `python -m unittest tests.test_perception_session -q`：16 项中 15 项通过，1 项失败。失败是 `test_optical_scene_places_teeth_below_tcp_and_keeps_capture_joints` 的旧批次 TCP 高度断言，实际 `-90.294121887 mm`、期望 `-91.064 mm`，差约 `0.770 mm`。本次开始前工具模型和 TCP 已有工作区修改；本方案不以修改该期望值掩盖基线失败。
5. 以上为实施前调查快照。实施后已完成新包下载、来源核验和本机验证，实际结果见[接入记录](../../integration/2026-11-30-recalibrated-teeth-simulation.md)；交接文档中的上游验收不作为本次本机验证结果。

## 范围与职责

- 定向引入上述提交的 `assets/perception/sessions/20261130_162655/`、`assets/calibration/ur7e_d405/20261130/`、`config/ur7e_realsense_handeyecalibration_eye_on_hand.yaml`、`docs/integration/2026-11-30-recalibration-handoff.md`。
- 补齐 `assets/regional_paths/maxillary/` 的必要源文件和说明；检查新包全部依赖，其他已存在且指纹一致的扫描、分割、拓扑和源线直接复用。若发现其他源资产不一致或缺失，列明后重新审核扩大部分。
- `perception/session.py` 负责区分旧 stream 帧链和本批显式 optical 帧链，核验矩阵、来源与区域坐标，不重新拟合曲线。
- `planning/session.py` 复用现有基座适配与双颌放置；仅在新帧状态和保存/重建兼容性确有需要时调整记录，不复制感知算法。
- `assets/simulation/dental_static_component.xml` 更新独立双颌基准位姿；`assets/simulation/scene_ur7e_dental.xml` 同步虚拟采集相机视角。
- `config/planning_pose_angles.json` 改为新 session 双颌预览参数；`config/planning_session_optical_preview.json` 改为新 session，并使用独立输出目录。更新 `perception/session.py` 的默认 session 常量及必要说明。
- 测试归入已有 `tests/test_perception_session.py` 和必要的现有规划/场景测试；增加简短本次验收记录，补充仿真资产及预览入口说明。
- 不合并整个 `wyh` 分支；不引入该分支无关的力控或主流程变化。保留已有未提交的工具网格、机器人 XML、硬件执行、轨迹、文档和其他文件修改。共享文档需要追加时仅作局部编辑。
- 不调整工具 TCP、机器人安装位姿、控制和碰撞策略、运动学、曲线、裁剪、速度或任何执行就绪阈值。

## 设计

### 数据与帧链

矩阵约定为 `p_parent = R @ p_child + t`。口扫原始几何为 mm；米制矩阵只作用于转换为 m 的点。已经发布的 Base 点不能再次乘 scan-to-Base 矩阵。

本批使用：

```text
T_controller_base_scan =
  T_controller_base_wrist3_nominal_m
  @ T_wrist3_color_optical_m
  @ T_color_optical_depth_optical_m
  @ T_depth_optical_scan_m

T_world_controller_base = T_world_ur_base @ Rz(pi)
T_world_scan = T_world_controller_base @ T_controller_base_scan_rigid
```

本批 optical 文件是发布链本身，不能套用旧包的 stream-to-optical 替换逻辑。按清单中完整且已核验的矩阵组识别布局；缺一部分、混合新旧布局或来源不一致时失败。两颌统一读取发布的 `_rigid` 版本，并核对原始组合链的正交投影；保留归档中的微量归一化记录。

旧 session 保持原 `declared` / `color_optical` 行为。新 session 的 `color_optical` 直接使用归档 optical 链；显式 `declared` 表示采用此新包实际声明的 optical 链，记录两种请求对应的真实帧含义。不得为新包虚构不存在的 stream 链。保存和重建检查应能区别旧包的解释假设与新包的显式 optical 发布格式，且继续保留现场 TF 未独立核实的来源限制。

### 默认静态场景与 session 一致

按当前 `robot_mount` 与实际 `ur_base` 求解世界坐标，不凭 XML 中 mount 旋转猜测控制器轴方向。将 `teeth_root` 设为下颌世界姿态，下颌局部姿态为单位阵，上颌局部姿态为 `inverse(T_world_lower) @ T_world_upper`。保留牙椅和机器人的姿态。默认 `JAW.opening_deg=0` 表示本批测得的相对姿态；显式模拟张口仍是合成覆盖，不代表另一组实测。Session 继续拒绝额外张口覆盖。

默认场景是本批位姿在当前安装基座下的静态快照；session 加载仍通过既有权威函数动态计算。用回归测试检查 XML 快照与 session 推导相同，防止两套数值漂移，不新增另一套运行时变换算法。

牙模移动后旧 `global_dental_camera` 将看向空处。为维持现有仿真 RGB-D 输入能力，用 `T_new_world_lower @ inverse(T_old_world_lower)` 同步变换该虚拟相机的位置和方向，保持其相对于下颌的视角、原 FOV 和采集参数。它是仿真采集相机，不把这个位姿声明为实测 D405 安装标定。实际采集帧、SDK 外参与手眼仍来自 session 归档。验证两颌可见性和深度有效点；不能靠关闭 ROI 或放宽筛选掩盖失败。

### 预览入口与追溯

新预览参数显式设置 `perception_session`、`session_camera_frame=color_optical`、`jaw=mandibular`、`region=outer_front`、`model_scope=both`，移除与 session 互斥的 `perception_result`、`jaw_opening_deg`。复用既有姿态和规划服务，不自动提交规划。Session 入口恢复新关节角 `[-72.78, -111.37, -101.82, -30.36, 134.63, -144.64] deg`；默认静态模型保留现有机器人 home。

新 YAML、矩阵和资产保留远端原始字节。清单和归档指纹原样核验；若需要将原始 YAML 在 `config/` 中按字节保存，可为该文件补充精确的 `.gitattributes -text` 规则。旧批次保留，相关入口标明其仅供追溯。所有新报告继续保留 `robot_execution_allowed=false` 和区域边界未批准状态。

## 选择依据与备选

1. **推荐：定向引入 + 兼容加载器 + 更新默认场景与预览。** 满足已确认范围，复用现有模块，保留工作区改动，能够核验数据来源。
2. 只更新 session 预览：改动较少，但不满足开发者已选定的默认场景同步范围。
3. 整体合并 `wyh`：会引入无关感知/力控变化，并与当前工作区产生更大交叠，本次不采用。

## 兼容性与风险

- 默认场景改变后，旧规划及当前工作区已有轨迹不能作为新场景的有效轨迹继续使用；来源/场景校验仍应拒绝不匹配，不改写其报告。
- 新数据只确定牙模相对当前仿真控制器基座的位置，不包含真实世界中机器人安装点的测量，也不标定 TCP。
- 新上颌 ROI 仅覆盖前牙唇侧，远端定位不确定度较大；原手眼现场 TF 和新标定精度未独立验证。低 ICP RMSE 和链一致性不能替代这些验证。
- 默认虚拟相机随下颌移动是保持合成采集可用的场景调整；需单独说明其仿真属性。
- 现有测试可能硬编码旧场景位置；仅在它确实验证被批准改变的默认行为时更新为来源推导的不变量。上面的既有 TCP 高度失败单独记录，不通过放宽阈值消除。
- 新加载逻辑若需要改变既有保存契约的语义，必须显式记录可判别版本并提供旧记录重建回归；不接受静默重解释旧结果。

## 实施步骤

1. 固定远端提交，下载并逐字节核验新包、标定、交接文档和上颌必要源依赖；记录引入文件，不覆盖已有修改。
2. 在 perception session 适配层实现新旧链布局判别和来源核验；以两颌 12 区数据与旧批次回归检查加载结果。
3. 验证 planning session 的场景构建、保存/重建和预览复用；按需补充最小记录兼容改动。
4. 根据权威变换更新静态双颌和虚拟相机，调整新 session 参数入口，更新说明。
5. 完成针对性回归、静态/动态位姿对照、离屏截图与输入检查；交付实际结果及限制。

## 验证与验收

- 新包所有清单来源和 `PreparedRegion` 依赖 SHA-256 匹配；12 区可加载，上下颌点数分别为 2711 / 1984，源局部曲线未重拟合。
- 对两颌独立复算 optical 链；核对 CSV / NPZ / 局部曲线变换后的点和法向，沿用既有相应数值公差。
- 新 session 与原生 MJCF / `create_simulation` 在默认零张口下的两颌世界姿态差不超过 `1e-8`；session 拍摄关节角与归档一致。渲染总览与牙齿近景，核对独立双颌姿态、路径贴合和视野。
- 虚拟相机离屏采集应有有效牙颌点，并满足既有深度与 ROI 输入要求；补充记录有效点、图像与遮挡情况，不宣称完成配准精度或完整规划验收。
- 损坏指纹、缺矩阵、混合布局、变更基座/链和旧输出重放均有拒绝或兼容回归；不能绕过碰撞或来源检查。
- 拟运行：`python -m unittest tests.test_perception_session planning.test_pose_angles planning.test_interactive_planning planning.test_view tests.test_planning_parameters -q`，按影响补充场景/相机测试，以及 `python -m unittest discover -s planning -t . -p 'test_*.py' -q`、`python -m pipeline.run --params config/pipeline_outer_front.json --dry-run`、`git diff --check`。使用 `.venv/Scripts/python.exe`，完整记录实际命令和结果。
- 已知基线失败单列；其他新增失败必须调查，不将其归为“历史问题”后忽略。预览、dry-run 和位姿核对通过只证明此次场景/输入接入，不等于完整避碰、动力学、力控或真机执行验收。

## 回退方式

仅撤回本次针对加载器、静态场景、相机、参数和说明的编辑，删除本次新增且确认归属的导入文件；不使用整仓库 reset/clean，不回滚已有工具或硬件改动。旧 session 和旧结果保留。运行产物写入全新的 `outputs/recalibration_20261130_simulation_<run>/`；一次性诊断和下载暂存位于仓库外。

## 审核记录

- 批准依据：2026-11-30，本会话开发者在方案交付后明确回复“实施”；批准本方案列出的定向数据引入、加载兼容、默认双颌与虚拟相机更新、预览参数和验证范围。
- 已确认偏好：默认场景和 session 预览都更新（本会话选择）。
- 实施补充：为保持新包说明链接可读，额外原样引入其引用的两份上游文档；为兼容本批关节记录，按已声明单位将度转换为弧度，并核对 FK。两者均在必要文档/输入适配范围内，未改变算法策略或保护。最终根目录回归的 10 个失败断言已在仓库外旧场景对照中复现，详见接入记录。
