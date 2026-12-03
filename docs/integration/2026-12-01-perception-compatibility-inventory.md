# Perception 后续优化与兼容定义清单

日期：2026-12-01。依据当前代码、配置、已发布 session 及文件读取结果。

P01–P07 已按本会话批准范围清理，见
[清理方案与验证](../superpowers/specs/2026-12-01-perception-unused-code-cleanup-design.md)。
K01、K03、K04、K06、K07、K09、O01、O02、O03、O04 已按本会话批准范围实施。
O05 的哈希内核已统一；重复读取次数的进一步优化及其余条目仍按下文区分。
“当前默认”指现有配置/入口，不推断现场实际运行命令或实机验收。

具体设计、兼容退役与验收见
[本轮整合方案与验证](../superpowers/specs/2026-12-01-perception-consolidation-design.md)。
2026-12-02 更新已完成条目的现状，其他条目暂缓。模块归类及导入迁移见
[目录调整方案与验证](../superpowers/specs/2026-12-02-perception-module-layout-design.md)。
独立 D405 采集与固定外置标定的退役见
[退役范围与验证](../superpowers/specs/2026-12-02-retire-real-camera-tools-design.md)。
R01（tracking 磁盘恢复统一使用清单加载器）与 R02（删除无用最近面查询和采样字段）
按后续批准范围实施，见 [R01/R02 方案与验证](../superpowers/specs/2026-12-02-perception-r01-r02-design.md)。
B01–B05 的基础 IO、配准中转、区域准备/保存及曲线复用整合见
[结构精简方案与验证](../superpowers/specs/2026-12-02-perception-b01-b05-simplification-design.md)。
B06 的配置职责和历史字段兼容仍待下次确认。

## 当前三条使用路径

| 路径 | 实现与输出 | 当前证据 |
| --- | --- | --- |
| 已发布 session → 规划 | `sessions/loader.py` 加载 `PreparedRegion`、拍摄关节与标定链；`planning/session.py` 放置双颌 | 查看器配置和 optical preview 配置均指定 `20261130_162655` / `color_optical` |
| 仿真端到端 | `workflow.py` 提取、采集、配准，再准备六区域 | `pipeline_outer_front.json` 选择 automatic；这条流程不等同于 session 回放 |
| 通用离线点云配准 | `python -m perception.registration --scan ... --camera ...` | 保留独立点云入口和评价函数；D405 采集及固定外置标定已退役 |

## 兼容定义与实际使用

### K01：已完成，只保留 1130 显式 optical 链

- `perception/sessions/loader.py` 与 `planning/session.py` 只接受显式发布的 optical 链，
  API/CLI 的 `color_optical` 用法保留；`declared`、旧 stream-frame 包、旧解释版本与
  无版本回放明确拒绝。历史资产保留，需使用 optical 包重新导出，不能改标签继续回放。
- SDK 原始外参、完整未混合布局、发布矩阵、来源指纹、拍摄关节与双颌回放校验保留。
- 当前配置仍为 `20261130_162655`；新实现支持同一发布格式的其他日期包。
- 双颌链、十二个已发布区域和仿真记录与改前 optical 数值逐元素相同，未验证现场 TF 或实机。

### K02：拍摄关节的度/弧度双输入

- 位置：`perception/sessions/loader.py:35`。
- 旧包同时保存 `joint_positions_deg`、`joint_positions_rad`；新包只保存度。
- 当前逻辑优先读取已给出的弧度，否则度转弧度；两者同时存在时校验一致性，
  并与 `fk_report.json` 核对。内部交给规划的是 rad。
- 待决定：未来发布统一保存哪种格式。不能直接删除“只有度”的分支，它用于当前新包。

### K03：已完成，刚体校验共享一份实现

- 权威实现为 `perception/infrastructure/transforms.py`；`frames` 只转发相机容差，`regions.io` 导入区域默认值。
- 旋转/行列式 atol 分别保留 `1e-6` 和 `1e-8` 两组参数；底行 atol=`1e-8`、rtol=`1e-5`，
  不改变原有接受边界，也不在校验时修正矩阵。公开导入及原有参数名称保留。

### K04：已完成，区域名称与顺序只定义一次

- 唯一元组位于 `perception/regions/names.py`。
- `regions.config`、`regions.sources`、`sessions.loader` 导入同一对象；原有名称、顺序和公开导入路径保留。

### K05：权威实现与 planning 的兼容导入

- `planning/infrastructure/io.py` 从 `perception.regions.io` 转发
  `Inputs`、`dump`、`fingerprint`、`validate_transform` 等。
- `planning/config.py` 从 `perception.regions.config` 导入 `SweepOptions` 和 `REGIONS`。
- 这些是同一个对象的多个导入路径，不是复制的实现，当前 planning 仍大量使用旧路径。
- 待决定：是否逐步迁移调用方。单独删除转发会破坏导入，收益也小于清理重复算法。

### K06：已完成批量共享网格，保留单区独立布局

- `PreparedRegion.save()` 和 `prepare_region(..., output=...)` 保留独立 `region_mesh.npz`。
- `prepare_regions(..., output=...)` 在 `shared/region_mesh.npz` 写一份网格，
  各区使用 `artifact_paths.region_mesh.npz` 相对路径并保存共享文件的哈希。
- `PreparedRegion.load()` 同时支持 manifest 中的
  `artifact_paths.region_mesh.npz` 指向共享文件。
- 实际读取确认：两个已发布 session 的区域都使用 `../../shared/region_mesh.npz`。
  因而“共享”并不是旧代码；当前发布数据正在使用它，而通用保存器仍写独立副本。
- 本轮已验证实施前加载器能读取新批次的全部六区；旧独立/共享产物继续可读。

### K07：已完成，新区域产物统一 manifest 相对路径

- 总清单、单区域清单和 `geometry.json` 新写出路径统一相对于各自清单，并声明
  `path_base='manifest'`；内存中的解析路径不被保存操作修改。
- 规划执行加载器按几何清单目录解析来源后核对哈希。换工作目录、输入与产物整体搬移、
  篡改来源/产物的检查已覆盖；跨 Windows 卷无法表达相对路径时明确拒绝。
- 历史绝对路径输出仍可读；不批量改写归档或改变未标记历史相对路径的含义。

### K08：自动/人工配准与不同默认值

- `registration_workflow.resolve_registration_method` 在配置也未声明时默认 manual。
- `config/global_camera_registration.json`：manual。
- `config/pipeline_outer_front.json`：automatic，覆盖上述全局配置。
- 独立真实相机配置已随采集分支退役；当前仿真与通用配准的两种算法继续保留。
- 自动使用 FPFH/RANSAC/ICP；人工使用选点/已保存标志点初值与粗细 ICP，参数组也不同。
- 待决定：是否保留人工基线，是否统一各入口默认值。它们是两种实际功能，
  不是两个可以无条件互换的实现。

### K09：已完成，退役固定外置相机工具，保留 optical session

- 独立 `real.py`、`acquisition/`、`perception/calibration/`、空 `tools/` 缓存目录及专属
  配置、SDK 安装入口和使用指南已删除。旧固定外置标定参数明确拒绝，不再输出该分支的 Base 坐标。
- 当前 `20261130_162655` session 使用拍摄机器人位姿、wrist3 到彩色光学帧的手眼矩阵、
  SDK 光学外参、scan 配准矩阵；`sessions/loader.py` 读取并审计已有结果，不是同一个标定求解器。
- `assets/calibration/` 与所有 session 资产保留；通用配准、采集文件加载和误差评价保留。
  1130 来源数据和标定链不因删除算法目录而被删除或替换。

### K10：保留但不参与当前几何构建的字段

- `RegisteredPaths.sampling_spacing_m`：已按 R02 删除；它原来没有读取点，也不控制实际采样。
- `Inputs.topology` / `perception.regions --topology`：输入、保存和加载契约仍携带；
  当前 `frozen.build_regional_geometry` 不读取它来生成区域曲线。
  `workflow` 自身读取提取拓扑构建注册路径的行为仍存在，不能整项一并删除。
- `RegionConfig.planning_mode`、`SweepOptions.fixed_roll_deg`：对区域位置曲线不直接建模，
  但会保存到参考/报告，并由下游契约核对；不属于可以直接删除的无用字段。
- 待决定：先移除单纯未读取字段，再设计几何配置与规划元数据的职责划分。

### K11：旧参数读取兼容

- `SweepOptions.from_saved()` 忽略 `roll_step_deg`、`max_trim_mm`、`trim_step_mm`、
  `max_bridge_mm`、`principal_min_mm`；遇到非空 `roll_policy` 或缺失有效固定 roll 时拒绝。
- 这些不是仍在运行的自适应裁剪/补桥算法，而是旧记录的兼容读取与拒绝规则。
- 待决定：是否继续读历史计划。删除忽略规则会让一部分旧记录直接因未知字段失败，
  应显式定义退役范围，不新增回退算法。

### K12：文档描述的另一套入口在当前源码中不存在

- `docs/integration/perception-workflow-and-principles.md` 描述
  `perception.real manual --picker legacy`、`perception.acquisition.camera_extrinsics`、
  `perception.coordinate_conversion.*`、`registration/manual_real.py` 和
  `legacy_landmark_picker.py`。
- 调查时仓库就没有上述模块/命令；独立 real CLI 后续也已按用户决定整条退役。
- 实际人工选点从 `algorithms.pick_landmark_pairs` 调用
  `landmark_picker.pick_pairs` / `PairedLandmarkWindow`。
  `landmark_selection.PairSelection` 是配对状态逻辑，不是另一种选点器。
- 该文档为任务前已有的未跟踪文件，本轮未修改。
- 待决定：这些入口是否来自另一个版本或外部采集工程；据此修正文档或另行设计引入，
  不能将文档中的能力当作当前可删除的实现。

## 后续优化候选

| 编号 | 证据与改进方向 | 验收重点 |
| --- | --- | --- |
| O01（原 P08，已完成） | `regions/preprocessing.py` 在一次调用内共用扫描/预测、实例清理、面几何和查询结构；各区分别拟合和构建连续线 | 1571 个改前/改后数组完全一致；重预处理各一次，无跨调用缓存；上颌 inner_left 原有覆盖率失败保留 |
| O02（原 P09，B04 已完成） | 批次共享整颌网格；默认只写正式产物，逐牙网格/源面列表通过 diagnostics 显式导出，批次仅导出一次 | 下颌六区默认样例从 223 文件/53,322,192 字节降至 50 文件/19,422,655 字节；独立保存、旧加载器、共享指纹/路径检查通过 |
| O03（已完成，R02） | 删除 `frozen.py` 中只用于未读取 `normals` 的最近面查询；保留 `source_distances` 表面距离门槛与实际使用的面法向 | 双颌区域与 1130 session 数值逐元素相同；上颌 inner_left 既有覆盖率失败保留 |
| O04（原 P12，已完成） | 模块归类时分离为 `simulation/camera.py`、`registration/config.py`、`infrastructure/io.py`，函数实现不变 | 通用 IO 不加载渲染模块；纯数学、区域名称、配置与源数据可独立导入 |
| O05（B01 内核已统一） | perception 字节哈希统一到 infrastructure.io.file_hash；fingerprint 保留路径语义，regions.io 导出旧公共名称；JSON/XYZ 读写也已共享 | 流式哈希、NumPy/Path JSON、CSV 点数边界与轻量导入通过；未引入跨调用缓存，重复校验次数的进一步收窄仍待单独设计 |

## 建议决策顺序

1. K01 已完成；K02 仍待选择今后的关节记录格式。
2. K06/K07 已完成：批量共享网格、单区独立布局和 manifest 相对路径。
3. K09 已退役固定外置相机工具；K08/K12 的其他配准与历史说明问题留待后续选择。
4. K03/K04/O01–O04 已完成，O05 的基础实现已统一；K05/K10 的其余字段/K11 及重复校验次数优化留待后续选择和设计。
