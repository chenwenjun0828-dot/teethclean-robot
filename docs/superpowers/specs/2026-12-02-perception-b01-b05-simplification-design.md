# Perception B01–B05 实现整合与结构精简

- 状态：已实施并验证（全仓库保留原有 7 处接触断言失败）
- 日期：2026-12-02
- 问题与目标：保留提取、采集、配准、六区域构建、optical session 加载及 PreparedRegion 到规划/控制的主流程，统一重复基础实现，删除配准参数中转，统一区域准备与保存，复用相同曲线对象。
- 审核记录：本会话已向开发者提出 B01–B06 的具体整合表及职责边界；用户明确回复“除了b06 下次再确认 其余的都可以开始优化和实施”，批准 B01–B05。本文将该已批准设计落盘，细化实现与验证，不再重复申请相同范围批准。B06 明确排除。

## 范围与不变项

涉及 perception 基础 IO/折线读取、配准业务入口、区域构建/保存/连续曲线，以及根目录 tests 和对应说明。
不进行目录迁移、不合并不同算法、不修改 planning 算法、运行配置、正式资产和依赖。
不调整区域/配准阈值、单位、变换方向、来源与执行检查，也不退役人工配准、session 或旧产物加载。
不在本轮迁移 topology、planning_mode、fixed_roll_deg 等字段或旧参数兼容（B06）。
配准的报告 schema 和主流程顺序保持不变，不顺带扩大为此前 R07/R09/R12 的功能调整。

## 设计

### B01：基础读写统一

- `infrastructure/io.py` 提供唯一流式 file_hash、来源 fingerprint 与 JSON 写出核心。
  JSON 保留 UTF-8、缩进、不接受 NaN/Infinity，并支持原 regions.dump 的 NumPy/Path 转换。
- `regions.io` 继续导出既有名称，规划兼容导入不变；源数据、预测、注册线的字节哈希调用统一核心。
- Open3D/PIL 按函数需要加载，避免基础哈希、区域名称/源数据导入带入渲染与点云依赖。
- `infrastructure.polylines.read_xyz` 接受最小点数参数，配准 load_line_csv 复用它；
  配准允许至少 1 点、注册拓扑线至少 2 点的边界保留。不统一不同业务的错误/质量条件。
- 不以长期缓存代替来源检查；本轮主要收敛实现，不声称已消除所有重复哈希读取。

### B02：配准调用链缩短

- 将 `run_register(args)` 的业务实现直接归入现有 `register_capture(...)`。
- 删除 Namespace 包装及只供该包装调用的 run_register，保持 register_capture 参数、返回目录、
  自动/人工选择、默认值、选点、输出名称、报告和拒绝条件。
- CLI 仍只解析参数并调用业务函数；继续复用已有变换保存/叠加图能力，不增加调度框架。

### B03：区域准备统一

- 单区与批量入口共用内部请求准备：参数规范化、区域名称/重复/空列表检查、输入验证和一次预处理。
- 单区未给区域列表时使用 cfg.region；批量未给列表时仍选六区；显式空列表或重复区域提前拒绝。
- 共享已有逐区几何/参考构建，单区直接保存到指定目录，批量保留各区域子目录及总清单。
- 构建与写出分开；成功构建并校验后发布结果，不再在逐区算法函数内混入保存。
- 来源校验仍在构建期间及批次发布前进行；上颌 inner_left 已有覆盖率失败保持原样。

### B04：正式保存与诊断导出收敛

- `Geometry.save()` 仅写正式几何、牙面、标签数组；将逐牙 PLY/源面索引导出为独立方法。
- `PreparedRegion.save()` 保持独立单区域产物，可独立加载；批量写出共用私有保存实现，
  在批次 `shared/region_mesh.npz` 保存一份整颌网格，各区域以已有 artifact_paths 相对路径引用。
- 共享网格仍列入每区 files 指纹；既有加载器已经支持此布局，schema/version 不变。
- 正式必要文件包括 planning 使用的 tooth_face_ids.npy，继续保留；默认不再写 teeth/ 诊断目录。
  提供显式诊断导出方法及区域 CLI --diagnostics；批量诊断只在 shared/ 导出一次。
- planning 的既有 geometry.save() 调用自然复用正式保存逻辑，不修改其生产源码或几何算法。
- 旧独立/共享网格均继续加载；旧输出目录不批量改写。批量清单路径仍相对各自 manifest。

### B05：曲线实例复用

- 同一个 SweepPath 中，只有 knots 和 coefficients 完全相同的区间共用 BSpline 实例。
- 不同曲线仍各自创建，区间列表、法向、牙齿、参数和全部 record/JSON 字段保持不变。
- 缓存仅限一个 SweepPath 构造过程，不跨请求、不修改输入 record，不改变导数/采样/覆盖率。

## 选择依据与兼容性

推荐复用现有模块、对象及共享网格契约：改动集中、主流程不增加新层。
相比直接合并文件，收敛重复实现和出口能减少维护点；相比重新设计全部产物 schema，
本方案保留已有加载协议及 CLI 主命令，不需要迁移已发布 1130 包。

有意改变的外围行为：显式空/重复区域提前失败；新批量产物共享网格；默认省略逐牙诊断文件，
需要时显式导出。主流程及执行加载所需正式文件保留。私有 run_register 退役，仓库内没有其他调用方。
主要风险为基础 IO 引入重依赖、单/批量参数语义混淆、共享路径/指纹失效及曲线错误合并。

## 实施与验证

1. 已在仓库外保存当前代码/工作区、505 个正式资产哈希和双颌/session 数值基线。
2. 逐项实现 B01–B05，增补有行为意义的回归：哈希/JSON/CSV 边界；区域前置拒绝；
   单区独立保存、批量共享保存及换 CWD/搬移/篡改拒绝；显式诊断导出；同曲线复用与不同曲线隔离。
3. 使用改前/改后相同输入逐元素对照区域几何、lookup、连续位置/导数/法向、1130 发布链和场景记录。
   保留上颌 inner_left 既有覆盖率失败及原安全门槛。
4. 运行相关感知/配准/区域/session/pipeline 与下游契约回归，再执行根目录统一测试发现：
   `.\.venv\Scripts\python.exe -m unittest discover -s tests -t . -p 'test_*.py' -q`。
5. 验证 region/registration CLI help、pipeline dry-run、资产哈希、导入边界和 git diff --check。
   历史 7 处接触断言失败和自动配准曾出现的偶发失败如实区分，不调整测试预期掩盖失败。
6. 更新本方案验证记录及对应模块说明；核对最终差异，保留其他开发者并行的 planning 修改。

## 回退方式

按仓库外实施前快照逐文件撤回本轮修改，不执行全仓库 reset/clean；保留已有工作区差异、
资产与配置。新测试及必要说明随本轮改动撤回，临时诊断源码和日志只存仓库外。

## 实施与验收记录

2026-12-02 按本会话批准的 B01–B05 完成，无范围扩展：

- B01：perception 中只保留 infrastructure.io 的字节哈希实现；fingerprint、JSON 写出
  和 XYZ 读取共用核心。regions/planning 的既有导入名称保留；哈希/JSON 不加载 Open3D/Pillow。
- B02：register_capture 直接执行业务，删除 Namespace 和 run_register 中转。参数、
  返回目录、自动/人工算法、配准报告字段、毫米/世界米输出保留。
- B03：单区和批量入口共用请求准备及逐区构建。显式空/重复区域提前失败，非空输出
  在预处理前拒绝；保留 CLI 原有非空目录退出码 2。单区直接保存、批量子目录语义保留。
- B04：批量共享一份整颌网格；单区仍独立保存。Geometry.save 保留正式文件，逐牙诊断
  通过 export_tooth_meshes、diagnostics=True 或 CLI --diagnostics 显式输出；批量仅导出一次。
  批次发布前继续校验来源，未修改 PreparedRegion.load/load_from_manifest/validate 的 AST。
- B05：每个 SweepPath 复用完全相同的曲线实例，不改变 record/JSON，不合并不同系数曲线。
- B06：RegionConfig、SweepOptions、topology、规划元数据和旧参数兼容未改。
  主 workflow、session 加载器、自动配准、逐区几何算法和重预处理文件均与实施前字节相同。
  并行的 planning 参数、测试和文档修改保留，不归入本轮工作范围。

### 数值、兼容性和产物对照

- 仓库外使用相同输入独立运行改前/改后实现：1,571 个数组、126,774 个标量逐元素相同。
  包含双颌区域的几何/lookup/连续参考或原失败、1130 十二个区域、optical 链及场景记录。
- 上颌 inner_left 仍因 tooth 3 保留覆盖率不足而失败，未调整阈值；发布的 optical session 不受影响。
- 下颌六区、默认输出、不带 world_from_scan 的样例：实施前 223 个文件、53,322,192 字节、
  6 份 region_mesh、84 份逐牙 PLY；实施后 50 个文件、19,422,655 字节、
  1 份 region_mesh、默认无逐牙 PLY，空间减少约 63.6%。不推广为其他配置或全 pipeline 的固定比例。
- 实施前快照加载器成功读取新批次全部六区，证明已有共享网格协议可复用；
  同一份新产物由旧/新加载器读取时，36 个区间的 BSpline 实例分别为 36/6，保存记录不变。
- 独立保存、批量共享路径、重命名输出目录/换 CWD、共享网格篡改拒绝、显式诊断导出、
  保存期间来源变化阻止总清单发布均通过回归。
- 505 个正式资产文件的文件清单和 SHA-256 不变，无依赖和运行配置变动。

### 实际执行的验证

```powershell
$py = ".\.venv\Scripts\python.exe"
& $py -m unittest tests.test_perception_consolidation tests.test_perception_module_layout tests.test_perception_regions tests.test_pipeline_planning tests.test_global_registration -q
& $py -m unittest tests.test_perception_simplification tests.test_perception_module_layout tests.test_perception_session tests.test_registration_evaluation tests.test_global_rgbd tests.test_automatic_registration -q
& $py -m unittest tests.test_perception_simplification tests.test_perception_module_layout -q
& $py -m unittest discover -s tests -t . -p 'test_*.py' -q
& $py -m pipeline.run --params config/pipeline_outer_front.json --dry-run
& $py -m perception.regions --help
& $py -m perception.registration --help
git diff --check
```

- 两组相关回归分别 63、55 个通过；最终新增/导入检查 16 个通过，其中新增行为回归 13 个。
  包括保存人工标志点的配准入口、变换/报告/单位/指纹，以及 JSON/CSV 边界、流式哈希、
  输入拒绝、独立/共享保存、诊断 CLI 和曲线复用；既有模块轻量导入检查已加强。
- 全仓库首轮 705 个测试（跳过 1 个），只有原有 7 处接触断言失败。
  补齐 CLI 兼容回归后最终 706 个测试（跳过 1 个），仍只有相同 7 处失败，无新增失败。
  具体为 LoadedContactSupportRegressionTests 的 layer 115、463、810、1389、1736、1852
  邻域认证以及过量穿透的 contact_verified 断言；没有改碰撞或测试预期。本轮自动配准回归通过。
- dry-run、两组 CLI help、任务文件语法/空白及 git diff --check 均通过；
  复核本轮 21 个文件及最终工作区，未引入仓库内临时脚本或平行实现。

本轮未消除全部重复哈希读取，也未迁移 B06 或统一不同配准报告 schema。
历史接触失败仍未解决；本轮不构成实机或完整轨迹执行验收。
