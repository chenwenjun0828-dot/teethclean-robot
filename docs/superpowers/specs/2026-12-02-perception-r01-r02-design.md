# Perception R01 路径恢复修复与 R02 无用计算清理

- 状态：已实施并验证（全仓库保留原有 7 处接触断言失败）
- 日期：2026-12-02
- 问题与目标：修复 tracking 从磁盘恢复区域时的相对路径解析错误；删除不参与结果计算的最近面查询及未使用的采样间距字段，保持感知几何数值不变。
- 审核记录：用户提出“先帮我处理12”，随后明确指“R01 和 R02：修复路径解析，清理无用计算和字段”。提交本文供审核后，用户于本会话明确回复“确认”，批准本文范围及验收方式。

## 现状与问题证据

1. `perception/regions/result.py` 写出的总清单使用 `path_base: manifest`，区域条目形如
   `outer_front/perception_region.json`。`pipeline/tracking.py` 的磁盘恢复分支直接调用
   `PreparedRegion.load(manifest['regions'][name])`，按当前工作目录解析条目，而不是总清单目录。
   上轮已在仓库外复现错误；主 pipeline 传递内存对象时不进入此分支。
2. `perception/regions/frozen.py` 的 `build_regional_geometry()` 中，`nearest_mesh` 仅用于
   生成 `normals`，这个局部变量之后没有读取。实际逐牙平面仍使用预处理得到的 `face_normals`。
3. `perception/registration/paths.py` 的 `RegisteredPaths.sampling_spacing_m` 仅有定义，
   当前仓库内没有读取或显式传入；它不控制拟合、区域采样或规划采样。

## 范围与设计

### R01：复用唯一清单加载入口

- 保留 tracking 对总清单不存在的提前拒绝。
- 将磁盘分支自行读取 JSON、查询区域和直接加载条目的逻辑替换为
  `PreparedRegion.load_from_manifest(manifest_path, region)`。
- 由已有加载器统一检查 schema/module、区域存在性、`path_base`、产物指纹和来源指纹。
- 保留 tracking 随后的区域、颌、扫描一致性、相机位姿与规划/执行契约检查。
- 内存 `PreparedRegion` 和 `PerceptionResult` 两条分支不变；不新增另一套路径解析器。

### R02：移除无用工作

- 仅删除 `build_regional_geometry()` 中计算 `nearest_mesh` 和未使用的 `normals` 的两条语句。
- 保留源线到网格的 0.35 mm 距离门槛、牙齿分配查询、`face_normals`、逐牙平面与连续法向。
- 删除 `RegisteredPaths.sampling_spacing_m` 字段，不设置替代参数或兼容转发。
- 不改变真实采样参数、输入输出单位、变换方向、顺序、容差、覆盖率与来源校验。

主要实现文件为 `pipeline/tracking.py`、`perception/regions/frozen.py`、
`perception/registration/paths.py`。回归沿用根目录 `tests/`，优先扩展
`test_pipeline_planning.py` 与现有感知回归。必要时更新对应说明与现有清理清单。
不涉及 R03–R12、planning 姿态模式重构、真实采集评价、资产、运行配置或依赖。

## 选择依据

推荐调用现有 `load_from_manifest()`：已有相对路径、历史绝对路径和校验语义，维护一处即可。
备选是在 tracking 内手工拼接清单目录，改动虽小，但会重复路径及 schema 处理并遗漏后续校验，故不采用。
R02 直接删除无用语句和字段；保留空操作或弃用转发没有实际收益。

## 兼容性与风险

- 当前 manifest 相对路径恢复正确；已有历史绝对路径由原加载器继续处理。
- 非法 schema 和缺失区域统一使用原加载器的错误信息；内存分支原有错误信息保持不变。
- 删除字段有意收窄 Python 构造接口：仓库外若传入 `sampling_spacing_m`，需移除此参数。
  仓库内构造调用无需迁移；正式 JSON/NPZ 格式不变，不提供历史 Python pickle 兼容。
- 删除无用查询不应改变有效输入的几何输出；必须对照改前结果验证，不能只以进程成功作为依据。
- 保留工作区其他开发者及此前未提交修改；测试布局以当前根目录 `tests/` 为准。

## 实施步骤与验收

1. 批准后在仓库外保存相关文件快照与改前数值/工作区基线，复现磁盘恢复失败。
2. 用真实保存的区域产物补充跨模块回归：相对清单在其他 CWD 仍将正确区域传入规划；
   历史绝对路径可读；缺失区域、非法 schema、篡改产物/来源应在规划和控制前拒绝。
   仿真/规划执行边界使用现有 mock，不连接真实设备。
3. 修改 R01，运行上述回归，确认新增用例改前失败、改后通过。
4. 修改 R02，对照下颌六区及上颌可构建区域的曲线、切线、法向、牙齿分配、平面、
   lookup 和报告逐元素一致；上颌 `inner_left` 仍保留原覆盖率失败，不调整门槛。
5. 运行相关感知/配准/session、区域、pipeline 和契约回归；按影响范围运行
   `.\.venv\Scripts\python.exe -m unittest discover -s tests -t . -p 'test_*.py' -q`。
   保留并区分历史接触失败及已记录的配准偶发失败，不更改阈值或测试预期。
6. 运行 `.\.venv\Scripts\python.exe -m pipeline.run --params config/pipeline_outer_front.json --dry-run`、
   `git diff --check`，复核最终 `git status --short`、差异与正式资产未改。

## 回退方式

依据本轮仓库外快照，仅逐文件撤回本轮实现与新增回归，不执行全仓库 reset/clean。
保留其他工作区修改和正式资产；临时诊断源码与结果均放仓库外。

## 实施与验证记录

2026-12-02 按批准范围完成，未扩大到 R03–R12：

- `pipeline/tracking.py` 的磁盘恢复分支改用 `PreparedRegion.load_from_manifest()`；
  删除重复清单解析，保留清单不存在的提前拒绝及全部后续一致性检查。
- `perception/regions/frozen.py` 删除无用最近面查询及未读取的局部法向数组；
  表面距离、实际面法向、逐牙平面和连续法向逻辑保持不变。
- `perception/registration/paths.py` 删除未使用的 `sampling_spacing_m`；
  `perception/README.md` 说明入口和字段变化，现有清理清单同步更新 O03/K10 状态。
- `tests/test_pipeline_planning.py` 新增 `TrackingManifestTests`，原有测试类 AST 不变。
  使用实际 `PreparedRegion.save()` 生成的区域产物和隔离的来源副本，mock 规划/控制边界，
  不连接设备。覆盖其他 CWD 的相对路径、历史绝对路径、缺失清单/区域、非法 schema/module/path_base、
  产物与来源篡改。新增用例在修复前检出问题，修复后 7 个方法全部通过。

### 实际执行

```powershell
$py = ".\.venv\Scripts\python.exe"
& $py -m unittest tests.test_pipeline_planning.TrackingManifestTests -q
& $py -m unittest tests.test_pipeline_planning tests.test_perception_consolidation tests.test_perception_regions tests.test_perception_session tests.test_global_registration tests.test_global_rgbd tests.test_registration_evaluation tests.test_perception_frames tests.test_perception_module_layout tests.test_contracts -q
& $py -m unittest discover -s tests -t . -p 'test_*.py' -q
& $py -m pipeline.run --params config/pipeline_outer_front.json --dry-run
git diff --check
```

- 新增回归：7 个通过；相关回归：101 个通过（含新增 7 个）。
- 全仓库：691 个测试，跳过 1 个；只有先前已确认的 7 处接触断言失败。
  具体为 `LoadedContactSupportRegressionTests` 中 layer 115、463、810、1389、1736、1852
  的邻域认证，以及过量穿透用例的 `contact_verified` 断言；没有新增失败。
  本轮自动配准回归通过，未调整配准、接触或碰撞阈值。
- 改前/改后使用相同输入独立运行并逐元素对照：1,571 个数组、126,774 个标量完全相同。
  对照涵盖下颌六区、上颌各区的几何/lookup/连续参考或原失败、1130 十二个发布区域、
  双颌 optical 链及 session 场景记录。上颌 `inner_left` 继续报 tooth 3 覆盖率不足。
- 相同输入的改前快照及诊断源码、数值快照、测试日志均在仓库外任务临时目录。
  505 个正式资产文件的 SHA-256 未变；没有新增依赖或运行配置变动。
- dry-run、任务文件语法/空白检查、`git diff --check` 均通过；最终检查工作区和本轮差异，
  其他开发者及前几轮未提交修改保持原样。

没有偏离批准方案。全仓库历史接触失败仍未解决；本轮验证不代表完整轨迹或实机执行验收。
