# Perception 未使用代码清理（P01–P07）

- 状态：已按批准范围完成；相关回归存在一项清理前已复现的失败，详见下文。
- 日期：2026-12-01。

## 问题与目标

当前感知流程使用 `workflow.PerceptionResult` 和 `regions.PreparedRegion`。
另有未接入流程的结果类、三个只保留导出声明的逐牙算法、旧导入入口和空工具包。
本次仅清理上一轮清单 P01–P07，保持现用采集、配准、分割预测清理、区域构建及 session 行为。

## 范围与设计

| 编号 | 批准内容 |
| --- | --- |
| P01 | 删除 `perception/contracts.py`；删除 `tests/test_contracts.py` 中仅验证该旧类的测试及无用导入 |
| P02 | 删除 `monotone_assignment` 及其包导出 |
| P03 | 删除 `propagate_on_tooth_surface` 及其包导出 |
| P04 | 删除 `principal_arc` 及其包导出；移除随之失效的 `dijkstra` 导入 |
| P05 | 删除旧兼容模块 `perception/tooth_instances.py` |
| P06 | 删除 `gingival_line.resample_path`，保留同文件实际使用的拓扑与变换函数 |
| P07 | 删除只有说明性 `__init__.py` 的 `perception/tools` 源码占位 |

同步修改感知及分割模块文档，使其描述现有预测校验、实例清理和六区域构建。
不删除 planning/control 结果类及测试；不修改 `RegisteredPaths.sampling_spacing_m`。
P08 之后的性能、文件布局、参数和兼容策略优化仅调查，不实施。

## 选择依据与兼容性

重新检索仓库内调用和导出后再删除，避免新增替代实现。
被删除名称不再支持导入；仓库外若曾使用，需停止使用这些已退出主链的接口。
本次不为这些名称新增兼容壳。现用 `PreparedRegion`、报告、配置、单位、坐标系及指纹格式不变。
风险主要是漏检动态或仓库外调用；通过引用检查、相关回归及下游消费检查降低风险。

## 实施步骤

1. 记录原工作区状态及本次文件的仓库外快照，运行现有相关回归建立基线。
2. 精确删除 P01–P07，清理导出和失效说明，保留其他开发者已有修改。
3. 重跑相同回归（测试数因 P01 减少一项），检查下游、CLI、dry-run 和差异。
4. 另外记录兼容定义、当前默认值、现有数据使用情况及待开发者决定项。

## 验证与验收

- 基线/清理后：`python -m unittest tests.test_contracts tests.test_perception_regions tests.test_perception_session tests.test_modular_pipeline -q`。
- 补充感知与下游回归按实际影响选择，测试使用临时输出与模拟输入，不连接真实设备。
- `python -m pipeline.run --params config/pipeline_outer_front.json --dry-run`。
- `git diff --check`，并核对新增、删除和原有修改。
- 删除名称在现行源码中无残留导入；保留的分割算法函数体不变。
- 已有失败如实记录，不调整坐标、资产或测试预期掩盖失败。
- 不以 dry-run 或静态清理声明完成碰撞、动力学或实机验收。

## 回退方式

只恢复本次涉及文件的任务前快照或撤回本次补丁；不使用全仓库重置。
任务前快照位于仓库外的系统临时目录，正式资产与已有输出未改动。

## 审核记录

上一轮已向开发者列明 P01–P07 的具体文件、函数、删除理由及相关测试处理。
本轮开发者明确回复：“你列的p01-p07我觉得都没有问题，先把这些没用的代码清理了”。
该批准对应上表范围；本文将已批准清单落盘，不将其扩展为其他重构授权。

## 验证记录

- P01–P07 已完成：删除三个源码文件、四个未调用函数、相关导出与一个旧结果类专属测试，更新三份说明。其余规划/控制结果类与测试未动。
- 清理前同组回归：46 项，45 项通过、1 项失败；清理后：45 项，44 项通过、同一项失败。减少的一项为获批删除的旧感知结果类往返测试。
- 既有失败：`tests.test_perception_session.PerceptionSessionTests.test_optical_scene_places_teeth_below_tcp_and_keeps_capture_joints`。同一旧 session 场景检查中，实际高度差 `-49.63916230691356 mm`，预期 `-91.064 mm`（容差 `0.02 mm`）；前后数值相同。本次未修改 session 实现、模型或该测试。
- 补充回归 115 项全部通过，实际命令：

  ```powershell
  .\.venv\Scripts\python.exe -m unittest tests.test_global_rgbd tests.test_global_registration tests.test_automatic_registration tests.test_real_registration tests.test_color_cleanup tests.test_outer_surface tests.test_perception_frames tests.test_pipeline_parameters tests.test_planning_parameters planning.test_sweep planning.test_planning planning.test_region_pose -q
  ```

- pipeline 示例 dry-run 通过；只说明输入与参数检查，不作为轨迹可执行验收。
- 独立分割 CLI 校验下颌预测通过：234706 个面、15 个非背景实例、概率数组形状 `[234706, 19]`；`perception.real --help` 正常，未连接相机或机器人。
- 删除名称的源码残留引用检查通过。对 `algorithm.py` 与 `gingival_line.py` 中全部保留函数/类执行任务前后 AST 对比，一致。
- 对 perception、tests、planning、pipeline、control、config 的任务前文件字节哈希比对，差异仅限本次十个批准文件；包括任务前已有 `perception/session.py` 改动在内的其他文件保持不变。
- `git diff --check` 通过；未新增依赖、一次性测试源码或修改正式输入。
- 清理后回归日志保存于仓库外本任务临时目录：`after-core-regression.log`、`supplemental-regression.log`。未新建无用途的正式运行输出。
- 后续兼容定义调查单独记录于 [兼容与优化清单](../../integration/2026-12-01-perception-compatibility-inventory.md)，未实施其中变更。
