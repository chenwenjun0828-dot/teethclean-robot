# Pipeline 未使用代码与旧参数清理

- 状态：待审核
- 日期：2026-12-03
- 问题与目标：移除未接入生产调用链的实现及只能取固定值的旧参数，保持当前有效 Pipeline 输入的阶段顺序、感知/规划/控制结果、报告和执行门禁等价。

## 现状与证据

- 基线提交：`1b10702`。开始检查时只有未跟踪的 `.codex-ppt/`，保留该本地工作区，不纳入本任务。
- `pipeline/stages/` 的源码已删除，只剩本地 Python 缓存；`pipeline/tools/` 只有包说明和缓存，未发现模块调用。
- `PipelineReport` 仅被 `tests/test_contracts.py` 的序列化用例引用，实际报告由 `run.py` 的字典生成。`OutputPolicy` 的两个计算属性也仅被测试引用，构造器与互斥校验仍在生产使用。
- `oral.write_builtin_assets()` 未发现调用；`_numbers()` 和 XML 导入仅服务于该函数。默认写入旧的 `models/`，现有运行时通过 `MouthOpening` 更新模型。
- `simulation.draw_tcp_axes()` 未发现调用；同文件 `add_trajectory_line()` 仍用于多个查看器，需要保留。
- `path_index`、`collision_mode`、`record_gif` 在 `run_pipeline` 与 `run_tracking` 间传递，实际只允许 `0`、`mesh`、`False`；CLI 已不暴露这些选项。
- `run_tracking.prediction_dir` 只赋值给随后不再读取的 `inputs.prediction`；感知入口与 `run_pipeline.prediction_dir` 仍在使用。
- 现有 6 个模块的 60 项基线测试通过：contracts、pipeline_parameters、pipeline_planning、mouth_opening、jaw_opening、oral_settings。

## 删除范围

| 文件/位置 | 操作 |
| --- | --- |
| `pipeline/tools/__init__.py` | 删除空包说明；清理该目录已确认的本地缓存 |
| `pipeline/stages/` | 仅清理已确认的本地缓存与空目录，Git 中已无源码 |
| `pipeline/contracts.py` | 删除 `PipelineReport`、专属 `SCHEMA_VERSION`、无用导入及 `OutputPolicy.writes_files/executes_algorithms`；保留 `OutputPolicy` 及互斥校验 |
| `pipeline/oral.py` | 删除 `write_builtin_assets`、`_numbers` 和 `xml.etree.ElementTree` 导入 |
| `pipeline/simulation.py` | 删除 `draw_tcp_axes` |
| `pipeline/run.py`、`pipeline/tracking.py` | 删除三个旧参数、透传及退役分支；保留当前固定策略 |
| `pipeline/tracking.py` | 删除 `prediction_dir` 参数与无效赋值 |
| 根目录相关测试及 Pipeline 文档 | 迁移调用与参数说明，移除仅测试被删实现的用例，保留并增强行为回归 |

本次不修改 `no-output` 的递归结构，不整理重计时报告字段，不搬迁目录，不删除其他参数，不修改模型、正式输入、配置默认值、依赖或算法。

## 设计与接口迁移

### 防止位置参数错位

旧参数位于参数列表中间，直接删去后继续接受任意位置参数，会把旧的路径编号、碰撞模式等值绑定到其他字段。因此将稳定前缀后的配置参数改为仅关键字形式：

```python
run_pipeline(jaw='mandibular', scan=None, config_path=None, output_dir=None,
             *, offset_mm=1.5, speed_mm_s=15., headless=False, ...)
run_tracking(registration_dir, jaw='mandibular',
             *, offset_mm=1.5, speed_mm_s=15., headless=False, output_dir=None, ...)
```

其余保留参数的名称、默认值和含义不变。`main()` 和 `run_pipeline()` 到 tracking 的两处长位置调用改为具名传递；临时输出分支仅移除旧参数透传，不改变生命周期。引用参数位置的测试改为检验对应的具名值和实际报告行为。

仓库外 Python 调用方需要删除 `path_index=0`、`collision_mode='mesh'`、`record_gif=False`，并将稳定前缀后的有效选项写为关键字。tracking 调用还需移除无效的 `prediction_dir`。不保留忽略旧参数的兼容包装；旧关键字或过多位置参数由 Python 明确拒绝，不能静默重解释。

CLI、参数文件格式、Pipeline 主命令与交互查看器启动方式不变；`region` 继续选区域，`check_mode` 继续选择既有检查范围，GIF 等展示操作继续由查看器提供。

### 固定策略和报告保持等价

固定网格策略不再作为参数传递。已有报告的 `collision_mode` 继续写入 `mesh`，`dental_collision_enabled` 保持有效旧输入下的值；`dental_collision_validated` 使用等价的检查模式与完成状态条件。不得删除碰撞实现、间隙检查、来源核验或执行就绪检查。

`OutputPolicy` 继续拒绝同时开启 `no_output` 与 `dry_run`。删除的是未使用的报告数据类，而不是 `pipeline_report.json`。报告字段与保存阶段、失败状态和异常后的报告保存均保留。

感知仍输出 `PreparedRegion`，tracking 仍核验扫描来源和相机位姿，Planning 仍负责姿态、IK、时序及审计，Control 仍仅按既有门禁执行。扫描毫米、世界位置米、关节弧度、用户角度为度、时间秒的约定不变。

## 选择依据

采用直接删除死代码并收窄旧接口，能减少维护路径，并通过具名参数阻止错位。仅删除函数而保留旧参数会留下无用入口；保留兼容包装会继续增加接口数量；同步重构临时输出或报告格式会扩大风险。本次均不采用。

## 实施步骤

1. 确认审核后工作区状态，以基线提交保留修改前实现和验证参照。
2. 删除无生产调用的实现、专属导入与空包；清理缓存前核实绝对路径在本仓库指定目录内，发现新内容则保留并检查。
3. 删除旧参数，迁移两处生产位置调用、临时分支透传及相关测试。报告中的固定网格元数据按原值保留。
4. 更新当前 Pipeline 接口说明；历史方案、交接和 outputs 不批量改写。
5. 运行行为回归和改前/改后等价对比，记录结果与限制。

## 验证与验收

- 引用扫描确认被删实现无剩余生产导入；新签名不再接受旧关键字或会错位的位置调用。新增回归确认拒绝发生在创建输出、加载场景和执行之前。
- 保留输出策略互斥、输入无效时提前失败、扫描与相机来源校验、连续沿线契约、非完整检查不可执行等回归。只移除独立测试已删除数据类的用例，不放宽安全断言。
- 对既有隔离夹具，比较基线与改后在三种姿态模式、full/geometry_only、持久/临时输出、默认/指定时长下的阶段调用与报告；仅归一化临时路径和墙钟耗时。参数布局的迁移以实参绑定后的有效配置比较，报告字段和值必须一致。该夹具对比不是实际动力学验收。
- 核心姿态、IK、碰撞、时序和控制模块应无实现差异；`oral.py` 和 `simulation.py` 保留实现的 AST 应一致。
- 运行上列 60 项所对应的保留测试，补充 `tests.test_geometry_only`、`tests.test_region_pose`、`tests.test_phase_speed`、`tests.test_planning_parameters`、`tests.test_perception_regions`、相关 Planning/控制交接回归。检查 `tests.test_automatic_registration` 的位置调用断言迁移；若真实配准测试出现既有波动，如实记录，不降低阈值。
- 使用项目虚拟环境运行 `python -m pipeline.run --params config/pipeline_outer_front.json --dry-run`、Pipeline 两个模块入口的 `--help`、当前 Session 规划配置 dry-run 及 `git diff --check`。
- 不连接真实机器人，不覆盖已有输出。未运行全场景仿真或实机时明确说明；不能以 dry-run 或模拟夹具证明完整轨迹可执行。

## 风险与回退

风险主要是删除中间形参后的调用错位、误删共享能力、报告中遗漏固定元数据。通过具名调用、旧接口拒绝、引用扫描、保留 AST 对比及完整报告对比控制。外部旧 Python 接口按上文迁移，不能承诺其原样兼容。

失败时只撤回本任务修改和空包删除，保留其他工作区内容；不使用整仓 reset/clean，不更改历史输入与产物。本地 Python 缓存无需恢复。

## 审核记录

- 开发者已要求清除未使用程序与参数，并强调 Pipeline 不受影响。本文首次具体化参数位置安全迁移、报告保留和验收范围，状态仍为待审核。
- 当前仅完成检查和方案；未修改核心实现或正式配置。
