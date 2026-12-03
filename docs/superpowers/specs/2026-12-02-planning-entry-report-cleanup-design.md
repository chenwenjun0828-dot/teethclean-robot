# Planning 几何导出入口与报告组装精简

- 状态：已实施，验证记录见末尾
- 日期：2026-12-02
- 需求依据：开发者认可保留 tools、明确几何导出参数和减少重复报告组装的建议，并要求按此精简。本文补充具体参数名、调用方迁移及等价验收范围，尚待书面方案审核。

## 问题与目标

当前 `--geometry-only` 仅导出感知几何，不运行 IK；`--check-mode geometry_only` 则运行姿态、连续 IK、时序和运动审计，但不检查碰撞和动力学。两个相近名称对应不同阶段边界，容易误用。

`planning/pipeline.py` 在请求和几何导出报告中重复组装配置元数据，并在 `plan_sweep` 返回后再次赋值已由该阶段确定的张口角、检查模式和碰撞启用标志。目标是明确入口含义、减少确定冗余的组装，保持路径、姿态、IK、时序及验证行为等价。

`planning/tools/` 实际包含圆轨迹实验和两个浏览器回归工具；现有包说明未准确覆盖用途，缺少集中说明。

## 范围

- 生产代码：`planning/__main__.py`、`planning/pipeline.py`、`planning/motion_planning/continuous.py`、`planning/visualization/planning_jobs.py`。
- 配置与调用方：`config/planning_session_optical_preview.json`、`planning/tools/check_interactive_planning.cjs`，以及引用改名参数的根目录测试。
- 文档：根 README、Planning README/ARCHITECTURE、相关 config/查看器说明；新增简短的 `planning/tools/README.md`，更正 tools 包说明。
- 保留 tools 目录和三个工具的现有命令；不迁移到 infrastructure，不修改圆轨迹算法或浏览器验证行为。
- 不修改姿态算法、三种姿态模式、碰撞/接触约束、速率限值、历史轨迹读取、来源指纹、报告格式或执行门禁；不删除其他兼容参数，不迁移测试或新增依赖。

## 设计

### 1. 几何导出入口使用一个明确名称

| 层级 | 当前名称 | 新名称 |
| --- | --- | --- |
| Planning CLI | `--geometry-only` / `--no-geometry-only` | `--export-geometry-only` / `--no-export-geometry-only` |
| 运行参数 JSON | `geometry_only` | `export_geometry_only` |
| `planning.pipeline.run` 的第四个形参 | `geometry_only=False` | `export_geometry_only=False` |

参数默认值、形参顺序、返回四元组及提前返回位置不变；导出分支仍在机器人创建、姿态搜索之前停止。与 `--execute`、`--check-mode geometry_only` 的互斥检查保留，仅更新参数名称和错误文案。

新请求直接收窄到新名称，不保留旧别名或归一化层。旧 CLI/JSON 名称由既有 argparse/未知键检查拒绝；旧 Python 关键字调用不再受支持。仓库内全部有效调用方、配置、查看器配置导出和浏览器断言同步迁移。位置实参仍表达相同的几何导出行为。

以下名称与行为保持原样：

- `check_mode='geometry_only'` 及 `Config.geometry_only`：仍表示跳过碰撞的可达性规划。
- 已保存报告的 `status='geometry_only'` 和 `status='geometry_only_verified'`：不改 schema，不修改回放读取逻辑。
- 控制模块中 `allow_geometry_only` 等名称：属于其他契约，不在本次改名范围。
- 历史 outputs、集成交接、已发布轨迹及历史 specs：不改写；重新运行历史任务参数时，仅在新参数文件中把顶层 `geometry_only` 键改为 `export_geometry_only`，不能修改 `check_mode` 的值代替迁移。

### 2. 局部合并报告组装，不新增抽象模块

在 `planning.pipeline.run` 内一次构造局部公共元数据：`planner`、`region`、`planning_mode`、`check_mode`、`config`、`jaw_opening_deg` 和现有 `motion_description()` 字段。请求和仅几何导出报告分别展开它，再增加各自专属字段；几何副本继续记录完全相同的配置内容。公共对象只读使用，不把可变请求/报告整体共享。

`plan_sweep` 继续负责其独立阶段报告。删除其返回后 `planning.pipeline.run` 对 `jaw_opening_deg`、`check_mode`、`collision_checking_enabled` 的三处相同赋值；删除 `motion_planning.continuous` 末尾失败分支对初始化后未改变的 `collision_checking_enabled` 再次赋值。

保留 `collision_queries` 在规划后和验证后的更新，因为计数会变化；保留接触策略的专属碰撞方法描述、Session 元数据、来源指纹和现有阶段状态保存。不同报告中的同名字段如果用于独立追溯，继续保留，不因去重删除数据。报告字段、值、失败状态、写入阶段及返回结构均不变。

### 3. tools 保持上层工具职责

新增说明列出：

- `circle_trajectory.py`：自由空间 TCP 圆轨迹生成、仿真验证和 JSON 导出；命令及输出目录要求引用现有文档。
- `check_pose_angles.cjs`：查看器控件、渲染、导出及布局检查。
- `check_interactive_planning.cjs`：任务提交、参数快照、取消及结果展示检查，可选完整规划。

注明浏览器工具需要先启动查看器和安装 Playwright，输出保存到 outputs 的新目录；这些是可复用开发工具，不进入洁牙主链。仅更正 `__init__.py` 的说明，不增加转发入口。

### 输入输出与单位

继续消费 `PreparedRegion`，输出既有 `Trajectory` 和报告；扫描毫米、世界位置米、用户姿态角度、关节弧度、时间秒的约定及坐标变换方向不变。

## 选择依据

选择直接改名并迁移已知调用方，同时做局部去重：可以消除歧义，避免留下双入口，符合本次精简目标。

仅补充旧参数说明虽无兼容成本，但保留名称歧义；增加新名并兼容旧别名会增加入口；把工具或报告组装整体迁入 infrastructure 则扩大基础层职责。本次均不采用。

## 兼容性与风险

本次明确改变新请求的 CLI/JSON 名称和 Python 关键字名称，仓库外脚本需要按表迁移；完整 pipeline 的参数与主链入口不变，交互查看器启动方式不变，页面导出的参数键更新。

报告重构风险是公共字典污染、遗漏阶段字段或错误删除动态更新。通过完整字段对比以及导出提前返回、失败分支和可达性门禁回归验证；不通过删除断言、放宽保护或伪造报告通过。

工作区已有大量其他修改，实施前记录本次文件基线，仅修改上述局部区域。

## 实施步骤

1. 记录工作区和待改源码基线，扫描新请求、Python 调用及当前文档中的旧入口引用。
2. 迁移 Planning CLI、Python 形参、预览配置和查看器生成配置；更新调用方与错误提示。
3. 局部合并公共元数据并删除四处确定重复的字段赋值，保留实际算法与阶段状态写入。
4. 更新现有行为回归及 tools 说明，核对历史记录没有被批量替换。
5. 运行相关回归、主流程 dry-run 和差异检查，记录结果及未完成项。

## 验证与验收

- CLI/JSON：新开关及否定开关可用；JSON 与显式 CLI 的覆盖顺序不变；旧名称被拒绝。`check_mode=geometry_only` 保持原意义。
- 提前返回：几何导出不创建机器人、不进入 IK/时序/碰撞/动力学，返回无轨迹且不可执行；新参数与执行/可达性检查的冲突仍被拒绝。
- 三模式行为：相关姿态、进退场、时序和验证测试无新增失败。对隔离的既有 Planning 集成夹具比较改前/改后的 request、report 和返回结构，覆盖几何导出、full/geometry_only/self_collision 规划以及规划失败；只规范化临时路径与墙钟耗时，字段和值应相同。
- 交互任务：配置导出使用 `export_geometry_only=false`，仍调用同一 CLI，执行门禁和结果汇总不变。浏览器脚本断言同步更新，未实际运行浏览器时明确说明。
- 建议回归：`tests.test_planning_parameters`、`tests.test_geometry_only`、`tests.test_perception_regions`、`tests.test_perception_session`、`tests.test_interactive_planning`、`tests.test_motion_modes`、`tests.test_phase_speed`、`tests.test_planning`、`tests.test_pipeline_planning`；再按影响范围运行其余 Planning 测试。
- 使用项目虚拟环境运行当前 `pipeline_outer_front.json` 和 `planning_session_optical_preview.json` 的 dry-run、Planning `--help`，以及 `git diff --check`。
- 不自动驱动真机、不覆盖既有产物。继承的接触或配准失败单独记录，不将本次入口和报告等价验证当作全区域或实机验收。

## 回退方式

按本次实施前基线撤回改名和局部报告重构，恢复相应配置/调用方；仅撤回本任务的差异，不使用整仓 reset/clean，不覆盖已有修改，不改变历史产物。

## 审核记录

- 2026-12-02，本会话负责开发者在收到本方案路径与兼容性说明后明确回复“批准”。批准范围为本文入口改名、旧名称停止接受、局部报告精简和 tools 说明；按上述步骤实施，不扩大范围。

## 实施与验证记录

- 完成 CLI、JSON 和 Python 关键字改名，迁移 Session 预览配置、查看器任务配置、浏览器断言与仓库内有效调用方。旧 CLI/JSON 新请求被拒绝；历史报告状态、`check_mode=geometry_only` 及控制模块相关参数保持原样。
- 合并 `planning.pipeline.run` 内的公共元数据，配置只序列化一次；几何与报告分别复制配置字典，保留返回对象之间的独立性。删除四处确定重复的字段赋值，保留变化中的查询计数、来源检查与阶段状态保存。
- tools 三个工具留在原目录，新增 tools/README.md，更正包说明并同步当前目录/入口说明。没有新增依赖、转发模块或仓库内临时脚本。
- 改前选定 9 个模块的 140 项测试全部通过。改后选定 26 个 Planning/感知交接/主流程测试模块，共 291 项全部通过，无失败、错误或跳过；另对配置副本隔离行为单项复跑通过。
- 新增两项长期回归覆盖新参数的 CLI/JSON 覆盖顺序和旧名称拒绝；扩展原有用例检查导出提前返回、执行/检查模式冲突及配置副本独立性。张口角回归改用真实运动阶段生成失败报告，避免依靠不完整阶段替身验证已删除的重复赋值。
- 在仓库外隔离对比改前/改后：三种姿态模式，每种覆盖几何导出，以及 full/geometry_only/self_collision 下的失败与返回轨迹编排，共 21 组。request、geometry、阶段报告及返回结构逐字段相同，仅规范化临时路径与墙钟耗时；变化中的碰撞查询计数也符合预期。该对比使用 IK 失败注入和模拟验证阶段，不作为真实完整规划或动力学验收。
- 姿态搜索、基础能力及其余运动模块共 28 个 Python 模块 AST 无变化；运动编排模块 AST 仅移除了方案约定的一处重复字段赋值。
- 当前 pipeline_outer_front.json 与 planning_session_optical_preview.json 的 dry-run 均通过，Planning --help 显示新开关，两份浏览器检查脚本的 Node.js 语法检查通过，git diff --check 通过。
- 未实际运行 Playwright 浏览器回归、全仓全部测试、新的全场景动力学规划或真机执行；上述局部回归不替代这些验收。既有混合工作区修改均保留，实现差异留在工作区。
- 与批准方案无范围差异；实施步骤和验证记录集中在本方案，不另建重复计划或总结文档。
