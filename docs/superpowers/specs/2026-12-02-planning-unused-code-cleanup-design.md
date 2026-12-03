# Planning 冗余实现清理与兼容入口盘点

- 状态：已实施，回归通过
- 日期：2026-12-02
- 问题与目标：移除仓库内无生产调用的旧规划实现及不可达控制流，保留现有规划结果、诊断、执行门槛和仍在使用的入口；交付剩余兼容入口及优化顺序。
- 审核记录：负责本次任务的用户在本会话阅读方案后于 2026-12-02 明确回复“批准”。批准范围为本文第 3 节的冗余实现和相关测试清理；第 8、9 节仅盘点，本次不实施兼容收窄或功能优化。

## 1. 调查现状与工作区边界

已阅读根目录 README、docs/PROJECT_STRUCTURE.md、planning 的 README/ARCHITECTURE、pose_search 和 motion_planning 的模块说明，并复核当前调用关系。以工作区实际代码为准，历史方案不作为当前验收依据。

当前工作区已有大量跨模块修改。拟修改的 infrastructure/transfer.py、pose_search/continuous.py、motion_planning/continuous.py，以及 tests/test_contracts.py、tests/test_geometry_only.py、tests/test_planning_v2.py 均有开发者未提交修改。实施必须先重新读取差异，只对本文列出的符号和控制流做增量补丁，不重置、恢复整文件或覆盖其他改动。批准后如这些位置又出现交叠改动，先重新核对再下补丁。

前一轮只读分析已运行：planning 测试 188 项通过；几何模式、可达性、参数及契约相关测试 67 项通过；planning 的 git diff --check 通过。这是清理前基线，不是清理后结果。

## 2. 方案选择

1. **推荐：删除明确闲置实现，保留活跃兼容入口。** 影响范围可核对，可用现有行为测试验证；本次采用。
2. 同时收窄 CLI、Python 导出和旧产物读取。需要迁移力控及其他调用方、明确旧产物支持范围，会扩大兼容性影响；另立方案。
3. 同时重构模块依赖并增加缓存。涉及职责迁移、候选生成和计算复用，需要独立等价性及性能验收；另立方案。

## 3. 本次删除与修改范围

| 文件 | 精确范围与处理 | 依据与保留项 |
| --- | --- | --- |
| planning/infrastructure/poses.py | 删除旧 AXIS_CONVENTION、plane_angle、tool_rotation、constraint_errors；修正模块说明 | 旧函数在仓库内无生产调用；保留 unit、TCP_FRAME_ID，当前姿态使用 pose_search.constraints |
| planning/infrastructure/transfer.py | 删除 _edge_valid、search_transfer；修正模块说明 | 前者仅测试引用，后者仅测试调用或 mock；保留 straight_tcp_motion、initial_approach、final_retreat 的签名、行为及返回字段 |
| planning/contracts.py | 删除整文件 | PlanningResult 及其专用序列化仅被 tests/test_contracts.py 使用；实际链路不使用此类 |
| planning/pose_search/continuous.py | 删除 candidate_nodes 循环结束后的不可达 if rejected 分支；删除未使用的 pose_at 导入 | 空候选层已当场抛出 SweepFailure；保留异常 reason、layer、rejected_samples 的形状和含义 |
| planning/motion_planning/continuous.py | 展开仅有一个候选的 candidates/for 控制流；保留一次 attempt 与原异常处理 | 本阶段只消费感知的固定裁剪，不再尝试多组裁剪；不得引入新候选或改变失败策略 |
| tests/test_contracts.py | 删除 PlanningResult 导入和仅验证该类的测试，清理因此失用的导入 | 保留 ControlReport、OutputPolicy、PipelineReport 测试；不调整其他模块契约 |
| tests/test_geometry_only.py | 删除 _edge_valid 导入及专属测试 | 保留真实进出场在 geometry_only 下不查询碰撞的行为测试 |
| tests/test_planning_v2.py | 删除仅验证 search_transfer 绕障算法的测试 | 保留碰撞、IK、轨迹与控制行为测试 |
| tests/test_planning_reachability.py | 删除对 search_transfer 的 mock 和 assert_not_called | 保留直线连接被阻挡时必须失败的断言，不因旧函数退役取消失败回归 |
| planning/README.md、planning/ARCHITECTURE.md | 必要时同步增加简短退役说明 | 不搬迁目录、不改入口示例或当前数据约定 |

仅清理以上删除直接导致的未使用导入；不全库自动修复，不移除重导出符号。

展开单候选控制流时必须保持：attempts 含一次实际尝试，sweep_candidate_1.json 的输出时点和内容、pose_* 导出、sweep_reference.json、transfer_reference.json、request/report 字段及失败状态保持原语义；固定路径构建失败与 SweepFailure/ValueError 仍按原路径记录。成功候选、轨迹和审计算法均不变。

## 4. 设计、接口与兼容性

仍使用 PreparedRegion -> pose_search -> motion_planning -> Trajectory 的链路。长度、角度、时间及坐标系约定不变：扫描为 mm，世界位置为 m，关节为 rad，CLI 姿态为 deg，时间为 s；变换方向与现有契约一致。

删除将明确终止仓库内未使用的 Python 符号：planning.contracts.PlanningResult、infrastructure.poses 的旧姿态函数/常量、infrastructure.transfer 的旧搜索函数。仓库外脚本无法通过本次检索证明不存在；若开发者仍有此类调用，应在批准前指出。旧姿态调用应迁移到当前三角度姿态契约；RRT 搜索没有等价的当前区域规划入口，不能伪装成直线连接的别名；PlanningResult 也不提供并行替代类。

以下内容不在本次修改范围：算法策略、默认参数、运动限制、duration 行为、接触策略、碰撞/力控保护、来源指纹、执行许可、当前 CLI、轨迹版本和 schema、模型与标定数据、依赖、硬件和感知实现。保留 initial_approach/final_retreat 的 outward_normal 参数与历史返回字段，后续统一评估兼容性。

## 5. 实施步骤

1. 获得针对本文范围的明确批准，记录批准依据；复核工作区交叠差异。
2. 删除闲置符号和专属测试，保留实际行为回归；再次扫描引用。
3. 删除不可达分支并展开单候选控制流；检查成功/失败报告与产物路径。
4. 同步必要文档，运行下列回归，核对差异、未跟踪文件和依赖。
5. 交付准确的删除范围、测试结果、剩余兼容入口与优化清单；不把减少的退役测试数描述为测试能力增强。

## 6. 验证与验收

批准后使用项目虚拟环境从根目录运行：

```powershell
$py = ".\.venv\Scripts\python.exe"
& $py -B -m unittest discover -s planning -t . -p 'test_*.py' -q
& $py -B -m unittest tests.test_geometry_only tests.test_planning_v2 tests.test_planning_reachability tests.test_planning_parameters tests.test_contracts -q
& $py -B -m pipeline.run --params config/pipeline_outer_front.json --dry-run
git diff --check
```

通过条件：

- 已退役符号在活跃源码和测试中无遗留 import、调用或 mock；方案和历史文档的文字记录不算失效引用。
- 现存行为测试通过；删除的专属测试明确逐项报告。若现有测试未覆盖控制流展开后的报告失败状态，仅补充能检出行为变化的回归，不测试源码形状。
- 原参考路径、姿态语义、IK 周回表示、返程选择、速度限制及验收门槛不变。报告单次 attempt 和已有诊断产物保持可供当前消费者读取。
- geometry_only/self_collision 的部分验证结果仍不可作为完整执行许可；阻挡的直线连接仍明确失败。
- 无新增依赖、临时代码、正式输入改动；测试使用现有隔离输入输出，不连接或驱动真实机器人。

dry-run 仅用于入口/参数回归，不作为碰撞或动力学验收。全仓 diff 检查若命中其他开发者已有问题，应单独列明，不清理无关差异。未重新运行的完整仿真、其他区域和实机验证如实注明。

## 7. 回退方式

修改前将本次涉及文件的当前内容在仓库外任务临时目录保存，仅作为短期回退依据，不进入源码和版本控制。撤回时仅反向应用本次补丁；若文件有新交叠修改，人工逐段恢复本次改动，不使用 git reset 或 git restore 丢弃已有工作区内容。正式输入、历史产物与其他开发者文件不作修改；任务结束只清理本任务创建的临时文件。

## 8. 删除完成后仍需评估的兼容入口（本次不实施收窄）

| 类别 | 当前入口/消费者 | 建议收窄方向 |
| --- | --- | --- |
| 六个命令转发 | planning.view、preview、sweep_preview、segment_map、retime、execute；README 和配置使用这些入口 | 保留为公开 CLI；库代码直接依赖职责模块，避免持续增加转发的 Python 符号 |
| execute 的 Python 重导出 | control/force/force_trajectory.py 从 planning.execute 导入 load_verified；planning/test_motion_modes.py 导入 validate_motion_config | 先迁移到 motion_planning.execution，再决定是否移除这些重导出；CLI main 仍可保留 |
| retime 的 Python 重导出 | planning/test_local_speed.py 从 planning.retime 导入 run | 迁移库调用/测试至 motion_planning.timing 后再收窄 |
| 旧参数 | 隐藏的 simple_angles_deg、Config.simple_angle_deg/simple_angle2_deg、resolve_simple_angles；parse_parameters 已拒绝旧 CLI/JSON 参数，pipeline Python API 仍传递 | 区分新请求与旧产物读取，优先从新 API 移除无实际作用的两角度参数；单独决定旧配置读取规则 |
| 角度别名与单值选项 | --tilt-deg/--angle-deg、--tilt-azimuth-deg/--azimuth-deg、--fixed-roll-deg/--flip-deg、仅 local 的 --speed-profile | 推荐 pose_angles_deg 为主入口；其他入口先盘点 config 和脚本，再制定弃用/迁移策略 |
| 只保留调用形状的参数 | initial_approach/final_retreat 的 outward_normal、retreat_mm、representative_source 的 options、simple.target_at 的 roll_deg | 原子迁移所有仓内调用和测试；保存字段与函数参数分开处理，不一并删旧产物解释 |
| 旧轨迹 | legacy_trajectory.ConstantTCPTrace、Trajectory.load、LEGACY_TIMING_METHOD | 当前仍参与旧轨迹读取。若只保留当前格式，先确认历史产物用途；保留时隔离为读取层，不能加载时悄悄修改运动 |
| 保存配置兼容 | Config.from_saved、SweepOptions.from_saved、缺省碰撞间隙/接触策略、旧 schema/绝对路径 | 明确最低支持版本；不得因删除默认值或版本分支而改变历史安全语义 |
| perception 重导出 | planning.infrastructure.io、planning.config 的 Inputs/序列化/区域参数重导出 | 内部逐步直接引用权威模块；verify_fingerprints 是实际逻辑，不能当空包装删除 |
| 近似命名的检查入口 | --geometry-only 与 --check-mode geometry_only | 一个只导几何，一个继续 IK/轨迹而不验碰撞；先改善命名/帮助，再决定别名兼容期限 |

## 9. 后续优化优先级（本次不实施）

1. 参数构造与 duration 行为：首次规划入口会因传入 duration 自动提高运动限制，重计时保留原限制。统一构造并显式表达运动策略，需单独审核行为范围。
2. 模块依赖：移除 audit 的反向转发、transfer/free_motion 双向依赖，解决 timing 对 visualization.view.load_scene 的依赖；按职责整理 simple，不大规模搬迁目录。
3. 场景恢复：提取 execution/view/planning_results 实际重复的 scene/session 元数据恢复，执行许可与预览验证保持各自明确。
4. 性能：先测量 IK、FK、limits、图搜索与缓存占用；复用同姿态解析分支、simple 探测点 IK、同状态 FK 和只读轨迹统计。保留候选顺序、去重容差、周回表示和全部独立验收。
5. 配置边界：将感知预处理参数显式转换为 RegionConfig，逐步收窄规划 Config；现有 raw-input CLI 的预处理调用必须一并迁移。

## 10. 方案自检

- 删除列表与兼容收窄/性能优化明确分开，本轮不扩大实施范围。
- 没有把“无仓内生产调用”表述为“无任何外部依赖”。
- 保留的报告产物、异常语义和测试删除范围已明确；不通过放宽预期掩盖失败。
- 审核依据为本会话用户的明确批准，不以历史测试或 AI 自检代替开发者批准。

## 11. 实施与验证记录（2026-12-02）

已按第 3 节删除旧切线姿态函数及常量、_edge_valid、search_transfer、planning/contracts.py；移除对应的 3 项专属测试；保留直线阻挡必须失败的行为断言。已删除 candidate_nodes 的不可达尾分支和未使用导入，并展开单候选循环，保留原产物名称与单次 attempts 记录。上述 5 个生产源码文件相对实施前工作区净减少 182 行（含注释和空行）。

根据第 6 节的测试覆盖要求，在原 planning/test_fixed_only.py 中新增 1 项含两个异常子场景的失败报告回归，并扩展已有成功场景检查时间分配失败、单次尝试和产物指纹；未新增测试目录或一次性源码。planning/README.md 已同步退役说明，ARCHITECTURE.md 无需修改。

实际验证：

| 命令或检查 | 结果 |
| --- | --- |
| `.\.venv\Scripts\python.exe -B -m unittest discover -s planning -t . -p 'test_*.py' -q` | 189 项通过，62.966 s；基线 188 项，本次新增 1 项 |
| `.\.venv\Scripts\python.exe -B -m unittest planning.test_fixed_only tests.test_contracts tests.test_geometry_only tests.test_planning_v2 tests.test_planning_reachability tests.test_planning_parameters -q` | 68 项通过，10.746 s；含 4 项 planning 测试和 64 项根目录测试；原根目录相关基线 67 项，删除 3 项退役实现专属测试 |
| `.\.venv\Scripts\python.exe -B -m pipeline.run --params config/pipeline_outer_front.json --dry-run` | 通过；仅声明输入与参数检查通过 |
| `git diff --check` | 全仓检查通过 |
| 退役符号调用扫描 | 活跃 Python/JSON 中无 PlanningResult、planning.contracts、search_transfer、_edge_valid、constraint_errors 或旧轴常量遗留引用 |
| 仓库外 AST 对照 | 将实施前 plan_sweep 的唯一候选循环展开后，与实施后语法树完全相同；poses/transfer 中保留函数的语法树未改变 |

没有调整第 8、9 节列出的兼容入口、配置行为或优化策略；没有新增依赖或修改正式资产。已有未提交修改保持原有内容，本次变更未提交为代码 commit，以免将其他开发者在同文件的修改一并提交。

与方案的差异：仅按已授权的测试覆盖条款补充原 test_fixed_only.py；无算法、接口、默认值或验收标准变更。未运行新的端到端全流程、完整场景验收或实机验证；单元回归与 dry-run 不能扩展解释为轨迹可执行或其他区域已验收。

临时文件清理限制：自动审批分别拒绝了任务备份目录的递归清理，以及仅删除已知备份文件和空目录的非递归方案，均只返回 `blocked by policy`，未提供更具体理由。仓库外 `C:/Users/Administrator/AppData/Local/Temp/planning_cleanup_20261202_cu6gj48u` 因此保留本任务的实施前备份；未将备份或一次性源码放入仓库。代码清理和回归已经完成。
