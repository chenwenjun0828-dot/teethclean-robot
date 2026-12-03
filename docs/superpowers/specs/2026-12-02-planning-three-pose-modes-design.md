# 区域规划统一保留交互查看器的三种姿态模式

- 状态：已实施；规划回归通过，下游存在已复现的基线失败
- 日期：2026-12-02
- 问题与目标：交互查看器已经仅提供区域固定、局部牙面、局部严格三种模式，但规划后端还允许 bounded_wrist 额外改变请求姿态。统一区域规划的公开姿态选择与查看器，退役额外腕部偏好姿态优化。
- 审核记录：本会话负责本次任务的用户于 2026-12-02 阅读方案后明确回复“好的，只保留这三种姿态规划模式”。据此批准本文的三模式收窄、bounded_wrist 退役及相关迁移/验收范围；本次不实施其他兼容入口收窄。

## 1. 当前行为与证据

查看器启动命令：

```powershell
.\.venv\Scripts\python.exe -m planning.visualization.pose_angles --params config/planning_pose_angles.json
```

当前配置加载 20261130_162655 session，显示双颌并恢复拍摄关节角。命令自动打开浏览器；默认端口 8765，占用时程序选择其他端口并打印实际地址。已在当前工作区运行上述模块的 --help，入口导入和参数解析成功；尚未据此声称完整场景或浏览器启动验收通过。

页面 index.html 的模式按钮为 simple、local_surface、continuous；PosePreview 和 PlanningJobs 使用同一套规划模式、三角度及法线参考。PLANNING_MODES 也已只有这三项。

额外路径由 Config.orientation_policy、CLI --orientation-policy bounded_wrist、pose_search/wrist.py 提供。它在 continuous 模式下为第六轴偏好调整工具世界朝向，并导出独立的 orientation_reference.json。此策略的总旋转预算与 simple/local_surface 的逐角度修正不是同一种约束。

当前工作区有感知目录迁移和多项未提交修改，planning/session.py、infrastructure/io.py、visualization/pose_angles.py 等消费者也有在途改动。实施前重新读取最新差异；保留这些修改及导入迁移，不回滚到旧 perception 布局。

## 2. 三种模式的保留语义

| 页面名称 | planning_mode | 姿态参考与允许修正 |
| --- | --- | --- |
| 区域固定 | simple | 使用整区的代表性参考系；先尝试请求三角度，再尝试三个角度分别 ±5° 内的修正；保留现有逐位置微调开关 |
| 局部牙面 | local_surface | 每个路径位置使用当地法线和重力投影；先尝试请求角度，必要时在当地参考系内分别 ±5° 修正，不沿路径累计 |
| 局部严格 | continuous | 每个位置使用当地法线和重力投影，按请求三角度求 IK；不再存在额外旋转调整策略；保留原插值精度及角度审计规则 |

三种模式都使用 alpha/beta/gamma 三角度、相同的感知位置和离面距离契约。界面预览为未修正请求姿态，simple/local_surface 的实际规划可与其有有界偏差。full 模式的碰撞、来源指纹和动力学验收不因选用哪种姿态模式而放宽。

扫描坐标为 mm，世界位置为 m，关节为 rad，界面及 CLI 三角度为 deg，时间为 s。参考变换方向及现有姿态轴约定保持不变。

## 3. 选择依据

1. **推荐：完整退役区域规划中的 bounded_wrist 生成与读取。** 删除策略实现和专属中间产物处理，新请求只有三种模式；旧 bounded_wrist 规划需选择三种模式之一重新规划。这最符合本次收窄与精简目标。
2. 仅禁止新请求、保留 bounded_wrist 旧产物读取。可以继续读取旧输出，但仍须保留参考插值、预算审计及保存配置特例，精简收益较小；本次不采用。

查看器页面已经只有三种模式，因此只隐藏页面控件无法完成后端收窄。

## 4. 范围与设计

| 模块/文件 | 计划变更 |
| --- | --- |
| planning/config.py | 新 Config 删除 orientation_policy、orientation_deviation_deg、wrist_reference_deg 三个可选项；from_saved 对旧 bounded_wrist 或其他非 fixed 策略给出退役与重新规划错误。旧 fixed/缺省策略配置可读取：这些旧固定策略元数据不再作为新配置参数保留 |
| planning/__main__.py | 删除 --orientation-policy、--orientation-deviation-deg、--wrist-reference-deg 参数及转发；保留 planning_mode 三项和 pose_angles_deg；旧参数请求应被拒绝，不静默忽略 |
| planning/pose_search/wrist.py | 删除额外姿态候选优化实现，不以默认关闭开关保留 |
| planning/pose_search/continuous.py、motion_planning/start.py | 删除 bounded_wrist 分发及专属腕部偏好种子，保留普通 IK 分支、合法周回表示、起点连接与肘部约束 |
| planning/motion_planning/orientation.py | 删除额外世界朝向参考的写入、插值和读取实现 |
| motion_planning/continuous.py、audit.py、contract.py、execution.py、timing.py | 移除上述参考的生成、拷贝、重计时、审计及加载分支，维护三种模式的原验收逻辑；拒绝声明额外姿态参考的产物，不能当 fixed 轨迹继续读取 |
| planning/visualization/view.py | 移除额外策略回放分支；旧 bounded_wrist 产物通过公共加载规则明确拒绝。页面中的三种模式、三角度与现有路径/离面/区域操作保持原语义 |
| planning/test_bounded_wrist.py 及相关既有测试 | 移除已退役的生成与额外参考读取测试；保留完整周期关节范围/累计转动测试和历史硬件包安全门测试；增加退役请求、旧产物拒绝及三种模式一致性回归 |
| planning/README.md、ARCHITECTURE.md、visualization/README.md、config/README.md | 明确三种模式语义、查看器启动与旧策略迁移方式，清除活跃使用说明中的额外策略示例 |

from_saved 兼容规则只处理旧 fixed 策略中不再影响姿态的元数据；不得将 bounded_wrist 改写为 fixed 后继续执行。request/report 的策略或额外参考声明存在冲突时也应拒绝，不能只依赖其中一个副本判断。已有 orientation_reference.json 对应的规划输出不原地修改，旧方案与历史交付文件不批量清除。

本次不收窄旧三角度别名、退役两角度 Python 参数、CLI 转发入口或其他轨迹版本；这些不是新的姿态模式，按原兼容清单后续处理。

## 5. 不涉及的功能与安全边界

保留 arm_posture/elbow_up、joint_span_limit_deg、joint_travel_limit_deg、start_mode/front_center、return_mode、接触策略、速度和动力学限制、check_mode、安全审计及执行许可。它们是路径/关节/检查约束，不作为新增姿态构造模式删除。

保留原 orientation_audit 调试选项及其既有语义，不借此变更审计门槛；交互规划继续使用 strict。保留独立 TCP 圆测试、明文 JSON 几何回放和硬件执行器。control/hardware 中识别历史 bounded_wrist 导出包的保护规则继续保留，它们验证既有数据，不在区域规划中生成姿态策略。

不调整感知实现、扫描曲线、默认三角度、离面距离、±5° 修正网格、IK 策略、碰撞阈值、传感器/模型/标定、依赖版本或真机许可。

## 6. 实施步骤

1. 获得对应本文的明确批准；记录批准范围，复核当前工作区及接口消费者。
2. 先建立三种模式与退役请求/产物的行为回归；保存本次涉及文件的实施前增量回退依据到仓库外任务目录。
3. 删除额外生成路径与公开参数，再清理独立参考和审计分支；保持保留功能的测试通过。
4. 更新文档；完成查看器启动和三种模式的请求一致性验证，运行规划及受影响下游回归。
5. 检查差异、未跟踪文件和新增依赖，交付删除范围、实际结果及仍保留的兼容逻辑。

## 7. 验证与验收

使用项目虚拟环境从根目录运行：

```powershell
$py = ".\.venv\Scripts\python.exe"
& $py -B -m unittest discover -s planning -t . -p 'test_*.py' -q
& $py -B -m unittest tests.test_geometry_only tests.test_planning_parameters tests.test_planning_reachability tests.test_pipeline_planning tests.test_ros1_hardware tests.test_working_contact -q
& $py -B -m pipeline.run --params config/pipeline_outer_front.json --dry-run
git diff --check
```

- 在临时端口启动 session 查看器，检查页面及初始化接口正常，三个模式均能返回有效预览目标；使用隔离服务完成测试后关闭，不驱动真实机器人。
- simple/local_surface/continuous 的参考位置和请求三角度与修改前一致；保留现有成功/失败的边界行为、微调范围及插值容差。
- 新 CLI、JSON、Python 请求无法启用额外姿态策略；普通三模式配置与旧 fixed 配置可加载。旧 bounded_wrist 和额外朝向参考声明在预览、重计时、执行加载及新导出入口明确失败，并提示重新规划。
- 关节绕转约束、elbow_up、进出场、碰撞保护和 hardware source gates 的相关回归继续通过；不通过删除这些测试或放宽预期来获得通过。
- 活跃区域规划源码无 wrist 优化器调用或 orientation_reference 生成逻辑；历史资料及保留的硬件包保护允许出现退役策略名称。
- dry-run 和预览仅证明相应入口/几何显示正常，不作为完整轨迹、其他区域或实机验收。

## 8. 回退方式与风险

主要兼容性影响是 bounded_wrist 旧规划产物不再由当前区域规划工具加载，必须用三种模式之一在新目录重新规划；原文件不改动。原先只有额外腕部姿态调整才能通过的场景，局部严格模式可能不可行，必须明确失败，不能自动切换模式或放宽约束。

失败时仅反向撤回本次补丁，保留已有未提交修改与历史产物；不使用整库 reset/restore。临时文件只存仓库外，不建立平行实现或源码备份目录。若环境再次拒绝任务临时目录清理，报告实际保留路径，不改用其他机制绕过拒绝。

## 9. 实施与验证记录（2026-12-02）

已退役额外姿态生成与独立朝向参考：删除 pose_search/wrist.py、motion_planning/orientation.py；移除其 Config/CLI 参数、IK 分发、腕部偏好种子、朝向产物生成/拷贝/加载和额外预算审计。区域规划仍仅有 simple、local_surface、continuous 三项，三种模式及相关关节/碰撞约束的原有计算未改动。本次涉及的生产源码相对实施前工作区净减少 179 行（含注释和空行）。

新增 contract.validate_pose_artifacts 统一检查 request、report、geometry 配置及产物目录，避免旧 bounded_wrist 被当成 fixed。参考加载、执行加载、重计时、预览和新导出链均拒绝退役策略/参考；额外补齐 planning_results.actual_tcp_path 的同一检查，属于已批准的旧产物预览拒绝范围。旧 fixed 元数据仅在 from_saved 中规范化；新 Python/CLI/JSON 不再提供三个专属参数。历史硬件包 source gates 及关节范围/累计转动保护继续保留。

实际检查与结果：

| 验证 | 结果 |
| --- | --- |
| 新退役回归的实施前运行 | 5 项测试按预期失败，检出了原代码仍接受额外参数/策略及缺少旧产物拒绝的问题 |
| `.\.venv\Scripts\python.exe -B -m unittest planning.test_bounded_wrist -q` | 9 项通过；保留 3 项关节绕转测试与 1 项历史硬件保护测试，将 5 项已退役实现测试替换为 5 项新请求/旧产物回归 |
| `.\.venv\Scripts\python.exe -B -m unittest discover -s planning -t . -p 'test_*.py' -q` | 189 项通过，61.322 s |
| 第 7 节六个 tests 模块的回归命令 | 运行 136 项，tests.test_working_contact.LoadedContactSupportRegressionTests 的 2 项测试共 7 处断言失败；其他测试未报告失败，见下述基线对照 |
| 实施前模块隔离对照 | 使用仓库外备份及 import finder 加载本次修改前的 planning 模块，运行上述 LoadedContactSupportRegressionTests；2 项测试同样出现 7 处断言失败，无 error。未回写项目源码、配置或资产 |
| 真实 session 查看器服务验证 | 用当前 planning_pose_angles.json 对应 session 在临时端口启动服务：页面和 /api/scene 返回 200、HTML 恰好三个模式按钮；三种 /api/pose 结果与各自规划目标在 1e-12 容差内一致；额外模式返回 400；execution_ready=false。验证后关闭服务，未启动规划任务或实机执行 |
| `.\.venv\Scripts\python.exe -B -m pipeline.run --params config/pipeline_outer_front.json --dry-run` | 通过；仅输入和参数检查 |
| `git diff --check` | 通过 |
| 仓库外 AST 对照 | 从实施前候选生成、起点选择、plan_sweep、audit_trace 中移除被退役分支后，剩余语法树与实施后完全一致；Python 语法检查通过 |

基线失败详情：历史接触夹具使用旧注册矩阵、旧关节状态及固定的工具安装补偿；6 个旧状态目前均在非工作部位发生 ur_end_scaler_geom / mandibular 碰撞，第 7 处失败为原超额穿透案例未得到 contact_verified。此次没有修改相关碰撞实现、模型/标定资产、测试夹具、阈值或预期。已确认本次修改前同样失败；精确的旧夹具/当前资产适配问题需要另行调查，不能用放宽碰撞保护修复。

说明文档已同步至 planning/README.md、ARCHITECTURE.md、visualization/README.md 和 config/README.md。已有其他开发者的未提交修改与感知目录迁移保持原样，无新增依赖。本次代码未单独提交，以免将同文件原有的未提交工作一并提交。

未进行新的端到端完整规划、跨区域验收或实机验证。保留的诊断模式及历史硬件保护只沿用已有语义。完整规划回归和服务/API 验证不能代表当前接触夹具已通过或真机允许执行。

临时备份清理限制：已验证绝对路径属于系统临时目录后，自动审批仍拒绝本任务备份目录的清理，仅返回 `blocked by policy`。`C:/Users/Administrator/AppData/Local/Temp/planning_three_modes_20261202_37o8v_8n` 因此保留在仓库外；没有把备份或一次性诊断源码加入仓库，也未换用其他机制绕过拒绝。
