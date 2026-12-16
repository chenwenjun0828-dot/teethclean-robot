# 项目优先冗余代码与入口清理

- 状态：已实施，验证范围与限制见末尾
- 问题与目标：清理本会话上一条审查表格列出的六项内容，保留当前感知、三种姿态规划、避碰、时序、执行和报告行为。
- 范围：control/tools 包说明、control/contracts.py 的未使用报告类、力控 --mode、pipeline/oral.py 的旧 JSON 配置分支、查看器 draw 的四个无用参数、tool_rotation 的无用 tangent 参数及直接转发它的 pose_at 参数；同步调用、测试和当前文档。
- 不涉及：speed_profile、IO 转发层、历史轨迹读取、力控调度、资产、配置数值、依赖、输出或日期交付目录。保留已有未提交改动。

## 设计与选择依据

1. 删除仅有包说明且未发现引用的 control/tools/__init__.py。删除 control/contracts.py；ControlReport 仅在测试中创建，实际控制报告没有使用此类，同步移除该专属测试，保留 OutputPolicy 测试。
2. 删除只接受 trajectory 且解析结果未被使用的 --mode。现有默认轨迹调用、segments/regional 调度和保护行为不变；旧 --mode trajectory/probe 都由 argparse 拒绝，迁移命令只需去掉 --mode trajectory。
3. 口腔配置只读写含 MOUTH/JAW 字面量字典的 Python 配置，保留原有 AST 字面量检查、注释保留和原子替换。旧 JSON 不再接受；测试复制当前配置到隔离目录后修改，不能覆盖正式 config/oral_settings.py。写入前检查格式，避免旧 JSON 被意外改写。
4. draw 仅接收实际使用的 scene/data/robot/geometry，更新实时和导图调用。load_scene 的八元组及牙面文件加载、轨迹和来源校验不变，避免扩大返回契约影响。
5. tool_rotation 去掉 tangent；pose_at 去掉仅转发的 tangent，更新 target_at、区域姿态、查看器、独立运动审计和测试。保持 normal、角度、gravity、世界变换和离面位置计算原样，三个姿态模式策略不变。外部 Python 调用需去掉对应切线位置参数。

输入输出单位继续为扫描毫米、规划世界位置米、角度参数度、关节弧度和时间秒。拒绝退役 CLI/JSON 是已明确批准的入口收窄；有效当前输入需等价。

## 风险与验收

- 风险：遗漏旧位置传参使法向/角度错位，口腔配置测试仍依赖 JSON，查看器签名变更遗漏导图或实时调用。
- 实施：先保存仓库外基线并运行相关现有测试；依次删除、迁移及更新文档，再执行相关回归。
- 验收：随机正常法向/重力及边界角度的旋转、世界姿态与改前数值一致；检查 draw AST 除签名外不变；当前口腔配置回读、注释保留和双组互不覆盖通过；退役 CLI/JSON 在执行或写入前拒绝；姿态、审计、查看器、力控和 pipeline 回归通过。
- 运行 pipeline dry-run、相关 CLI --help、git diff --check；全量测试若有原有 working_contact 失败，如实记录并与基线区分，不改变保护或测试数值预期。不连接硬件，不将 dry-run 当完整动力学验收。
- 回退：仅恢复本轮仓库外基线对应文件和删除文件，保留上一轮未提交工作与全部输入/输出数据，禁止整仓 reset/clean。

## 审核记录

2026-12-04，本会话负责开发者在审查回复列出六项具体清理内容后，明确回复：“好的，把你写的优先清理的代码和入口先清理了吧，这些应该都是没有使用的内容”。该回复批准上述六项及对应调用/测试迁移。本文件归档相同范围，没有将后续兼容收窄、资产和历史产物清理纳入批准。

## 实施与验证记录

- 六项均已按范围实施：删除两个生产源码文件（control/contracts.py、control/tools/__init__.py），生产 Python 净减少 74 行。迁移所有 21 处 tool_rotation、9 处 pose_at、3 处 draw 直接调用，包含 JSON 回放截图入口；签名绑定检查通过。
- 口腔配置在读取或写入前拒绝非 .py 文件。当前配置的 AST 字面量、注释保留、分组保存和原子替换保持不变；新增回归确认旧 JSON 不会被改写，也不会创建缺失目录或临时文件。保留绝对位置等不在本轮范围内的功能。
- 改前 65 项相关测试通过；改后第一组 108 项相关测试通过。最终运行 `.\.venv\Scripts\python.exe -m unittest discover -s tests -t . -p 'test_*.py' -q`：709 项，7 处既有失败、0 errors、1 skip，耗时 165.141 s。失败仍为 LoadedContactSupportRegressionTests 的六个曲面层子测试（115、463、810、1389、1736、1852）及 excess penetration 的 contact_verified 断言。用仓库外保存的改前 create_simulation/load_section 在内存恢复执行该测试类，复现相同七处失败；相关接触/碰撞实现及该测试文件字节未改。跳过仍为未配置外部 legacy reader。
- 使用固定随机种子比较改前/改后：512 组旋转、1,536 组世界姿态（覆盖三种规划模式）数组完全一致；4 组无效输入异常类型/信息一致；4 次 Python 配置分组保存字节一致。draw 除函数签名外 AST 一致。
- 实际运行 JSON 回放截图，输入为既有 2026_12_01/standoff_1mm/trajectory.json，共 14,794 点；输出写仓库外临时目录。新 draw 与内存恢复的旧 draw 生成 PNG 字节完全一致，已检查截图。该验证仅证明展示不变，不是新的动力学或实机验收。
- Pipeline 默认参数、Session 参数 dry-run、力控 --help、git diff --check 通过；没有改资产、正式配置数值、依赖、安全阈值、历史产物或交付脚本。同步更新当前 README 与 API 迁移说明。
- 限制：没有进行新的完整场景动力学、真实硬件或人工 GUI 交互验收。自动审批检查拒绝了删除 control/tools 残留 __pycache__/__init__.cpython-311.pyc 的命令，返回 blocked by policy，未给出进一步理由；未尝试绕过。源码已删除，179 字节忽略缓存及目录保留，不影响生产调用。
- 本轮方案已单独提交用于追溯，源码修改尚未提交或推送；上一轮所有工作区修改继续保留。
