# 单脚本读取任意兼容轨迹 JSON

- 状态：按开发者明确要求实施。
- 问题与目标：现有精简 MoveIt 执行脚本内嵌单一轨迹 SHA256，1/2/3 mm 版本需要三份相同逻辑的脚本。开发者明确要求“取消脚本验证 SHA256 部分的代码，只用一个脚本，可以读取任意轨迹文件”。
- 审核记录：2026-11-16，开发者明确批准移除该执行器的 SHA256 验证和单轨迹绑定，恢复按 `--trajectory` 选择文件；本方案将该已明确范围具体化，不要求重复确认。
- 范围：仅精简 MoveIt 运行器、单文件构建分支、相关测试及交付说明；更新根交付脚本并移除本任务此前新增的两个变体重复脚本。三个轨迹 JSON、网格、TCP、规划、保护后端及原始 bundle 构建时验证不变。
- 设计：删除运行器的预期哈希参数/常量、脚本自哈希和轨迹 SHA256 读取比较。使用一次读入的 JSON 字节构造六关节时序数据；发送前仍通过字节比较检测本次输入在等待/就位期间是否改变，执行始终使用最初解析的内存轨迹。任意文件名、目录均可，数据需符合原 `joint_names/points` 六关节 JSON 契约。
- 运行报告：记录实际 `trajectory_file`；`source_validation=not_checked_by_generic_executor`、`runtime_validation=plain_json_schema_and_joint_state`。不再报告任意新输入已经通过某次原始 bundle 验证。构建产物摘要中的 SHA256 仅为离线记录，不限制运行文件。
- 保留行为：六关节名称/数组、有限数值、纳秒时钟/递增时间、静止端点、MoveIt 关节组/当前状态、自动直线就位、S/空格、停止确认以及原有主轨迹倍速规则。
- 兼容性与风险：去除单轨迹来源绑定后，此通用执行器只校验兼容格式和既有运行条件，不认证所选轨迹的来源、碰撞或动力学。现有 CLI 不变；内部 `moveit_operation` 和 `build_standalone_script` 移除 `expected_sha256` 参数，仓库调用方和测试同步更新。保护后端继续原有契约。
- 实施：先记录现有三份 JSON 哈希、归档已有执行脚本及说明到全新 `outputs/ur7e_shared_executor_20261116/previous_delivery/`；修改权威模块和回归；构建通用脚本并验证实际 1/2/3 mm JSON；交付一个脚本并同步说明。
- 验收：同一生成脚本接受不同文件名、不同有效轨迹；非法数据、重复键和运行中输入变化仍拒绝；原状态机和保护构建回归通过；正式脚本隔离 inspect 三份现有 JSON，通过后确认 JSON 字节未变，脚本无 SHA256 验证及内嵌预期哈希；`git diff --check`。不连接或驱动机器人。
- 回退：恢复本次 previous_delivery 中的执行脚本及说明；三个 JSON 无需恢复。变体脚本归档后移除，禁止清理其他来源文件。

## 实施与验证

- 已移除精简 MoveIt 运行器的 SHA256 导入、预期哈希/自哈希校验、哈希报告字段与构建绑定；生成脚本不含 SHA256/hashlib 代码或源码哈希注释。单次文件变化检查改为与启动时原始字节比较。
- 同一生成脚本接受不同文件名和有效时序，不再绑定构建输入；报告记录实际路径及未进行来源验证的事实。六关节格式和状态、停止、自动就位及倍速逻辑保持。
- `python -m unittest tests.test_moveit_hardware tests.test_moveit_alignment tests.test_standalone_hardware -q`：93 项通过，覆盖任意有效轨迹、重复键/坏数据拒绝、输入变化、状态机和原保护构建。
- 同一生成脚本隔离 inspect 现有 1/2/3 mm 三份 JSON 均通过；正式脚本再次 inspect 3 mm 通过，Python 3.8 语法检查通过。三份 JSON 字节哈希均与修改前一致。
- 正式交付目录只保留根目录 `ur7e_saved_trajectory_executor.py` 一个脚本，原两个变体脚本已先归档并移除；说明已同步。结果见 `outputs/ur7e_shared_executor_20261116/acceptance.json`。未连接或运行真机。
