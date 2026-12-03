# 退役独立 D405 采集与固定外置相机标定分支

- 状态：已实施并验证；保留已确认的历史接触测试失败
- 日期：2026-12-02
- 问题与目标：当前规划消费已发布 optical session，仿真感知仍使用 MuJoCo。用户决定不再由本仓库维护独立 D405 采集和固定外置相机标定工具，删除这条分支并清理残留引用。
- 审核记录：上一条回复已明确提出删除 `real.py`、`acquisition/`、`perception/calibration/`、`tools/` 缓存，同时清理导入、配置、测试、文档，并明确保留 `assets/calibration/` 与 `assets/perception/sessions/`。用户随后明确回复“好的，把这些删了吧”。本文件补记这份已经在会话中呈现并获批的方案，不表示用户曾审阅过本文件。

## 范围与设计

1. 删除 `perception/real.py`、`acquisition/{__init__,capture,realsense}.py`、`calibration/{__init__,eye_to_hand}.py`，清理三个已确认目录内的残余 `.pyc` 缓存和空目录。
2. 删除专属的 `config/real_camera_registration.json`、`requirements-real-camera.txt` 与 `perception/REAL_CAMERA.md`；不卸载本机 SDK、不升级或更改主依赖版本。
3. 清理 `registration_workflow.py` 对已删除标定代码的条件导入及固定外置相机 Base 输出。旧配置带有 `T_base_camera_m` 或 `base_calibration` 时明确报错，提示使用已发布 optical session；不得绕过原有标定身份/指纹检查后继续输出 Base 坐标。
4. 保留自动/人工配准算法、通用采集文件加载、现有点云离线配准与 `registration/evaluation.py`。已保存的合法真实采集仍可被通用读取器核对并作为相机坐标下的配准输入，但不提供采集 CLI、固定外置标定或 Base 导出。
5. 删除 `tests/test_real_registration.py` 中随功能退役的 SDK、采集、固定外置标定和 real CLI 专属测试；将其中仍适用的 3 个通用评价测试完整保留在 `tests/test_registration_evaluation.py`，并补充旧标定配置的拒绝测试。
6. 更新当前 README、模块说明、配置说明、项目结构和兼容清单。历史方案、历史交接以及数据包内的来源说明保持原样，以便追溯。

## 输入输出及兼容性

- 1130 optical 链、`PreparedRegion`、六区域曲线、法向、单位、来源指纹和规划执行就绪条件不变。
- 仿真采集、提取、配准和六区准备入口保留；点云和配准平移仍为 mm，世界和 session 位置仍为 m。
- 固定外置标定、重新 D405 采集和 `python -m perception.real` 属于明确删除的能力，旧调用需要改由外部工程完成，再提供匹配的已发布感知结果。
- 配准报告继续明确 `base_coordinates_available=false`；不再回填固定外置标定配置，不生成该分支的 `T_base_scan_m.npy`、`T_base_camera_m.npy` 或 `*_line_base_m.csv`。
- `assets/` 全部保留，包括 1130 和历史标定/感知归档；不把算法目录与同名资产目录混淆。

## 选择依据

整条功能分支退役符合用户确认的维护范围；仅删除顶层文件会留下条件导入、测试和安装说明错误。保留通用配准与评价，避免把仍然独立可用的算法随硬件入口一并删除。

## 实施步骤

1. 记录工作区状态，仓库外保存源码快照和资产哈希，运行相关改前回归并记录 1130 数值指纹。
2. 删除已确认分支及专属配置/说明，清理配准流程依赖；保留通用评价测试并补充退役边界测试。
3. 同步当前文档和兼容清单，扫描剩余可执行引用。
4. 运行感知/配准/session/规划回归与 pipeline dry-run，对照 1130 数值和所有资产字节哈希，检查差异与未跟踪文件。

## 验证与验收

- 相关保留模块无对退役模块的运行时导入；当前说明无指向已删除入口、配置、依赖文件的使用指引。
- 旧固定外置标定配置在读写采集结果或创建输出前明确拒绝；不允许以删除校验为代价保留旧 Base 输出。
- 通用误差评价 3 项测试保留，通过的指标与失败/缺证据判定不变。
- 仿真 RGB-D、自动/人工配准、区域、1130 双颌十二区和规划测试按影响范围运行；1130 输出数组数值指纹与改前一致。
- `python -m pipeline.run --params config/pipeline_outer_front.json --dry-run` 和 `git diff --check` 通过。
- 所有 `assets/` 文件数量、内容 SHA256 与实施前一致。仓库外运行临时脚本，不连接相机或真实机器人。
- 全仓库已有接触测试的 7 处失败和上颌 `inner_left` 默认重建的覆盖率失败不在本次修复范围；不修改相关算法或预期掩盖问题。

## 回退方式

使用本轮仓库外快照逐文件撤回本轮差异；不执行全仓库 reset/clean，不覆盖前两轮清理或其他开发者已有修改。正式资产和既有输出不写入。

## 实施结果

- 本轮差异限定为 21 个文件：删除 10 个、修改 9 个、新增本方案与 1 个保留评价/退役边界测试文件。清除 3 个退役目录及相关 8 个字节码缓存；没有改动 planning/control 实现、主依赖版本或正式资产。
- 原真实相机测试文件共 22 个测试方法：3 个仍适用的通用评价测试完整保留，AST 与改前完全相同；19 个随采集/标定/CLI 退役，另新增 1 个旧标定配置拒绝测试，覆盖 3 组参数。
- 旧固定外置标定参数在读取采集或创建输出前拒绝；删除了固定相机 Base 矩阵与 Base 线输出，仿真世界坐标导出保留。
- 当前源码和使用文档扫描无指向退役模块、配置、SDK 安装入口或指南的有效调用。历史方案/交接仅保留来源记录。

| 实际验证 | 结果 |
| --- | --- |
| 改前：`python -m unittest tests.test_real_registration tests.test_global_rgbd tests.test_global_registration tests.test_automatic_registration tests.test_perception_session -q` | 62 项通过，使用模拟 SDK/隔离输入，不连接硬件 |
| 改后：`python -m unittest tests.test_registration_evaluation tests.test_global_rgbd tests.test_global_registration tests.test_automatic_registration tests.test_perception_session tests.test_perception_regions tests.test_perception_consolidation tests.test_modular_pipeline -q` | 73 项通过，覆盖仿真采集、人工/自动配准、session、区域、模块契约、评价与退役参数拒绝 |
| `python -m unittest discover -s planning -t . -p 'test_*.py' -q` | 188 项通过 |
| `python -m unittest discover -s tests -p 'test_*.py' -q` | 495 项运行，1 项跳过，7 处失败，均为下述已有接触测试；无新增失败 |
| `python -m pipeline.run --params config/pipeline_outer_front.json --dry-run` | 通过；不等同于实机或轨迹执行验收 |
| `python -m perception.registration --help` | 通过，通用配准 CLI 保留 |
| 双颌十二区 Base 点、法向、切向、变换、拍摄关节及双颌世界变换 | 共 53 组数组的 shape/dtype/内容指纹与改前完全相同 |
| 全部 `assets/` 文件校验 | 509 个文件数量和 SHA256 均与本轮快照相同 |
| 退役模块发现、目录存在性、保留测试 AST、源码语法/空白及 `git diff --check` | 通过，退役模块/目录已不存在；保留测试未修改算法预期 |

所有 Python 命令使用仓库 `.venv/Scripts/python.exe`。源码快照、资产哈希、诊断脚本及日志位于
仓库外本任务临时目录 `perception-real-retirement-19e1f304`，未加入正式源码或运行依赖。

全仓库失败仍为 `test_working_contact.LoadedContactSupportRegressionTests` 的两个方法：
`test_previously_blocked_curved_neighborhoods_are_certified` 的 layer
115/463/810/1389/1736/1852，以及 `test_real_excess_working_penetration_remains_rejected`。
这些失败已在上一轮实施前快照复现；本轮未修改相关测试、碰撞实现或模型资产。
上颌 `inner_left` 默认重新生成的 tooth 3 覆盖率失败也未在本轮调整。
