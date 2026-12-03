# Planning 前两批代码精简

- 状态：已实施，验证记录见末尾
- 范围依据：开发者在审阅本会话“第一批：删除已经失效的参数和分支”和“第二批：合并重复入口”后明确要求：“前两批我觉得你说的都很好 有必要 先帮我完成前两批的内容 但是不要影响现在的整体流程 按你的分析来精简代码”。该回复确认了清理范围；本文补充的历史字段校验与命令迁移细节尚待开发者审阅。

## 问题与目标

当前三种姿态模式共用 IK、进退场、时序和验证，但运行配置仍携带旧两角字段与未使用的 retreat_mm，进退场函数接收未使用法向，三个静态图入口转发到同一实现。根目录六个命令包装和审计交叉转发增加维护路径，区域姿态实现位于 planning 根目录。

目标是减少冗余参数和文件，保持当前输入的姿态、IK、路径、时序、碰撞和动力学结果等价。源指纹、历史配置的一致性检查、接触权限与执行就绪条件继续有效。

## 范围

1. 删除 Config 的 simple_angle_deg、simple_angle2_deg、retreat_mm 及 resolve_simple_angles；删除 pipeline 中旧两角参数的透传、两处隐藏 CLI 注册。共享输入解析器继续明确拒绝旧两角 CLI/JSON。
2. 删除 initial_approach/final_retreat 的 outward_normal，删除调用点的无用法向计算；删除 representative_source 的 options 参数。
3. 删除 sweep_preview 中已被上游拒绝的 roll_policy 展示分支，删除已确认未使用的三个 import。
4. 合并静态图入口，保留 planning.visualization.sweep_preview，增加可选 --out；删除 visualization/preview.py、visualization/segment_map.py。
5. 删除 planning 根目录 execute.py、retime.py、view.py、preview.py、sweep_preview.py、segment_map.py 六个包装，迁移仓库内源码、测试、当前文档和查看器生成命令。
6. 删除 infrastructure.audit.audit_trace 的转发，validation 直接分别导入实际 audit_trace/audit_motion。
7. 将 planning/simple.py 原样移动为 planning/pose_search/regional.py，修正导入；算法、常量与报告策略标识不变。

不涉及第三批：保留 speed_profile、单角度参数、geometry_only 开关、历史轨迹 version 1、旧 schema 读取和现有来源校验。pipeline 的 path_index/collision_mode/record_gif 也不在本次两批清单中。保留其他开发者已有修改，不提交混合工作区实现。

## 设计与兼容性

### 新请求与历史产物

新 Config 和新规划报告不再输出已删除的三个字段。旧两角请求继续明确报退役错误。历史源重计时若原本携带这些字段，输出原样保留其追溯元数据，以继续校验 request/report/geometry 的一致性；运行 Config 不恢复这些字段。

历史产物通过 Config.from_saved 在边界验证并剥离旧字段：保留原来的有限数值检查、retreat_mm 正值检查、simple/local_surface 下旧两角必须为默认值的约束。continuous 历史记录中原来合法而不参与算法的旧两角保持可读。

validate_motion_config 在规范化之前保留旧字段的一致性语义：request/report 的旧两角与退场距离按历史默认值补齐后必须相同；旧两角还必须与 geometry 相同。不得仅忽略旧字段而允许原来会拒绝的配置篡改。几何产物中的 perception_config 不受影响。载入和重计时不改写原目录。

### 命令迁移

| 旧命令 | 统一命令 |
| --- | --- |
| planning.view | planning.visualization.view |
| planning.execute | planning.motion_planning.execution |
| planning.retime | planning.motion_planning.timing |
| planning.preview / planning.sweep_preview / planning.segment_map | planning.visualization.sweep_preview |

静态图不传 --out 时仍写入规划目录的 continuous_sweep.png/.svg，传 --out 时写入该目录；原 planning_preview.json 和 planning_segment_map.json 可由统一入口继续读取。移除的旧模块路径不保留新的平行转发实现；仓库外脚本需按上表迁移。

当前 pipeline.run、planning 主 CLI、交互查看器启动命令不变。所有调用真实实现的入口都同步更新。历史 docs/integration、历史 specs 与已发布 employment 快照保留原始记录，不改写历史验收命令。

### 模块和数据约定

regional.py 只移动现有区域固定/局部牙面姿态实现，复用原 constraints 和连续 IK。扫描几何仍使用米/毫米的原契约，关节弧度、用户角度为度、时间秒；不改变坐标变换、容差、采样、搜索次序、策略标识、自由段参考及审计要求。

## 选择依据

采用直接迁移全部已知调用方、只在产物读取边界兼容旧字段的方案，能实际减少入口和运行参数。

保留全部旧包装虽然对外命令完全兼容，但无法达到本次精简目标；仅删除包装而不迁移消费者会破坏查看器、力控和测试。第三批全面停止旧产物支持会扩大范围，本次不采用。

## 实施步骤

1. 记录当前工作区、测试集合、核心算法 AST 与三模式姿态基线。
2. 移动 regional.py，修改权威导入和审计导入，删除空转发。
3. 删除无效参数及其传递，保留独立的历史字段验证与一致性检查。
4. 合并导图 CLI 并删除八个转发文件，更新生成命令、当前文档及测试。
5. 执行回归与等价性检查，在本文件记录实际证据及限制。

开发者最后要求同时合并、精简主流程：将 pipeline.tracking 的几何与完整分支公共报告字段合并到一次组装、一次保存，保留各分支的执行门禁与专属字段；合并 planning.pipeline 初始化 request 的连续重复写入。通过修改前后的完整报告对比验证等价性。

## 验证与验收

- 姿态搜索、约束、进退场、时序和审计的核心实现保持 AST 等价，仅允许模块路径和明确删除的未使用形参变化。
- 对当前 optical session 的三个模式，在起点、中点、终点比较目标矩阵，允许误差不超过 1e-12。
- 原有 Planning 测试及跨模块调用、交互查看器、力控加载/硬件离线导出相关回归无新增失败。
- 增补行为回归覆盖新命令可调用、统一导图的默认/显式输出、旧配置有效读取及篡改拒绝。
- 运行全量 unittest、当前 pipeline 配置 dry-run、主规划 session 配置 dry-run、git diff --check。
- 已知基线：此前 684 项测试中 tests.test_working_contact 的两个方法有 7 处失败、1 项跳过；本次必须如实区分该既有问题与新增回归，不修改碰撞保护或预期来通过。
- 不连接真实机器人，不覆盖资产、配置输入或既有输出。上述检查不等于全区域、实机或当前场景完整可执行验收。

## 风险与回退

主要风险是删除入口造成遗漏导入、移动模块造成相对导入错误，以及旧配置规范化弱化一致性检查。通过仓库引用扫描、跨模块回归、历史记录篡改测试及姿态/算法基线比较防止。

失败时仅撤回本次文件移动、删除和局部修改，按本次基线恢复；不使用 git reset/clean，不撤销其他开发者改动，不改写历史输入和产物。旧命令迁移是本方案明确的接口变化。

## 审核记录

- 日期：2026-12-02。
- 审核者：本会话负责开发者。
- 范围确认：上轮分析的第一、第二批；原文见文首。
- 书面方案审核：开发者在收到本方案路径后明确回复：“实施 把这些现在没用的兼容入口 参数 代码都去掉 只保留主要流程 并对主流程代码进行合并和精简”。按本文件第一、第二批范围实施；主流程的局部重复组装可以等价简化，不扩大历史格式退役范围。

## 实施与验证记录

- 完成删除 8 个转发文件；planning/simple.py 移动至 pose_search/regional.py，净减少 8 个 Python 文件。根目录只保留 __init__.py、__main__.py、config.py、pipeline.py 和 session.py。
- 删除三个无效 Config 字段、旧两角透传与辅助解析、未使用法向/options 形参、不可达旧展示分支和三个无用 import；历史元数据检查集中在 saved_legacy_parameters，新增两项回归覆盖有效载入、异常数值及跨记录篡改拒绝。
- 统一静态图 CLI 支持 --out，更新查看器生成的回放命令、力控导入、当前文档与测试。四个实现模块命令均通过实际子进程 --help 验证，两个既有静态图参数文件均可由统一入口读取。
- 主流程公共报告组装精简约 26 行；初始化请求不再重复组装和连续重复保存。相对本轮内存源码快照，生产 Python 代码约减少 150 行；没有仓库内临时代码或新增依赖。
- 17 个核心模块的规范化 AST 一致。比较仅排除导入路径、说明文字以及本方案已明确删除的无用形参/实参，姿态、IK、自由段、时序、碰撞、接触和审计逻辑无差异。
- 当前 optical session 的三个模式，起点/中点/终点共 9 个姿态矩阵，修改前后最大差异为 0。
- 基于已有隔离夹具，对三个模式的 full、geometry_only、指定 90 秒时长共 9 组 pipeline.tracking 返回报告逐字段比较；仅规范化临时目录和墙钟耗时，字段和值全部一致。该验证使用模拟规划/执行，不能代替当前场景完整轨迹验收。
- Planning 的 21 个测试模块共 191 项在全量回归中通过。先运行的 107 项局部回归及 31 项交互/速度/模式回归通过；新增的历史重计时序列化断言修正后单项复跑通过。
- 最后通过 unittest.TestLoader.discover('tests', pattern='test_*.py', top_level_dir='.') 执行当前工作区全量：705 项，约 159.68 秒，无 error，1 项外部 legacy reader 验证跳过。保留 7 处此前已知的 working_contact 失败；另一次 automatic pipeline 配准 fitness 为 0.2884，未满足原测试 >0.8，随后同一测试单独复跑通过（13.705 秒）。本次未修改感知算法或测试阈值，不能将该波动标为已修复或声称全量全部通过。工作区测试数量因已有感知侧开发发生变化，并非全部由本任务新增。
- 当前 pipeline_outer_front.json 和 planning_session_optical_preview.json 的 dry-run 均通过；git diff --check 通过。
- 历史版本 1 轨迹、单角度参数、speed_profile、geometry_only 与旧 schema 读取仍按批准范围保留；原有混合工作区修改均保留。只提交过方案文件，实现改动留在工作区。
- 未运行新的全区域完整规划或真机执行；已知接触失败与自动配准波动作为独立问题保留。
