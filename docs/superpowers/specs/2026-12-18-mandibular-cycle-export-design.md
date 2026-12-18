# 复用 cwj 主规划入口的下颌六区参数化与受保护 JSON 导出

- 状态：已批准实施（不含实机放行）
- 问题与目标：`outer_cycle` 使用固定参数和仿真专用计划。2026-12-18 对内外侧首区运行标准离线导出均因缺少 `planning_report.json` 被拒绝。目标是让整侧参数可复现、离线轨迹可复核，并为将来具备执行资格的输入保留受保护导出路径。
- 范围：`planning/__main__.py`、`planning/config.py`、`planning/pipeline.py`、`planning/tools/outer_cycle.py`、`planning/pose_search/outer_profile.py`、`planning/motion_planning/` 的整侧编排、审计和重载、`config/`、`control/hardware/` 离线导出和检查、根 `tests/`、使用文档。不改感知、标定、硬件驱动或执行许可；不做真机动作或接触治疗。

## cwj 基线与接口

- 基线 `1b10702`：`python -m planning --params` 解析单区参数，`control.hardware export` 读取标准计划，`standalone-pack` 提供独立格式。`config/planning_outer_front.json` 指向本机缺失的教程感知目录，不能直接替换为本批感知输入。保留旧配置，新增基于 session 的示例。
- 历史 `control/employment/2026_12_01/standoff_1mm/trajectory.json` 经原执行器离线 inspect 通过，14794 点；同目录清单中牙颌环境避碰、动力学、真机就绪均为 false。复用格式与检查器，不复制旧交付的例外许可。`planning/session.py` 当前把相机仿真来源标为不允许真机，不能通过配置覆盖。
- 拟用 `python -m planning --params config/planning_mandibular_cycle.json`，保留 `--dry-run`、`--out`。新增 `cycle` 选项 `inner`、`outer`、`both` 和 `region_params`（六区参数文件相对路径）；未指定 `cycle` 时沿用单区流程。区域表以既有 region 名为键，值复用 `pose_angles_deg`、`standoff_mm`。整侧使用 `local_surface`、`non-contact`，共用 `speed_mm_s`、`transfer_speed_mm_s`、`check_mode`。拒绝与单区选择或单区角度覆盖混用。
- 将工具中的编排下沉至规划模块，原 `outer_cycle` 保留兼容调用。主入口消费同一批 PreparedRegion；按内右、前、左和外左、前、右分别生成两次独立往返。`both` 不隐含跨侧转场。每侧每区独立保存 `request.json`、`planning_report.json`、`trajectory.npz` 和实际变姿、变离面参考，整侧清单绑定三段及交接。原 Trajectory 只保存一个 constant_trace，不能把三段伪装成单区固定角计划。重载按独立契约重建逐点目标并复核，不修改旧单区校验语义。

## 设计与选择依据

1. 按区读取局部三角度（度）和正的基准离面（mm）。缺省保持原值，拒绝未知键、非有限值、错侧和越界。设原参考高度 h、区段上限 H、新基准 b，默认 b=1 原样使用；提高基准时按剩余空间缩放原退让比例，保留插值余量，跨分段上限变化处连续过渡；降低基准不得突破现有下限。若无可用空间或复验失败则报错，不放宽净距或上限。当前区与下一入口复用同一参数快照；保存指纹，禁止跨配置组装。
2. `full` 保留全器械、双颌、机械臂检查及位置控制仿真。`geometry_only`、`self_collision` 只允许隔离诊断，复用已有检查模式，不进入完整组装、控制或硬件导出。失败明确报告区段，不跳点、不自动降级。
3. 每侧独立输出仿真 JSON，按 `summary.json` 顺序重验每段来源、模型、参考、轨迹、审计、接缝和仿真完成状态。复用现有关节采样逻辑，保留段时钟、来源及禁止执行标记。与历史裸 `joint_names/points` 分离，避免旧执行器忽略限制。
4. 真机候选只接受独立获准的标准计划，逐段执行现有 `load_verified` 和会话门禁。按关节映射和累计时间合并静止交接点，位置 rad、速度 rad/s、加速度 rad/s²、时间 s；重查时间量化、控制器插值、TCP、双颌碰撞、动力学和转场，绑定来源、参数和报告。缺任何审计能力或授权时拒绝生成可执行包。保持受保护部署与现场检查，不把离线通过等同于真机就绪。本批 `20261130_162655` 必须始终拒绝。
5. 扩展 `control.hardware export --plan <整侧目录>` 识别清单并复用原导出审计，不另写执行器。合格来源每侧生成独立 `trajectory.json`、来源清单及导出报告，默认最大点间隔 10 ms，额外验证量化后间隔。仅在授权与验证满足时复用原打包器输出 `joint_names/points`，用旧执行器离线 inspect 和逐字段对照验证兼容性；未获准来源只保留仿真产物，不自动切换为 plain。

## 兼容性、风险与验收

- 兼容性与风险：不改变旧命令和历史产物。参数改变可能破坏 IK、离面上限或接缝；重采样可能消耗原有微小净距。不得以调低阈值、伪造标准报告或删除限制作为补救。
- 实施步骤：先参数解析和配置绑定，再验证六区与转场，随后实现离线快照、受保护导出及拒绝测试，最后同步 README。
- 验证与验收：根目录 unittest 覆盖默认等价、角度和离面调整、越界、混合配置、篡改、接缝断裂、非 full 和禁执行来源；默认两侧分别全程 MuJoCo 完成，逐段回读 JSON 检查时间、单位、六轴顺序与端点。仅用隔离模拟数据检查受保护导出，真实部署需另行审核和现场验收。
- 回退方式：撤回本次新增入口及配置传递，恢复原固定参数调用，保留历史输出和所有安全门禁。
- 审核记录：2026-12-18，本会话开发者在查阅 cwj 整合范围后明确回复“批准六区规划架构整合方案，开始实施”。不改变现有来源许可或现场验收要求。
