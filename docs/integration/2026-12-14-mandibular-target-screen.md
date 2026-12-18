# 下颌六区目标接触初筛（非执行验收）

对应[已批准方案](../superpowers/specs/2026-12-14-mandibular-target-contact-design.md)。当前只完成诊断、网页初筛和必要条件实验。未启用分阶段接触规划；原有 contact 仍不能作为仅目标牙面接触的证明。

## 条件与复现

从项目根目录运行 `.venv/bin/python -m planning.tools.mandibular_screen --out outputs/mandibular_target_repeat`，使用新目录。此次运行见 `outputs/mandibular_target_final_20261214/{candidates,summary}.json`。每区编号 0、1、2 为正切向，3、4、5 为反切向，每组中点工程工作角 0、5、10 度。未验证实际临床工作侧。

- 20261130_162655 下颌，原双颌及拍摄关节；每区网格 234706 面，索引与源扫描一致。内外侧仅取对应牙位经校验的平面支持面，属于预测标签而非临床标注。
- STL 标题“洁牙器1124”，SHA256 `69ba7b70332c8119e575f08a41a6e1653957de005b36eebc46e9770797ace7a9`。当前编译模型 60230 面，其中 127 面在 TCP 半径 1 mm 工作球内，60103 面禁碰（含 46 个跨界面）。面积二阶矩估算末段方向 TCP 坐标约 `[0.41042, 0.91186, 0.00817]`。横向仅假设为从面片重心朝向 TCP 的正交分量，非厂家工作侧定义。
- 局部严格，零偏移，采样间距 0.05 mm。每组先查路径起点；若该处所有逆解不可用，停止该组。无跳点、无放宽碰撞或间隙要求。

| 区域 | 预登记并启动 | 起点无 IK | 起点全部解被拒 | 初筛通过 |
|---|---:|---:|---:|---:|
| outer_left | 6 | 3 | 3 | 0 |
| outer_front | 6 | 0 | 6 | 0 |
| outer_right | 6 | 0 | 6 | 0 |
| inner_right | 6 | 0 | 6 | 0 |
| inner_front | 6 | 3 | 3 | 0 |
| inner_left | 6 | 1 | 5 | 0 |

36 组均在起点被拒。outer_left 编号 5 存在旧工作球检查通过、但与目标牙位 15 支持面以外下颌网格相交的逆解。没有进入进出场、时序、动力学或重载验收，不能报告全程接触率、完整规划实测成功率或推荐角度。未枚举其他方向、其他工作侧和所有可能的姿态。

## 检查记录

`NO_PROXY=127.0.0.1,localhost no_proxy=127.0.0.1,localhost .venv/bin/python -m unittest tests.test_mandibular_screen tests.test_interactive_planning tests.test_pose_angles tests.test_planning_parameters -q`：35 项通过。`pipeline.run --params config/pipeline_outer_front.json --dry-run` 通过。Chrome 桌面、移动视口检查了画布像素与开关切换，桌面提交返回第 0 层下颌碰撞。

改动前 `tests.test_working_contact` 和 `tests.test_contact_policy_integration` 共 62 项、7 处失败。复查旧夹具的 7 个姿态都在非工作面与下颌碰撞时提前拒绝，TCP 至最近扫描顶点为 17.934 至 30.384 mm（不是有向表面间隙），不能证明当前模型曲面接触验收。未改旧断言。工作侧确认前不签发接触许可，未完成全套回归。
