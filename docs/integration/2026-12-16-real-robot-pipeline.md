# 真实配准批次的四档离线验收

[已审核方案](../superpowers/specs/2026-12-16-real-robot-pipeline-design.md) · [运行说明](../../pipeline/real_robot/README.md)

仅针对 `20261130_162655`、下颌 `outer_front`、`simple`、角度 6.37 / 13.26 / −0.4°。开发者在本会话另行明确选择了自碰撞兼容测试。未连接 ROS 或设备。

## 四档兼容测试

```powershell
$py = ".\.venv\Scripts\python.exe"
& $py -m pipeline.real_robot assets/perception/sessions/20261130_162655 --offline-self-collision
```

本机运行目录为 `outputs/real_robot/20261130_162655_20261216_234435_103425d7/`。总报告为 `pipeline_report.json`，状态为 `offline_unverified`。运行产物按项目约定不纳入 Git。

| 离面 mm | 轨迹点数 | 时长 s | 最大相邻间隔 ms |
| ---: | ---: | ---: | ---: |
| 0 | 9308 | 61.026882996 | 9.999144 |
| 1 | 9307 | 62.174414948 | 9.954864 |
| 2 | 9301 | 63.373573788 | 9.980495 |
| 3 | 9302 | 64.605504981 | 9.951110 |

把 `offline_unverified/` 整体复制到仓库外含空格的临时目录，用同一脚本和相对路径分别执行 `inspect`。7 个文件齐全，脚本与四个点表的 SHA256 均与清单一致，四档的关节名、时间、位置、速度和加速度均逐点匹配各自的 ROS 导出包。另用 12 月 1 日的四份历史导出包独立复测打包，四个明文 JSON 的 SHA256 与历史交付逐一相同。

## 验证边界

- 本次四档只完成自碰撞、轨迹导出与离线格式检查，未通过牙面环境避碰、动力学或真机验收。0 mm 档无恒力控制。该文件夹禁止用于真机执行。
- 完整检查使用同一命令去掉 `--offline-self-collision`，本机运行目录为 `outputs/real_robot/20261130_162655_20261216_234420_9b4215d4/`。记录时仍在 0 mm 姿态搜索，最终状态以该目录总报告为准。当前来源已有独立阻断项，包括仅仿真、禁止机器人执行、未核验相机现场 TF。未发布 `robot_package/`。
- `tests.test_real_robot_pipeline`、`tests.test_perception_session`、`tests.test_ros1_hardware`、`tests.test_moveit_hardware`、`tests.test_moveit_alignment` 合计 118 项通过，完整交付成功分支使用隔离模拟输入。原入口 `python -m pipeline.run --params config/pipeline_outer_front.json --dry-run` 通过。
- 根目录 `python -m unittest discover -s tests -t . -p 'test_*.py' -q` 运行 720 项，7 个失败、1 个跳过。单独运行 `python -m unittest tests.test_working_contact.LoadedContactSupportRegressionTests -q` 复现全部 7 个失败。旧关节样本在 115、463、810、1389、1736、1852 层未通过工具与下颌检查，另有过量穿入用例的 `contact_verified` 为假。本次未改动该测试、碰撞模型或接触策略。
