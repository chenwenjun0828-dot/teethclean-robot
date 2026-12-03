# 回归测试

Planning 的 21 个测试文件集中在本目录，与已有跨模块测试共用发现入口。
测试不属于运行时依赖；`planning/` 只保留生产代码、工具和文档。

在仓库根目录使用项目虚拟环境运行全部测试：

```powershell
$py = ".\.venv\Scripts\python.exe"
& $py -m unittest discover -s tests -t . -p 'test_*.py' -q
```

按修改范围选择测试，例如三种姿态模式和交互查看器：

```powershell
& $py -m unittest tests.test_simple tests.test_local_surface tests.test_sweep tests.test_bounded_wrist -q
& $py -m unittest tests.test_interactive_planning tests.test_pose_angles tests.test_view -q
```

`test_bounded_wrist.py` 保留历史名称，当前覆盖已退役姿态策略的拒绝、关节转动限制和历史轨迹执行门禁。
`test_sweep.py`、`test_fixed_path.py` 等还提供多个测试共享的模拟机器人和几何夹具，生产代码不得依赖这些测试辅助对象。

2026-12-02 将原 `planning/test_*.py` 迁入本目录，测试断言与覆盖范围保持不变。
旧命令 `python -m unittest planning.test_*` 改用对应的 `tests.test_*`；历史验收文档保留当时命令。
