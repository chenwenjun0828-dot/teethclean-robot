# Planning 开发工具

此目录保留可复用的独立实验和浏览器回归工具，不参与洁牙主流程。
它们调用现有规划、控制和展示能力，不作为 infrastructure 基础接口。
从项目根目录运行，输出使用 `outputs/` 下的新目录。

| 工具 | 用途 | 依赖 |
| --- | --- | --- |
| `circle_trajectory.py` | 自由空间 TCP 圆轨迹生成、IK/时序、碰撞和动力学验证，导出关节 JSON | 项目 Python 虚拟环境 |
| `check_pose_angles.cjs` | 查看器角度控件、渲染、姿态导出和页面布局回归 | 已启动的查看器、Node.js、Playwright 和 Chrome |
| `check_interactive_planning.cjs` | 规划任务提交、参数快照、取消和结果展示回归 | 已启动的 Session 查看器、Node.js、Playwright 和 Chrome |

## 圆轨迹实验

```powershell
$py = ".\.venv\Scripts\python.exe"
& $py -m planning.tools.circle_trajectory --out outputs/tcp_circle/my_run
& $py -m unittest tests.test_circle_trajectory -q
```

输出目录必须为空。默认半径 10 mm、目标时长 20 s；详细坐标、验证和 JSON 回放说明见
[Planning README](../README.md#主入口)。该工具只进行仿真，不连接真机。

## 浏览器回归

先在一个终端启动查看器：

```powershell
.\.venv\Scripts\python.exe -m planning.visualization.pose_angles --params config/planning_pose_angles.json
```

在能够加载 `playwright` 的 Node.js 环境中，用另一个终端运行所需检查。
以下网址应替换为查看器实际打印的网址；两个命令分别测试控件和规划任务。

```powershell
node planning/tools/check_pose_angles.cjs http://127.0.0.1:8765/ outputs/browser_checks/pose_run
node planning/tools/check_interactive_planning.cjs http://127.0.0.1:8765/ outputs/browser_checks/planning_run
```

第二个工具会运行一次可达性规划，并提交、取消一次完整规划；末尾加 `--full`
则等待完整规划验收。每次使用新输出目录。查看器本身不需要 Node.js 或 Playwright，
相关任务行为见[查看器说明](../visualization/README.md#真机-session-选参与规划)。
