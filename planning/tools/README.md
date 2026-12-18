# Planning 开发工具

下颌内外侧：[启动、调参、MuJoCo 回放与 JSON 结果说明](../../docs/integration/mandibular-cycle/README.md)。

此目录保留可复用的独立实验和浏览器回归工具，不参与洁牙主流程。
它们调用现有规划、控制和展示能力，不作为 infrastructure 基础接口。
从项目根目录运行，输出使用 `outputs/` 下的新目录。

| 工具 | 用途 | 依赖 |
| --- | --- | --- |
| `circle_trajectory.py` | 自由空间 TCP 圆轨迹生成、IK/时序、碰撞和动力学验证，导出关节 JSON | 项目 Python 虚拟环境 |
| `mandibular_screen.py` | 下颌六区必要条件初筛，不能作为完整规划或接触许可 | 项目 Python 虚拟环境 |
| `mandibular_six_region.py` | 使用自适应区域姿态搜索，逐区运行 full/contact 仿真并在六区全部通过后输出总路径 | 项目 Python 虚拟环境 |
| `check_pose_angles.cjs` | 查看器角度控件、渲染、姿态导出和页面布局回归 | 已启动的查看器、Node.js、Playwright 和 Chrome |
| `check_interactive_planning.cjs` | 规划任务提交、参数快照、取消和结果展示回归 | 已启动的 Session 查看器、Node.js、Playwright 和 Chrome |

## 内侧连续扫掠实验

`python -m planning.tools.outer_cycle --inner --out outputs/<新目录>` 运行 20261130_162655 内侧右后牙、前牙、左后牙的连续规划和无窗口 MuJoCo 位置控制仿真。复用外侧入口，不加 `--inner` 仍为外侧。可分区运行 `--inner --region inner_right`、`--inner --region inner_front`、`--inner --region inner_left`，再用相同输出目录运行 `--inner --assemble`。仅生成单区文件不会执行仿真。

每区一次完整参考扫掠，先抬起再撤离，区域间在口外换姿。三个角度相对局部牙面输入各最多调整 20°。基准离面 1 mm，通常上限 3 mm；前牙参考参数 49–57 mm 允许至 4.3 mm，左后牙 7–13 mm 允许至 6.5 mm。控制器检查全器械与双颌，不启用接触或力控。`reference.npz` 对应每个参考节点，`audit.json` 记录插值采样结果，`summary.json` 另记录离面超过 3 mm 的节点区间和 0.0004 rad 转场复核，`simulation_summary.json` 为三区控制结果。仅限本批仿真，离面绕行不代表接触洁治。

## 外侧连续扫掠实验

`python -m planning.tools.outer_cycle --out outputs/<新目录>` 为 `20261130_162655` 生成左后牙、前牙、右后牙各一条完整外侧轨迹，重载检查后串行运行 MuJoCo 无窗口位置控制。仅用于该批次仿真，不连接硬件。每个区域的 `0/` 目录含 `preview.npz`、`reference.npz`（参数 m、角度 °、离面 mm）、`audit.json` 及仿真日志。

也可分别执行 `--region outer_left`、`--region outer_front`、`--region outer_right`，共享同一新输出目录，再运行 `--assemble` 校验接缝及执行仿真。`summary.json` 是计划联播清单，`simulation_summary.json` 仅在三次位置控制均完成后写入。不要把联播文件交给实机或通用 `control.position --plan`。

局部牙面姿态相对原角度每轴最多调整 20°，基准离面 1 mm，前牙上限 2 mm，后牙 3 mm，节点预留 0.002 mm 插值余量。使用全工具非接触检查，无工作尖豁免。沿参考路径端点法向撤出，转场一为 30 mm，转场二为 20 mm。此为指定扫描的调优曲线，不能推广到其他患者、标定或工具；采样避碰不是连续安全证明。

## 下颌目标面初筛

`python -m planning.tools.outer_single_pass --region outer_left --out outputs/outer_left_check`
复查 20261130_162655 外侧单次扫掠的瓶颈点，区域可选 `outer_left`、`outer_front`、`outer_right`。
固定离面 1 mm，三角度各 ±20°、步长 2.5°，仅允许 TCP 所在独立工作尖部件在扫掠内部接触当前牙的支持面。
`screen.json` 记录工具禁碰和逆解拒绝数；`blocked_on_grid` 只表示所测网格内失败，不证明连续角度域无解。
本入口不生成轨迹、不修改默认碰撞策略，筛查通过也不代表机械臂避碰或执行验证通过。

`python -m planning.tools.mandibular_screen --out outputs/mandibular_screen_run` 使用新目录。
读取默认 session，按 TCP 1 mm 球内三角面的面积二阶矩估计末段轴，采用指向 TCP 的横向作为几何假设。
中点正反切向各试 0、5、10 度，离面为零；三角度在中点反解，不保证沿线实际工作角相同。
`candidates.json` 在筛查前冻结，`summary.json` 中每项记录首个被拒绝的受检点（优先端点、再中点）。
仅检查必要位姿与禁碰面；`needs_full_validation` 也不代表连续 IK、时序、动力学或临床验收。
测试：`python -m unittest tests.test_mandibular_screen -q`。

## 下颌六区完整仿真规划

`python -m planning.tools.mandibular_six_region --out outputs/<new-run>`
使用默认拍摄 session，按外侧左、外侧前、外侧右、内侧右、内侧前、内侧左顺序规划。
每轴在基准姿态 `[15,0,0]` 的正负 20 度内按 5 度建网格，优先接近 STL 末段工程外偏角 15 度。
`--probes-only` 仅检查每区 17 个独立点，按 0、0.5、1、2、3 mm 依次尝试法向偏移，
`--probe-budget 18` 指每档初筛最多尝试 18 组角度。`summary.json` 的 `reports[].probe_counts`
记录总数、通过数、零偏移通过数。`local_surface_orientation.probe_results` 记录关节、角度和拒绝原因。
初筛退出码 0 仅表示评估完成。零偏移不证明实际接触，离面解不算洁牙，点间不能直接插值。
不加 `--probes-only` 尝试完整规划，退出码 2 表示未完成；`--probe-budget 0` 关闭预算初筛，耗时较长。
未规划区域记为 `unplanned_regions`，不等同于已验证离面转移；当前不自动跨越失败区间。
只有六区均通过 full/contact、时序、动力学、重载及接缝检查才生成 `six_region_path.npz`。
当前重载器仍要求 5 度限幅，六区 20 度配置不满足这一条件；重载或拼接失败见 `assembly_error`。

Linux 下可用两个独立进程并行处理区域，在每个进程内复用双颌静态网格。默认串行；
`/proc/meminfo` 可用内存不足 3 GiB 时回退到串行。两个进程的峰值内存需求可能超过该值。

```bash
time .venv/bin/python -m planning.tools.mandibular_six_region --workers 2 --probe-budget 18 --out outputs/six_perf_run01
```

初筛加 `--probes-only` 并换新目录。每区结束即写 `<区域名>.json`，最终 `summary.json`
包含 `workers`、`batch_wall_s`（不含 Python 启动和最终汇总写盘）、每区 `region_wall_s`、
`timings_wall_s`、`search_collision_cache` 和 POSIX 进程历史峰值 `worker_maxrss_native`
（Linux 为 KiB）。并行区域耗时不可相加作为总耗时。完整冷启动以 `time` 的 real 为准。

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
