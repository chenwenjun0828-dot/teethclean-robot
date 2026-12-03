# Perception 主目录代码按职责归类

- 状态：已实施，验证完成（保留已知失败及一次未稳定复现的配准失败记录）
- 日期：2026-12-02
- 问题与目标：主目录仍有 8 个具体功能/基础能力文件，与跨模块总入口混排。按仿真采集、配准、区域、session 和共用基础能力归类，保留唯一算法实现及当前数值行为。
- 审核记录：本会话已提交本文链接、目录映射、旧导入退役和验收范围；用户明确回复“好的，实施”，批准本方案。

## 范围与目标布局

```text
perception/
├── __init__.py
├── workflow.py                    # 跨子模块总入口与 PerceptionResult
├── README.md
├── ARCHITECTURE.md
├── infrastructure/                # 共用几何与文件读写，不导入业务模块
│   ├── __init__.py
│   ├── transforms.py              # 唯一刚体矩阵校验
│   ├── camera_geometry.py         # 内参、深度反投影和坐标变换
│   ├── polylines.py               # CSV/OBJ 线数据读取、排序、长度和距离
│   └── io.py                      # 原有采集文件加载、哈希、JSON/点云读写
├── simulation/
│   ├── __init__.py
│   └── camera.py                  # MuJoCo RGB-D、掩膜、仿真采集保存
├── sessions/
│   ├── __init__.py                # 明确导出 session 加载 API
│   └── loader.py                  # 已发布 optical 包、拍摄关节、链审计
├── registration/
│   ├── config.py                  # 原有相机/配准配置与颌名称解析
│   ├── paths.py                   # RegisteredPaths、配准线到世界坐标
│   ├── regional.py                # 六区域源数据的仿真采集配准适配
│   └── …                         # 保留已有配准算法、评价和入口
├── regions/
│   ├── names.py                   # 唯一六区域名称/顺序
│   ├── sources.py                 # 固定六区域源数据加载与对齐评价
│   └── …                         # 保留现有区域构建与 PreparedRegion
├── gingival_extraction/           # 保留现有提取实现
└── tooth_segmentation/            # 保留现有分割实现
```

## 原文件映射与设计

| 当前文件 | 归类方式 |
| --- | --- |
| `frames.py` | 移至 `infrastructure/camera_geometry.py`，保留相机容差转发和原函数行为 |
| `transforms.py` | 移至 `infrastructure/transforms.py`，不再新增其他校验实现 |
| `region_names.py` | 移至 `regions/names.py`，仍只有一份区域元组 |
| `regional_paths.py` | 移至 `regions/sources.py`，保留数据结构、顺序和来源校验 |
| `regional_registration.py` | 移至 `registration/regional.py`，保留捕获新帧后配准的流程 |
| `session.py` | 移至 `sessions/loader.py`，调用方统一从 `perception.sessions` 导入公共 API |
| `gingival_line.py` | `read_xyz/read_topology/path_length/polyline_distances/ordered_chains` 归入 `infrastructure/polylines.py`；`RegisteredPaths/load_registered_paths` 归入 `registration/paths.py` |
| `global_camera.py` | 仿真捕获、深度/ROI 掩膜及 `save_capture` 归入 `simulation/camera.py`；`load_config/jaw_names/JAWS/PROJECT_ROOT` 归入 `registration/config.py`；`file_hash/write_json/ensure_empty_directory/make_cloud/save_cloud/load_capture` 归入 `infrastructure/io.py` |
| `workflow.py` | 保留在主目录，只更新内部导入；原公开入口及 `PerceptionResult` 名称保留 |

`infrastructure/io.py` 仅承接现有文件读写能力，不合并 `regions/io.py` 的 `Inputs`、
`dump`、`fingerprint` 或规划转发接口；不顺带扩展 K05/O05 的重构范围。
不重建已退役的真实相机 acquisition/calibration/tools，不引入硬件 SDK。

## 依赖与接口

- 基础能力不依赖 simulation、registration、regions、sessions、planning 或 control。
- `registration/config.py` 是纯配置解析，不导入配准算法或仿真；仿真采集只复用其颌名称解析。
- 通用配准/评价从基础 IO 读取已保存数据，不为文件读取依赖 MuJoCo 渲染模块。
- 线距离放在共用折线模块，区域拟合不再为调用一个距离函数而导入整套注册线加载。
- `regions/__init__.py` 沿用仓库已有的按需导出模式，公开名称不变，避免导入
  `regions.names` 或 `regions.sources` 时因父包提前加载整个区域构建而出现循环依赖或无关重依赖。
- `sessions` 导出当前 session 常量、数据类和公开加载函数；私有审计函数留在 loader 内。
- 主目录旧的 8 个功能文件在迁移完成后删除，不保留转发壳或平行实现。
- 仓库内 perception、planning、pipeline、tests 的导入、mock patch 目标及当前文档一起更新。
  仓库外脚本如使用旧导入路径，需要按上表迁移；CLI 参数和已有 JSON/NPZ 产物不变。
- 调整迁移文件基于 `__file__` 的项目根目录计算，确保默认配置/输入仍指向原项目资产。

## 选择依据

考虑过整文件机械移动、全部集中到公共目录，以及按实际职责归类三种方式。
整文件移动会让通用配准依赖仿真采集、区域距离工具依赖配准加载；全部集中又无法体现职责。
因此只拆分两个已有混合文件，其余整文件迁移，保留总入口，控制拆分范围。

## 兼容性、风险与不变项

- 本轮有意改变上述 Python 导入路径；不引入长期兼容层，仓库内调用一次迁移完成。
- 不改变算法、默认参数、阈值、处理顺序、单位、坐标链、来源指纹、区域输出或执行就绪条件。
- 不重命名正式资产、配置键、CLI 命令和产物，不迁移测试目录，不升级依赖。
- 主要风险为循环导入、包级导出改变、项目根目录解析偏移，以及测试 patch 仍指向旧模块。
- `RegisteredPaths` 和 session 数据类的 Python 模块归属会改变；正式存储为 JSON/NPZ，
  不在本轮提供历史 Python pickle 的兼容加载。历史记录及资产文档不批量改写。
- 其他开发者已有修改和前几轮未提交差异必须保留，按当前工作树迁移，不能从 Git HEAD 覆盖。

## 实施步骤

1. 在仓库外保存本轮文件快照、资产哈希与数值基线，记录工作区状态和现有测试失败。
2. 迁移基础能力并拆分两个混合文件，使用函数/类体 AST 对照检查只改变归属与导入。
3. 迁移区域定义、源线、区域配准和 session，维护轻量导入与公开导出。
4. 同步全部仓库内调用、测试 patch 和当前文档，删除原文件，核对无残留运行时导入。
5. 执行下述回归，补充实际验证结果和最终目录说明。

## 验证与验收

- 改前/改后对照 1130 双颌十二区、变换链、关节及仿真记录；数值逐元素相同。
- 下颌六区重新构建对照标签、曲线、法向、支撑平面、来源；保留上颌 inner_left 已有覆盖率失败，不调整门槛。
- 验证源线读取顺序、毫米/米约定、CSV/OBJ 拓扑、折线距离、相机反投影及既有两组变换容差。
- 现有感知/配准/区域/session/契约测试和 planning 测试发现按影响范围运行。
- pipeline dry-run、配准/区域/分割 CLI help、1130 geometry-only 导出与回放均可运行。
- 验证导入基础数学、区域名称和配置时不加载 MuJoCo/SDK/区域构建；无循环导入，无 perception 到 planning/control 的依赖。
- 现有配置位置、相对路径搬移/换 CWD、来源防篡改检查保持有效，全部正式资产字节哈希不变。
- 扫描旧运行时导入和当前说明，检查本轮差异、未跟踪文件及 `git diff --check`。
- 已确认的 7 处历史接触测试失败继续如实报告；不借目录重构修改碰撞或测试预期。
- 审核阶段仅新增本文；以下实施与回归均在用户明确批准后进行。

## 实施结果与验证记录

已完成上表全部迁移与两个混合文件的职责拆分。主目录仅保留 `__init__.py`、
`workflow.py` 和两份模块说明；8 个旧功能文件及其直接对应的旧字节码已移除，
不保留旧导入转发壳。仓库内调用方、测试 patch 和当前文档已更新。
新增的三个子模块均有职责说明；没有新增依赖，也未改动正式资产或配置。

### 等价性与边界

- 仓库外保存实施前快照、工作区状态及数值基线；45 个迁移函数/类的 AST 完全相同。
- 改前/改后数值对照：1,571 个数组、126,774 个标量完全相同，包括双颌 1130
  变换链、十二区 session、区域重建及场景记录。上颌 `inner_left` 的既有
  `Insufficient retained source coverage for tooth 3` 仍保持原样，没有放宽覆盖率。
- 509 个正式资产文件的 SHA-256 与本轮实施前完全一致。
- 新增 `tests/test_perception_module_layout.py`，在独立进程验证基础能力/源数据/配置
  不加载渲染器或区域构建、已保存数据 IO 不加载仿真入口，以及 session/region 两种
  导入顺序均可加载当前公开 API 和默认 session。3 个测试全部通过。
- 扫描 perception、planning、pipeline、tests、配置和当前说明，无旧运行时导入。
  44 个本轮涉及的 Python 文件语法检查通过，`git diff --check` 通过。

### 实际回归

- 现有感知、配准、区域、session 及契约相关回归：改前 78 个通过，改后 78 个通过。
  其中包括实际的 1130 geometry-only CLI 导出与回放，以及来源防篡改检查。
- 新增导入边界回归：
  `.\.venv\Scripts\python.exe -m unittest discover -s tests -p 'test_perception_module_layout.py' -q`
  ——3 个通过。
- `.\.venv\Scripts\python.exe -m unittest discover -s planning -t . -p 'test_*.py' -q`
  ——189 个通过。
- `.\.venv\Scripts\python.exe -m pipeline.run --params config/pipeline_outer_front.json --dry-run`
  ——通过；此项仅验证参数和输入检查，不代表轨迹可执行。
- `python -m perception.registration --help`、`python -m perception.regions --help`、
  `python -m perception.tooth_segmentation --help` 均正常退出，均使用项目虚拟环境。
- `.\.venv\Scripts\python.exe -m unittest discover -s tests -p 'test_*.py' -q`
  ——两次均运行 495 个测试、跳过 1 个。第二次只出现实施前已复现的 7 处接触断言失败：
  `LoadedContactSupportRegressionTests` 的曲面邻域 6 个 layer 子测试和过量穿透的
  `contact_verified` 断言。未修改碰撞、接触保护或测试预期。

### 配准波动与限制

首次全仓库回归除上述 7 处外，还出现一次
`AutomaticPipelineTests.test_automatic_pipeline_preserves_registration_and_stops_if_planning_rejects`
的 fitness 失败（0.185232，原门槛 >0.8）。该用例此前在改前、改后局部回归均通过；
随后在实施前快照与当前代码分别连续运行 3 次，均通过，第二次全仓库回归也通过此用例。

额外隔离捕获两版送入自动配准的数据：扫描点、相机点、扫描颜色逐元素完全相同，
全部配准参数相同。相机颜色有 5 个通道值相差一个 8 位灰阶；自动配准采用几何法向及
FPFH，不使用颜色。`automatic.py` 除导入位置外的 AST 完全相同。这些结果未显示
本轮迁移改变了配准输入几何或算法，但没有单独证明首次失败的根因；保留该偶发失败记录，
不声称配准稳定性问题已修复。

全仓库回归尚未全绿；本次目录迁移不包含接触算法或配准稳定性修复，也不构成真实相机、
实机或完整动力学执行验收。仓库外旧脚本需迁移 Python 导入路径，历史 pickle 不提供兼容。
工作区既有改动及并行更新的两份 planning 方案均已保留，没有将其归为本轮实施内容。

## 回退方式

依照本轮仓库外快照逐文件撤回迁移和导入变化，不做全仓库 reset/clean；保留此前
清理、已删除分支、其他工作区修改和正式资产。临时诊断源码只在仓库外创建。
