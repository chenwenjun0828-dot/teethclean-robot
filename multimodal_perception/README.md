# 多模态接触状态融合

本目录实现第 3 章用的闭环：异步多模态会话、几何与接触事件条件融合、两层安全速度，以及 day3 的离线回放。它不替代 `perception/` 里的口扫配准和区域路径。

所有命令都在仓库根目录 `D:\teethclean-robot` 执行。解释器直接用已有环境，不必 `conda activate`：

```powershell
Set-Location D:\teethclean-robot
$py = "D:\anaconda\envs\pytorch-gpu\python.exe"
```

数据、权重和图片都写在相对路径 `data/` 与 `outputs/` 下，所以工作目录必须是仓库根。

## 一条链路在做什么

```text
模拟会话（视觉 / 力 / 声音 / 几何，各有自己的时钟）
  -> 400 ms 因果滑窗
  -> 融合模型给出 S0–S3
  -> A 组只看硬阈值，C 组再按状态和可靠性调速度
  -> day3 画曲线，并在 MuJoCo 里沿上前牙唇面做运动学回放
```

四个状态：

| 标签 | 含义 |
| --- | --- |
| S0 | 非接触 |
| S1 | 正常牙面接触 |
| S2 | 沉积接触 |
| S3 | 危险异常（过力，或力看起来正常但贴近牙龈） |

划分固定为 day1 训练、day2 验证、day3 测试。滑窗只取 `[t - 0.4 s, t]`，不用未来帧。

## 目录里的文件

| 文件 | 作用 |
| --- | --- |
| `generate_mock_sessions.py` | 生成 3 天 × 4 段模拟会话，并画两张五轨预览 |
| `async_session_dataset.py` | 按 400 ms 切窗，对齐视觉、力、Log-Mel、几何和可靠性 |
| `fusion_model.py` | 融合网络和 E5 消融开关 |
| `test_model_and_latency.py` | 六种消融的前向/反向，以及视觉可靠性下降时注意力是否转移 |
| `train_eval_benchmark.py` | Macro-F1、准确率、15 箱 ECE |
| `train_on_sessions.py` | 训练 No-geom 与 Full，保存 Full 的最优权重 |
| `safety_controller.py` | A / C 两层速度指令 |
| `replay_closed_loop_day3.py` | 用 day3 回放 A、C，并保存对比图 |
| `render_replay_animation.py` | 二维示意图 GIF |
| `mujoco_replay.py` | 在 UR7e 场景里沿牙面做运动学回放 |

## 1. 模拟会话

```powershell
& $py multimodal_perception\generate_mock_sessions.py
```

写出 `data/multimodal_sessions/day{1,2,3}/session_01`–`session_04`。每段 8 秒。奇数段是过力，偶数段是近牙龈。预览图在 `outputs/mock_data_preview/`。

每个会话目录：

| 文件 | 内容 |
| --- | --- |
| `meta.json` | 日期、会话、工况、时长、各流采样率 |
| `labels.npz` | 50 Hz 的 `timestamps_s`、`states` |
| `vision_frames.npz` | 30 Hz、64×64 RGB，约 3% 丢帧，以及 `rho_v` |
| `force_stream.npz` | 200 Hz 六维力 `wrench_6d` 和 `rho_f` |
| `audio_48k.wav`、`audio_meta.json` | 48 kHz 单声道，以及声学可靠性 |
| `robot_geom.npz` | 125 Hz 的 6 维几何 `[d_g, d_s, theta, kappa, v_t, r_g]` |

几何在文件里是米和弧度。`d_g`、`d_s`、`v_t` 进模型前会再乘 250、300、200。危险在当前数据里是阶跃：过力时 `Fz` 从约 1 N 跳到约 2.55 N，近牙龈时 `d_g` 从约 2.2 mm 跳到约 0.35 mm。

## 2. 融合模型

```powershell
& $py multimodal_perception\test_model_and_latency.py
& $py multimodal_perception\train_on_sessions.py
```

`GeometryEventReliabilityFusion` 的默认宽度是 128。视觉是轻量 ResNet，力是因果 TCN，声音是 Log-Mel CNN，几何是 MLP。一个 400 ms 窗口编成 12 个视觉 token、20 个力 token、20 个声音 token。注意力分数是

```text
e = q^T k / sqrt(d) + b_time(t - tau) + lambda_e * c(tau) + log(rho + eps)
```

`FusionConfig` 里四个开关对应消融：`geom_mode` 取 `query`、`concat` 或 `none`，以及时间偏置、事件偏置、可靠性门控。训练用 AdamW，交叉熵 `label_smoothing=0.05`，最多 15 个 epoch，按 day2 Macro-F1 留最优。Full 的权重写到 `outputs/checkpoints/full_model_best.pt`。day3 的指标以这次带平滑的权重为准，不要和更早一次未平滑的 F1 混在一张表里。

Log-Mel 用 NumPy 和 SciPy，不依赖 librosa 或 torchaudio。本环境没有 pytest，测试用 `unittest`。

## 3. 安全速度

`TwoLayerSafetyController` 不改力设定，只给出沿轨迹的 `v_cmd`（mm/s）和停留倍率。

- A 组：平时固定 4 mm/s。`Fz ≥ 2.4 N` 或 `d_g ≤ 0.45 mm` 后锁存，之后一直以 −1.5 mm/s 回退。
- C 组：同样的硬阈值仍然锁存。没锁存时，用状态概率、置信度、`rho` 和牙龈距离把速度压到 0.5–4 mm/s。S2 会把停留倍率设为 1.8。当前实现里，高置信 S3 只把速度降到 0.2 mm/s，不会单独发起回退。

因为危险是阶跃，A 和 C 会在同一次采样上碰到硬阈值，然后一起锁存。这组数据不能用来说明「C 在硬阈值之前就回退」，也不能说明「可靠性已经在改速度」。水雾或水流只拉低一个模态时，回放里的 `rho` 仍是各 token 的平均，通常还高于 0.35。

## 4. 回放

曲线和二维示意图：

```powershell
& $py multimodal_perception\replay_closed_loop_day3.py
& $py multimodal_perception\render_replay_animation.py
```

`replay_session_01.png`、`replay_session_02.png` 和 `replay_session_01.gif`、`replay_session_02.gif` 都在 `outputs/closed_loop_day3/`。GIF 是示意图，牙和针尖不是场景网格。

MuJoCo 回放使用场景里的上颌网格，针尖沿唇侧牙釉质折线移动。关节由逆运动学直接赋值，没有接触动力学，牙面也不会因力变形。开头的 S0 会让洁牙器停在牙外约 12 mm，进入接触后针尖才贴到上前牙。

只看第一段 C 组，并打开窗口：

```powershell
& $py -m multimodal_perception.mujoco_replay --view --sessions session_02 --groups C
```

不打开窗口时，默认把 day3 的 `session_01`、`session_02` 各导出 A、C 两个 GIF：`mujoco_session_01_A.gif` 这一类文件。`--fps` 默认 10。

相关检查：

```powershell
& $py -m unittest tests.test_mujoco_replay tests.test_replay_animation -v
```

## 读结果时不要跨过去的边界

- 训练、验证、测试按天分开，窗口不看未来。
- 闭环图和论文表格使用 `full_model_best.pt` 这一次平滑训练。
- A/C 对比目前能展示的是 S0/S2 的速度差和 S2 停留，不是抢先回退。
- MuJoCo 窗口里的贴牙是运动学贴合，用来看轨迹和状态，不代替力控接触实验。
