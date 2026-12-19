# Tooth 9 真机力控阶段归档

- 日期：2026-12-19
- 范围：下颌前牙区 Tooth 9 唇侧局部弧段的关/开超声接触验证
- 约束：本归档只读实验日志、配置与相关代码；未改力控核心算法，未改 `30 ms` / `3.5 N` 护栏，未启动机械臂
- 统计口径：伺服段取 `phase=servo` 且 `sent=True`；接触段取 `Fn > 0.1 N`；稳态带取 `[target ± 0.15] N`

## 1. 实验背景与目标

本阶段使用感知会话 `20261217_231538`、下颌 `outer_front` 的 Tooth 9 唇侧局部弧段。这次没有跑完整颗牙 9。接触轨迹为 `outputs/tooth9_prep/standoff_0mm/trajectory.json`：

| 项目 | 实测值 |
| --- | --- |
| 源窗口 | `29.973397684–38.901542732 s` |
| 导出点数 / 时长 | `1418` / `9.728145048 s`（首尾各 `0.4 s` 零速停稳） |
| 规划 TCP 折线弧长 | `8.882 mm`（名义轨迹长度，不是贴牙后沿牙长度） |
| 起终点直线距离 | `6.667 mm` |
| 牙 9 唇侧曲线全长 | `9.867 mm`（`outer_front` 曲线 `tooth_id=9`） |
| 规划覆盖牙 9 曲线 | `8.444 mm`，末端约 `1.423 mm` 未纳入 |
| 贴牙后切平面净位移 | `5.725–6.036 mm`（四轮 `Fn > 0.1 N` 之后） |
| 贴牙后沿牙 9 弦切向 | `5.694–6.314 mm` |
| 感知牙 9 保留弧长 | `9.979 mm`（`continuous_gingival_line.json`） |
| 规划起点 TCP | `[0.45257194, -0.53993852, 0.15688208] m` |
| 规划终点 TCP | `[0.45336834, -0.54655758, 0.15692376] m` |
| 外法向 `normal_base` | `[-0.89584624, 0.08470335, 0.43621653]` |
| 轨迹 SHA256 | `e472c42b91ddf676a5ad64d62a4c8099c1cfd8b04968f9534502e3c89a2b2878` |

目标顺序为：关超声 `0.5 N` 先稳住接触，再关超声 `0.8 N`，然后开超声 `0.5 N` 与 `0.8 N` 验证。四轮定档运行分别为：

- `outputs/tooth9_contact_0p5N_5`
- `outputs/tooth9_contact_0p8N_1`
- `outputs/tooth9_ultrasonic_0p5N_1`
- `outputs/tooth9_ultrasonic_0p8N_1`

开超声贴牙前，在退开空载位做了 `31.993 s` 关/开超声观察，见 `outputs/tooth9_ultrasonic_air_check/summary.json`：原力最大 `2.684 N`，补偿残余最大 `0.074 N`，未超过预检门槛 `0.2 N`，也未超过 `3.5 N`。

## 2. 控制链路与关键代码

| 产物 / 代码 | 职责 |
| --- | --- |
| `control/real_force/run_real_force.py` | 真机入口。读取轨迹、重力标定和 execution-config，完成预检、`moveJ` 进场、`125 Hz` `servoL` 伺服与收尾停机。接触模式要求 `normal_reference`。 |
| `control/real_force/loop_logging.py` | 异步写 `force_loop_trace.csv`，结束时写 `run_summary.json`。缺失或非有限观测记为 `null`。 |
| `outputs/tooth9_prep/standoff_0mm/trajectory.json` | Tooth 9 贴牙名义轨迹。`tcp_pose` 参考系为 `planning_world`，source 门闩为 `execution_ready=true`、`robot_execution_allowed=true`、`simulation_only=false`。牙面/对颌避碰与动力学仍未验证。 |
| `outputs/new_calibration/gravity_calib.json` | 8 姿态静态重力标定。SHA256 `3ed73f11f5a0d7f9da29914992774ad19145c547c1122bf77b82747e24cc1996`。文件内 `deadband_N=0.0`；现场命令使用 `--deadband-n 0.10`。`run_summary.json` 未记录运行期死区字段。 |
| `outputs/tooth9_prep/APPROVED_CONTACT_EXECUTION.json` | 当前正式接触配置。`mode=contact`，`reviewed_by=qy`，`max_entry_distance_m=0.06`，`max_displacement_m=0.013`。SHA256 `c45184bf19e566b216c86f5ea38dc5508f27b034e6c5532ecd09502144e9024d`。 |

四轮 `run_summary.json` 中的导纳与护栏参数一致，仅目标力和行程上限随阶段变化：

- 伺服节拍：`rate_hz=125`
- 导纳：质量 `5 kg`，阻尼 `300 N·s/m`，滤波 `5 ms`，目标爬升 `0.4 s`，法向速度上限 `0.002 m/s`，法向加速度上限 `0.05 m/s²`
- 切向减速：`Ft > 0.5 N` 开始降速，`1.5 N` 停止进给
- 硬急停：原始合力与未滤波补偿合力 `> 3.5 N`
- 帧龄护栏：`max_force_age_s=0.03`
- 单步位移护栏：`max_step_m=0.0003`
- 预检卸载门槛：`unloaded_force_N=0.2`
- TCP 偏置：`[-0.0075307459120128595, -0.0009355646970991317, 0.2293510756640908, 0, 0, 0]`，`R_flange_tcp=I`，`T_base_planning_world=I`

正 `committed_offset_m` 沿外法向退让，负值表示向牙面压入。四轮接触段平均压入约 `8.95–10.04 mm`，最深压入 `9.56–10.72 mm`。这说明名义轨迹相对实际接触牙面整体偏外约 `9–10 mm`。接触终点相对规划终点的位移几乎全部落在内法向：关超声 `0.5 N` 终点内压 `8.145 mm`、侧向 `0.006 mm`；开超声 `0.8 N` 终点内压 `9.030 mm`、侧向 `0.002 mm`。

## 3. 配置演进记录

`max_displacement_m` 缺省为 `0.003 m`。首次 `0.5 N` 顶到 `-3 mm` 后，按批准方案把该字段做成 execution-config 可选项，并依次放到 `0.007`、`0.010`、`0.013`。`max_entry_distance_m` 按每次退开后的直线距离和 `moveJ` 实际弧长调整。下表数值来自各次 `run_summary.json`、逐拍日志和当时写入 summary 的 `entry_path_evidence`。

| 运行 | `max_displacement_m` | `max_entry_distance_m` | 退开 / 进场核对 | 结果 |
| --- | --- | --- | --- | --- |
| `tooth9_contact_0p5N_1` | `0.003`（字段缺省） | `0.03` | 悬空预演结束后，到起点直线 `18.10 mm`，最大关节差 `3.42°`；日志进场行程 `18.940 mm` | `completed`，但 offset 顶到 `-3.000 mm`，`Fn` 最大仅 `0.302 N` |
| `tooth9_contact_0p5N_2` | `0.007` | `0.06` | 退开后到起点直线 `50.16 mm`，最大关节差 `47.19°`；下颌/上颌间隙约 `46.5 / 39.1 mm` | `fault`：日志 ALIGN 行程 `60.025 mm`，超过 `60 mm`；`stop_confirmed=false` |
| `tooth9_contact_0p5N_3` | `0.007` | `0.06` | 复用了上一份退开证据；本轮日志进场起点距规划起点 `6.272 mm`，ALIGN 行程 `8.028 mm` | `completed`，offset 顶到 `-7.000 mm`；接触段 `Fn` 均值 `0.307 N`，稳态带占比 `31.2%` |
| `tooth9_contact_0p5N_4` | `0.010` | `0.05` | 退开 TCP `[0.43276, -0.54539, 0.17579] m`，到起点 `27.93 mm`，估计 `moveJ` 弧长 `28.80 mm`；日志 ALIGN 行程 `28.741 mm` | `completed`，短暂顶到 `-10.000 mm`；接触段稳态带占比 `90.7%`，终点 `Fn=0.708 N` |
| `tooth9_contact_0p5N_5` | `0.013` | `0.06` | 退开 TCP `[0.43584, -0.53931, 0.18816] m`，到起点 `35.48 mm`，估计弧长 `36.47 mm`；日志 ALIGN 行程 `36.742 mm` | `completed`，未顶限，定为关超声 `0.5 N` 档 |
| `tooth9_contact_0p8N_1` | `0.013` | `0.06` | 退开 TCP `[0.42217, -0.53166, 0.17509] m`，到起点 `36.39 mm`，估计弧长 `37.12 mm`；日志 ALIGN 行程 `37.991 mm` | `completed`，未顶限 |
| `tooth9_ultrasonic_0p5N_1` | `0.013` | `0.09` | 退开 TCP `[0.41682, -0.53757, 0.21255] m`，到起点 `66.20 mm`，估计弧长 `67.21 mm`；日志 ALIGN 行程 `67.594 mm` | `completed`，未顶限 |
| `tooth9_ultrasonic_0p8N_1` | `0.013` | `0.06` | 退开 TCP `[0.42068, -0.53329, 0.17034] m`，到起点 `35.25 mm`，估计弧长 `35.86 mm`；日志 ALIGN 行程 `37.233 mm` | `completed`，未顶限 |

`0.007 → 0.010` 的原因是 `7 mm` 行程不够建立稳定 `0.5 N`。`0.010 → 0.013` 的原因是 `10 mm` 仍会短暂顶限，且终点力冲到 `0.708 N`。放到 `13 mm` 后，四轮定档运行都保留了 `2.28–3.44 mm` 以上剩余行程。

## 4. 四轮定档运行对比

![四轮 Fn 跟踪与接触段分布](images/tooth9_fn_tracking.png)

![法向位移与剩余行程](images/tooth9_offset_margin.png)

![切向力、减速占比与原力峰值余量](images/tooth9_tangent_force.png)

![Tooth 9 局部弧段、法向、退开位与接触终点](images/tooth9_arc_overview.png)

![Tooth 9 局部弧段与对应轨迹](images/tooth9_segment_trajectory.png)

| 指标 | 关超声 0.5 N | 关超声 0.8 N | 开超声 0.5 N | 开超声 0.8 N |
| --- | --- | --- | --- | --- |
| 目录 | `tooth9_contact_0p5N_5` | `tooth9_contact_0p8N_1` | `tooth9_ultrasonic_0p5N_1` | `tooth9_ultrasonic_0p8N_1` |
| 状态 | `completed` | `completed` | `completed` | `completed` |
| `stop_confirmed` | `true` | `true` | `true` | `true` |
| 伺服拍数 | `4094` | `4133` | `4082` | `4091` |
| 实际 Hz | `124.485` | `124.529` | `124.581` | `124.562` |
| 整段 Fn 均值 / 标准差 / p95 / 最大 (N) | `0.422 / 0.190 / 0.561 / 0.581` | `0.689 / 0.276 / 0.858 / 0.876` | `0.425 / 0.185 / 0.560 / 0.619` | `0.688 / 0.275 / 0.865 / 0.933` |
| 接触段 Fn 均值 / 标准差 / p95 / 最大 (N) | `0.503 / 0.048 / 0.562 / 0.581` | `0.790 / 0.083 / 0.860 / 0.876` | `0.500 / 0.056 / 0.562 / 0.619` | `0.789 / 0.083 / 0.868 / 0.933` |
| 整段 `[target±0.15]` 占比 | `82.68%` | `83.76%` | `82.97%` | `83.30%` |
| 接触段 `[target±0.15]` 占比 | `98.57%` | `96.17%` | `97.64%` | `95.54%` |
| `committed_offset_m` 范围 (mm) | `-9.756 ~ +0.047` | `-10.589 ~ +0.027` | `-9.564 ~ +0.056` | `-10.715 ~ +0.020` |
| 接触段最小剩余行程 (mm) | `3.244` | `2.411` | `3.436` | `2.285` |
| `Ft` 最大 (N) | `0.553` | `0.598` | `0.524` | `0.543` |
| `feed_scale < 1` 占比 | `14.04%` | `27.20%` | `3.50%` | `10.76%` |
| `peak_raw_force_N` | `3.200` | `3.340` | `3.135` | `3.265` |
| 距 `3.5 N` 余量 (N) | `0.300` | `0.160` | `0.365` | `0.235` |
| `peak_external_force_N` | `0.882` | `1.142` | `0.911` | `1.154` |
| 终点 Fn (N) | `0.500` | `0.788` | `0.483` | `0.794` |
| 最大帧龄 (ms) | `14.132` | `18.867` | `18.379` | `18.617` |

四轮 `interval/read/compute/cycle/deadline` 告警计数均为 `0`，`limited_steps=0`。`run_summary.json` 仍记录了 `overruns`：分别为 `85`、`80`、`64`、`84`。这些 overrun 未升级为 20/30 ms 双层护栏告警，也未触发停机。

## 5. 关键结论与交接清单

### 5.1 静态偏置

名义 `standoff_0mm` 轨迹按感知曲线和名义 FK 生成，转换时 TCP 到曲线距离约 `0.49–1.14 mm`。真机建立目标力后，导纳需要再向内压入约 `9–10 mm`。可能成因包括：名义牙面与实际牙模表面的配准/重建偏差、TCP 与洁牙尖实际接触点偏差、以及未做牙面接触标定。当前证据只能确认“规划 TCP 弧段整体偏外，接触后实际 TCP 沿内法向跟上”，还不能单独判定是哪一项主导。

### 5.2 关/开超声耦合

- 空载开超声时，原力最大 `2.684 N`，补偿残余最大 `0.074 N`，对预检门槛影响很小。
- 贴牙后，开超声并未抬高原力峰值：`0.5 N` 档原力峰值从关超声 `3.200 N` 降到 `3.135 N`；`0.8 N` 档从 `3.340 N` 降到 `3.265 N`。
- 补偿外力峰值在开超声后略升：`0.5 N` 档 `0.882 → 0.911 N`，`0.8 N` 档 `1.142 → 1.154 N`。
- 开超声后切向减速更少：`feed_scale < 1` 占比在 `0.5 N` 档从 `14.04%` 降到 `3.50%`，在 `0.8 N` 档从 `27.20%` 降到 `10.76%`。
- 接触段 Fn 均值几乎不变：`0.5 N` 档 `0.503 / 0.500 N`，`0.8 N` 档 `0.790 / 0.789 N`。开超声 `0.8 N` 接触段最大 Fn 到 `0.933 N`，仍在 `[0.65, 0.95] N` 带内。
- 四轮原力峰值都低于 `3.5 N`。最紧余量是关超声 `0.8 N` 的 `0.160 N`。

### 5.3 收工归档目录

```text
docs/tooth9_force_control_archive.md
docs/tooth9_segment_record.md
docs/images/tooth9_fn_tracking.png
docs/images/tooth9_offset_margin.png
docs/images/tooth9_tangent_force.png
docs/images/tooth9_arc_overview.png
docs/images/tooth9_segment_trajectory.png
outputs/tooth9_prep/
outputs/new_calibration/gravity_calib.json
outputs/tooth9_contact_0p5N_1 .. _5
outputs/tooth9_contact_0p8N_1
outputs/tooth9_ultrasonic_air_check
outputs/tooth9_ultrasonic_0p5N_1
outputs/tooth9_ultrasonic_0p8N_1
```

`outputs/` 为运行产物目录。四轮定档日志索引如下。

| 文件 | SHA256 |
| --- | --- |
| `outputs/tooth9_contact_0p5N_5/force_loop_trace.csv` | `bb472731049ecd6252ad4a4db6db3dc8533444adff662aacc61dc7d4dfedb206` |
| `outputs/tooth9_contact_0p5N_5/run_summary.json` | `6147548e4833cfb33ca45bc03859bb0d3dcfbaf68ff8971647150b921f860d07` |
| `outputs/tooth9_contact_0p8N_1/force_loop_trace.csv` | `d8b1f8199fe3346be81ccb15629806e3e361d5808be96a47eb91afaec8a8ac7a` |
| `outputs/tooth9_contact_0p8N_1/run_summary.json` | `74d7a3e2bbd1aa6e1db2ccb867f0eb019e322bcadbc403597d5c173db65e5b16` |
| `outputs/tooth9_ultrasonic_0p5N_1/force_loop_trace.csv` | `49392f8b05d5bf25b44be20611d16502a7edd8179a82375a8b534a8a4762103f` |
| `outputs/tooth9_ultrasonic_0p5N_1/run_summary.json` | `65c70bfa95157e23cf26c80e34bd210829cfc13b4dacd3a57628710ff314344a` |
| `outputs/tooth9_ultrasonic_0p8N_1/force_loop_trace.csv` | `1bbb295a69063bdedf8d524cc8fc9cb01395f1a97f5c5f29c822a5b02b7bcdc3` |
| `outputs/tooth9_ultrasonic_0p8N_1/run_summary.json` | `68fa06b6c2515ff1c6aae9e292c0f72ed3fd04dbacc5bc754ba2b6d51e6a0240` |

### 5.4 后续换牙 / 重配准建议

1. 换牙或重新配准后，先重做只读 TCP/法向/进场核对，再单独放行新轨迹；不要直接复用 Tooth 9 的 `normal_base` 和 `0.013 m` 行程。
2. 新牙首次接触仍从关超声 `0.5 N` 开始，并按实际压入量决定是否调整 `max_displacement_m`。`3.5 N` 与 `30 ms` 护栏保持不变。
3. 若重配准后名义轨迹仍整体偏外，应先查 TCP、接触点和配准，再决定是否改规划偏置。
4. 当前正式接触配置仍指向 Tooth 9 `standoff_0mm`。换牙前不要用这份 `APPROVED_CONTACT_EXECUTION.json` 启动其他牙。
5. 本归档未包含空格急停、超力急停和实机洁治效果验收。最后一轮日志终点 TCP 为 `[0.46145870, -0.54732165, 0.15298665] m`，Fn `0.794 N`；本轮未读取当前机器人位姿。

## 6. 字段完整性与异常记录

四轮定档 CSV 均包含 `loop_logging.py` 规定的伺服字段，未发现缺失的 `normal_force_N`、`tangent_force_N`、`committed_offset_m`、`feed_scale`、`virtual_time_s`、`raw_si`、`force_unfiltered_base_N`。

需要交接时一并知情的记录：

- `run_summary.json` 不记录 `--deadband-n`。标定文件 `deadband_N=0.0`，现场命令文档写的是 `0.10`。
- `outputs/tooth9_prep/conversion_report.json` 仍保留转换当时的旧轨迹哈希 `576fa652...`，与当前已放行轨迹哈希 `e472c42b...` 不一致。执行门闩以当前轨迹文件和 execution-config 为准。
- `tooth9_contact_0p5N_2` 为进场行程超限故障，`stop_confirmed=false`，cleanup 记录 `stop_unconfirmed`。该次未进入伺服。
- `tooth9_contact_0p5N_3` 的 execution-config 仍复用了 `0p5N_2` 的退开证据文本；实际进场以该次日志起点为准。
- 四轮定档运行无 30 ms 帧龄告警，但 summary 中有非零 `overruns` 计数。
