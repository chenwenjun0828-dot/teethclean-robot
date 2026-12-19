# Tooth 9 本次弧段与轨迹位置

图：`docs/images/tooth9_segment_trajectory.png`

## 跑的是哪一段

这次没有跑完整颗牙 9，只跑了下颌 `outer_front` 牙 9 唇侧的一段局部弧。

- 感知会话：`20261217_231538`
- 颌位 / 区域：下颌 `outer_front`
- 牙号：`tooth_id=9`
- 沿唇侧曲线的邻牙顺序：`10 → 9 → 1`
- 牙 9 唇侧全段弧长：`9.867 mm`，共 `85` 个曲线点
- 规划轨迹覆盖牙 9 曲线：`8.444 mm`
- 牙 9 末端未纳入规划：`1.423 mm`
- 外法向：`[-0.89584624, 0.08470335, 0.43621653]`

`8.882 mm` 是规划 TCP 折线长度。此前写的 `7.7–7.9 mm` 是把压入后的 TCP 投影到牙 9 曲线参数上的跨度，不是净切向位移。

贴牙后（`Fn > 0.1 N`）TCP 净位移：

| 运行 | 切平面位移 | 沿牙 9 弦切向 | Y 方向 |
| --- | --- | --- | --- |
| 关超声 `0.5 N` | `5.725 mm` | `5.694 mm` | `-5.780 mm` |
| 关超声 `0.8 N` | `6.027 mm` | `6.274 mm` | `-6.192 mm` |
| 开超声 `0.5 N` | `5.839 mm` | `5.877 mm` | `-5.922 mm` |
| 开超声 `0.8 N` | `6.036 mm` | `6.314 mm` | `-6.214 mm` |

## 对应轨迹在哪里

- 规划轨迹：`outputs/tooth9_prep/standoff_0mm/trajectory.json`
- SHA256：`e472c42b91ddf676a5ad64d62a4c8099c1cfd8b04968f9534502e3c89a2b2878`
- 父轨迹：`outputs/offline_unverified/standoff_0mm/trajectory.json`
- 父轨迹 SHA256：`8020b46d6a556c98d916bbc28490b1d0ad8cab27e36494ab223a3b1a2978f827`
- 父轨迹截取窗口：`29.973397684–38.901542732 s`
- 父轨迹截取索引：`4311–5726`
- 规划 TCP 折线弧长：`8.882 mm`
- 规划起点 TCP：`[0.45257194, -0.53993852, 0.15688208] m`
- 规划终点 TCP：`[0.45336834, -0.54655758, 0.15692376] m`
- 坐标系：`planning_world`，与控制器基座重合；图中坐标为毫米

## 四轮实际执行日志

- `outputs/tooth9_contact_0p5N_5/force_loop_trace.csv`
- `outputs/tooth9_contact_0p8N_1/force_loop_trace.csv`
- `outputs/tooth9_ultrasonic_0p5N_1/force_loop_trace.csv`
- `outputs/tooth9_ultrasonic_0p8N_1/force_loop_trace.csv`

图中浅红线是牙 9 全段，红线是规划覆盖到的局部，虚线是未跑到的末端。蓝线是规划 TCP。彩色粗线是贴牙后的实际 TCP。图上此前标题写的 `7.7–7.9 mm` 已改为切平面净位移。

机器可读记录：`docs/tooth9_segment_record.json`
