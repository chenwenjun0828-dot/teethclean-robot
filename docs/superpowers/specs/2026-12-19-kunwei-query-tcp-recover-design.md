# 坤维 query 模式 TCP 快应答与短超时自愈
- 状态：已批准
- 问题与目标：阶段 2 第 7 次 `outputs/new_air_run_7` 与第 9 次 `outputs/new_air_run_9` 都在空中伺服约 20–30 s 后因力帧龄护栏停机。第 9 次停机前最后 10 拍帧龄为 7.175、7.461、3.632、4.632、7.426、7.232、5.648、13.734、21.666、29.627 ms；最后 3 拍复用同一力样本。摘要 `max_sample_age_s=29.627 ms` 是观测时刻帧龄，随后伺服内再次检查时超过 30 ms，原因仍是 `Force sample age outside watchdog limit`。两次运行日志都没有 `last_error` 字段。目标是在不放宽 30 ms 力帧龄、3.5 N 硬急停和双层 20/30 ms 计时护栏的前提下，让 `mode="query"` 在偶发 Delayed ACK、半帧或错帧后能在 20 ms 内重新拿到新帧。
- 范围：
  - 涉及：`control/hardware/kunwei.py`、`control/real_force/README.md`、`tests/test_real_force_core.py`
  - 不涉及：不改 30 ms / 3.5 N / 0.3 mm 护栏；不改 `run_real_force` 调度与停机判定；不改 `stream` 默认读超时 100 ms；不启动机械臂；不改标定文件和空中轨迹；本轮不做网口盒 UDP 或 RS485 更换。
- 设计：
  1. `start()` 已设置 `TCP_NODELAY=1`，保持不变。Linux 上若存在 `socket.TCP_QUICKACK`，连接后以及每次成功 `recv` 后设置 `TCP_QUICKACK=1`。该选项在 Linux 上不粘滞，必须在收包后重设。
  2. 构造默认 `read_timeout_s=.1` 保持不变，供 `stream` 和连接阶段使用。`query` 进入运行循环后，把 socket 读超时改为 10 ms。预热仍用调用方传入的读超时，避免上电后首帧尚未刷新时误失败。现有单测显式传入 `read_timeout_s=.05` 时，预热继续用 50 ms；运行循环仍改为 10 ms。
  3. `query` 读线程改为带缓冲的帧同步。2026-12-19 现场只读探测 8 帧，回包帧头均为 `49 AA`，帧尾均为 `0D 0A`；重同步按 `49 AA` 搜索，不按 stream 的 `48 AA`。超时、半帧或错帧时丢弃无法同步的残字节，不发布坏帧，也不把采集线程停掉。随后立即再发一次 `0x49`。原有 8 ms 周期询问保持不变。
  4. 断线、socket 错误仍写入 `last_error` 并停止采集。断开后不刷新旧时间戳，不自动重连。非有限载荷仍如实发布，交给现有护栏。
  5. 传感器对象暴露 `timeout_requery_count`、`resync_count` 和 `last_error`。不在运行摘要里新增字段。
- 选择依据：第 7、9 次都是力样本停更约 30 ms，主循环间隔未超 20 ms。当前 query 读超时 100 ms，半帧超时会丢掉局部缓冲且不重同步；错帧会直接停采集。发送线程虽已每 8 ms 询问，但读侧卡住或失步时，新帧时间戳不会刷新。先做本机 TCP 快应答、10 ms 读超时和读侧重同步，用 120 s 只读压测判断是否还有硬件级 30 ms 尖峰。
- 兼容性与风险：不传 `mode` 的 `stream` 调用方读超时和连续流解析保持原样。`query` 错帧从“停采集”改为“丢弃并继续”，坏帧仍不发布。10 ms 超时可能增加重问次数，但不改变 8 ms 询问周期的上限节奏。若压测仍出现超过 30 ms 的帧龄尖峰，再评估采集盒或串口链路，不在本次放宽护栏。
- 实施步骤：
  1. 在 `kunwei.py` 增加 Linux `TCP_QUICKACK` 重设，query 运行循环改 10 ms 读超时。
  2. 改 query 读循环：缓冲、重同步、超时/错帧丢弃残包并重发 `0x49`。
  3. 更新 README 中 query 超时与恢复说明。
  4. 补离线单测：`TCP_NODELAY` 仍设置；query 运行超时改为 10 ms；错帧不发布且后续好帧可恢复；半帧超时后可继续。
- 验证与验收：
  - `python3 -m unittest tests.test_real_force_core tests.test_real_force_transport_gravity tests.test_real_force_loop tests.test_keyboard_hardware -q`
  - 批准后另做 120 s 传感器只读压测：`mode="query"`，不连接机器人。统计帧数、平均频率、采样时刻帧龄的 p50/p95/p99/max，以及超过 20 ms 和 30 ms 的次数。压测脚本放在仓库外。
  - 通过条件：离线测试通过；120 s 内 0 次超过 30 ms 且 max < 20 ms。未满足则只汇报，不启动空中试手。
- 回退方式：撤回本次 `kunwei.py`、README 和测试改动；保留 `outputs/new_air_run_7` 与 `outputs/new_air_run_9` 日志。
- 审核记录：2026-12-19，本会话开发者 qy 批准本方案。范围包括 `kunwei.py` 的 TCP_QUICKACK、query 运行期 10 ms 读超时、按实测 `49 AA` 帧头重同步、超时/错帧后重查且不停采集线程，以及暴露超时重查次数、重同步次数和 `last_error`。保持 30 ms 力帧龄、3.5 N 硬急停和双层 20/30 ms 计时护栏不变。本轮不启动机械臂。先跑离线测试，再做 120 s 传感器只读压测。
