"""Validate and publish one portable four-trajectory MoveIt directory."""

import json
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

from control.hardware.ros_export import source_gates
from control.hardware.standalone_pack import pack_standalone
from control.hardware.standalone_plain import POINT_FIELDS
from control.hardware.trajectory_contract import (execution_blockers, load_bundle, read_json,
                                                  sha256, write_json)
from planning.infrastructure.io import verify_fingerprints
from .sources import STANDOFFS, check_plan

SCRIPT = 'ur7e_saved_trajectory_executor.py'
UR_RTDE_SCRIPT = 'ur7e_ur_rtde_trajectory_executor.py'


def inspect_plain(folder, relative, points, duration, *, script=SCRIPT):
    """Run only the generated offline inspector, using the final relative layout."""
    result = subprocess.run(
        [sys.executable, '-I', '-X', 'utf8', script, 'inspect', '--trajectory', relative],
        cwd=folder, capture_output=True, encoding='utf-8', timeout=120)
    if result.returncode:
        raise ValueError(f'Offline inspect failed for {script} ({relative}): {result.stderr or result.stdout}')
    info = json.loads(result.stdout)
    if (info['status'] != 'offline_checks_passed' or info['motion_sent'] is not False
            or info['points'] != points or info['original_duration_s'] != duration):
        raise ValueError(f'Unexpected offline inspection for {script} ({relative})')


def file_record(folder, path):
    return dict(path=path.relative_to(folder).as_posix(), bytes=path.stat().st_size,
                sha256=sha256(path))


def _place_shared_script(script, shared, expected_sha256, label):
    if sha256(script) != expected_sha256:
        raise ValueError(f'Generated {label} script fingerprint changed')
    if shared.exists():
        if sha256(shared) != expected_sha256:
            raise ValueError(f'{label} scripts differ between standoffs')
        script.unlink()
    else:
        script.rename(shared)


def pack_one(source, folder, name, curve, offline):
    """Keep one identical MoveIt script and one ur_rtde script; verify plain points against export."""
    target = folder / name
    built = pack_standalone(source, None, target, backend='moveit', format='plain',
                            allow_geometry_only=offline)
    _place_shared_script(target / SCRIPT, folder / SCRIPT, built['script_sha256'], 'MoveIt')
    path = target / 'trajectory.json'
    plain = read_json(path)
    points = curve.record['points']
    if (set(plain) != {'joint_names', 'points'} or plain['joint_names'] != curve.names
            or len(plain['points']) != len(points)
            or any(actual != {key: original[key] for key in POINT_FIELDS}
                   for actual, original in zip(plain['points'], points))):
        raise ValueError(f'Plain trajectory differs from export: {name}')
    record = file_record(folder, path)
    if record['sha256'] != built['plain_trajectory_sha256']:
        raise ValueError(f'Plain trajectory fingerprint changed: {name}')
    with TemporaryDirectory(dir=folder, prefix='.rtde-') as rtde_tmp:
        rtde_target = Path(rtde_tmp) / name
        rtde_built = pack_standalone(source, None, rtde_target, backend='ur_rtde', format='plain',
                                     allow_geometry_only=offline)
        if rtde_built['plain_trajectory_sha256'] != record['sha256']:
            raise ValueError(f'ur_rtde plain trajectory differs from MoveIt export: {name}')
        _place_shared_script(rtde_target / UR_RTDE_SCRIPT, folder / UR_RTDE_SCRIPT,
                             rtde_built['script_sha256'], 'ur_rtde')
    inspect_plain(folder, record['path'], len(points), curve.duration, script=SCRIPT)
    inspect_plain(folder, record['path'], len(points), curve.duration, script=UR_RTDE_SCRIPT)
    return record


def package_one(root, folder, report, row, offline):
    mm = row['standoff_mm']
    name = f'standoff_{mm}mm'
    plan_dir = root / 'planning' / name
    plan = check_plan(plan_dir, Path(report['session']), report['parameters'], mm,
                      report['check_mode'], report['manifest_sha256'])
    request = read_json(plan_dir / 'request.json')
    verify_fingerprints(request)
    verify_fingerprints(plan)
    source = root / 'ros_export' / name / 'trajectory.json'
    curve, audit, manifest = load_bundle(source)
    for filename in ('request.json', 'planning_report.json'):
        if manifest['snapshots'][filename] != sha256(plan_dir / filename):
            raise ValueError(f'{name}: export belongs to another plan')
    blockers = execution_blockers(curve, audit)
    if (curve.record['source'] != source_gates(plan, request)
            or blockers != row['execution_blockers'] or blockers != audit['execution_blockers']
            or (blockers and not offline) or audit['trace_audit']['passed'] is not True
            or (audit['transfer_audit'] is not None and audit['transfer_audit']['passed'] is not True)
            or audit['points'] != row['points'] or row['points'] != len(curve.times)
            or audit['duration_s'] != row['duration_s'] or row['duration_s'] != curve.duration):
        raise ValueError(f'{name}: inconsistent export or failed audit')
    record = pack_one(source, folder, name, curve, offline)
    summary = dict(standoff_mm=mm, motion_mode=plan['motion_mode'], trajectory=record,
                   points=len(curve.times), duration_s=curve.duration,
                   source=curve.record['source'], execution_blockers=blockers,
                   export_sha256=audit['trajectory_sha256'], offline_checks_passed=True,
                   export_report_sha256=sha256(source.parent / 'export_report.json'))
    identity = {key: request[key] for key in
                ('perception_session', 'scene', 'robot_model', 'oral_settings', 'inputs')}
    return summary, identity


def write_instructions(folder, offline, tool_tcp_flange_mm=None):
    scope = (
        '> **注意（`offline_unverified`）**：本包仅验证了机器人自碰撞、几何限速与 10 ms 插值，'
        '未验证牙面/对颌避碰与动力学，且保留来源限制（`hardware_execution_ready=false`）。'
        '如需现场试验，必须先由负责人独立核对设备、工具、标定、配准、起点与安全距离，建议先从 `standoff_3mm` 空跑并全程准备实体急停。'
        if offline else
        '离线打包通过。现场仍须核对设备、工具、标定、配准、起点和授权。'
    )
    retiming_note = (
        """
### 倍速运行（仅 `offline_unverified` 支持 `--speed-factor`）

本包生成的两个脚本默认 `ALLOW_RETIMING=True`。减速（如 `--speed-factor 0.5`）可直接附加；**加速（如 `--speed-factor 2`）必须同时显式传入六轴速度/加速度上限**以通过连续五次样条 Bernstein 包络审计（原规划保守上限为速度 `0.3 rad/s`、加速度 `0.8 rad/s²`）：

```powershell
# 示例：ur_rtde 按 2 倍速离线审计与执行（MoveIt 脚本参数相同）
$file = "standoff_3mm/trajectory.json"
$ip = "192.168.1.102"
python ur7e_ur_rtde_trajectory_executor.py inspect --trajectory $file --speed-factor 2 `
  --joint-velocity-limits 0.3 0.3 0.3 0.3 0.3 0.3 --joint-acceleration-limits 0.8 0.8 0.8 0.8 0.8 0.8
python ur7e_ur_rtde_trajectory_executor.py check --trajectory $file --robot-ip $ip --speed-factor 2 `
  --joint-velocity-limits 0.3 0.3 0.3 0.3 0.3 0.3 --joint-acceleration-limits 0.8 0.8 0.8 0.8 0.8 0.8
python ur7e_ur_rtde_trajectory_executor.py execute --trajectory $file --robot-ip $ip --speed-factor 2 `
  --joint-velocity-limits 0.3 0.3 0.3 0.3 0.3 0.3 --joint-acceleration-limits 0.8 0.8 0.8 0.8 0.8 0.8 `
  --keyboard --no-auto-start
```
"""
        if offline else ''
    )
    steps = f"""
### 方式 A：ROS 1 + MoveIt（Linux 工作站）

需要 Python 3、NumPy、ROS 1、UR 驱动与 MoveIt（`inspect` 无需 ROS）。
严格按 `inspect -> check -> execute` 顺序操作：先只读 `check` 确认 `read_only_checked` 且首点已停稳；以下命令默认禁用自动就位（`--no-auto-start`），按 **`S`** 启动，按 **`Space`** 请求软件停止（不能代替实体急停）。`--out` 可省略，省略或目录已存在时会自动新建不重复目录（如 `run_001_1` 或 `execute_<时间戳>`）。

```bash
file=standoff_1mm/trajectory.json

# 1. 离线检查文件结构与起止静止（不连机）
python3 ur7e_saved_trajectory_executor.py inspect --trajectory "$file"

# 2. 只读检查机器人状态与首点误差（不发指令）
python3 ur7e_saved_trajectory_executor.py check --trajectory "$file" --out ../check_001

# 3. 现场核准后受保护执行（键盘 S 启动，空格停机；需自动就位时可去掉 --no-auto-start）
python3 ur7e_saved_trajectory_executor.py execute --trajectory "$file" --keyboard --no-auto-start --out ../run_001
```

### 方式 B：ur_rtde 直连（Windows / Linux，不依赖 ROS）

需要 Python 3、NumPy 和 `ur_rtde`（`inspect` 不需要 `ur_rtde`）。与方式 A 保持相同检查与启停逻辑：
先用只读 `check`（仅连 `RTDEReceiveInterface`，绝不实例化控制接口），确认 `read_only_checked` 且首点已停稳后再单独启动。
UR e-Series 默认 500 Hz（`0.002 s`）；如控机为 125 Hz，请追加 `--rtde-frequency-hz 125 --control-dt-s 0.008`。
按 **`S`** 启动，按 **`Space`** 请求软件停止（不能代替实体急停）。`--out` 可省略，省略或目录已存在时会自动新建不重复目录。

```powershell
$file = "standoff_1mm/trajectory.json"
$ip = "192.168.1.102"

# 1. 离线检查文件结构与起止静止（不连机、无需 ur_rtde）
python ur7e_ur_rtde_trajectory_executor.py inspect --trajectory $file

# 2. 只读检查机器人连接、安全模式与首点误差（绝不发指令）
python ur7e_ur_rtde_trajectory_executor.py check --trajectory $file --robot-ip $ip --out ../check_rtde_001

# 3. 现场核准后受保护执行（键盘 S 启动，空格停机；需自动就位时可去掉 --no-auto-start）
python ur7e_ur_rtde_trajectory_executor.py execute --trajectory $file --robot-ip $ip --keyboard --no-auto-start --out ../run_rtde_001
```
{retiming_note}"""
    tcp_note = (
        f"\n- 本包仿真工具 TCP 法兰偏移（`attachment_site` 坐标系）：`["
        f"{tool_tcp_flange_mm[0]:.3f}, {tool_tcp_flange_mm[1]:.3f}, {tool_tcp_flange_mm[2]:.3f}] mm`"
        f"（仅位置几何适配，不等同于 TCP 姿态标定或硬件放行）。"
        if tool_tcp_flange_mm is not None else ''
    )
    (folder / 'README.md').write_text(f"""# UR7e 四档轨迹

{scope}

## 目录内容与基本约定

- 四档独立选择（`standoff_0mm` ~ `standoff_3mm`），不能串联；修改路径中的数字即可切换档位。
- `0 mm` 为纯位置几何目标，未实现恒力控制。{tcp_note}
- 本目录同时提供两种零源码依赖的独立执行器，共用同一组四档 `trajectory.json`：
  - `ur7e_saved_trajectory_executor.py`：ROS 1 + MoveIt 执行器（Linux）
  - `ur7e_ur_rtde_trajectory_executor.py`：无 ROS 的 `ur_rtde` 执行器（Windows / Linux）
- 从本目录运行；请先按 `delivery_manifest.json` 核对批次与 SHA256，通用脚本不会自行验证原始配准来源。
{steps}""", encoding='utf-8')


def publish(root, report):
    """Publish by one same-filesystem rename after all four independent checks."""
    rows = report['trajectories']
    if (tuple(row['standoff_mm'] for row in rows) != STANDOFFS
            or any(row['status'] != 'exported' for row in rows)
            or report['check_mode'] not in ('full', 'self_collision')):
        raise ValueError('Expected four successful exports at 0, 1, 2, 3 mm')
    offline = report['check_mode'] == 'self_collision'
    destination = root / ('offline_unverified' if offline else 'robot_package')
    with TemporaryDirectory(dir=root, prefix='.pack-') as staging:
        folder = Path(staging) / destination.name
        entries = []
        identity = None
        for row in rows:
            try:
                entry, current = package_one(root, folder, report, row, offline)
                if identity is not None and identity != current:
                    raise ValueError('Different session, tool or scene between standoffs')
                identity = current
                entries.append(entry)
            except (ValueError, RuntimeError, OSError, KeyError, TypeError, subprocess.TimeoutExpired) as exc:
                row.update(status='failed', failed_stage='packaging', error=str(exc))
                raise ValueError(f"Packaging {row['standoff_mm']} mm failed: {exc}") from exc
        if len({entry['trajectory']['sha256'] for entry in entries}) != len(rows):
            raise ValueError('Duplicate trajectories across standoffs')
        robot_model = identity.get('robot_model') if isinstance(identity, dict) else None
        robot_model_sha256 = robot_model.get('sha256') if isinstance(robot_model, dict) else None
        tcp_fit = report.get('tcp_fit')
        if tcp_fit is not None:
            tool_tcp_flange_mm = tcp_fit['target_tcp_mm']
            if robot_model_sha256 is not None and robot_model_sha256 != tcp_fit['robot_sha256_after']:
                raise ValueError('Planned robot_model fingerprint differs from fitted TCP model')
        elif isinstance(robot_model, dict) and robot_model.get('path') and Path(robot_model['path']).is_file():
            from assets.tools.fit_tool_tcp import parameters_from_xml
            tool_tcp_flange_mm = (
                parameters_from_xml(Path(robot_model['path']).read_bytes())['tcp_pos'] * 1000.0
            ).tolist()
        else:
            tool_tcp_flange_mm = None
        manifest = dict(schema=1, perception_session=Path(report['session']).name,
                        session_manifest_sha256=report['manifest_sha256'],
                        parameters=report['parameters'], check_mode=report['check_mode'],
                        dental_environment_collision_verified=not offline,
                        dynamics_verified=not offline, hardware_execution_ready=False,
                        tool_tcp_flange_mm=tool_tcp_flange_mm,
                        robot_model_sha256=robot_model_sha256,
                        script=file_record(folder, folder / SCRIPT),
                        ur_rtde_script=file_record(folder, folder / UR_RTDE_SCRIPT),
                        trajectories=entries)
        if tcp_fit is not None:
            manifest['tcp_fit'] = dict(
                status=tcp_fit['status'],
                applied=tcp_fit['applied'],
                target_tcp_mm=tcp_fit['target_tcp_mm'],
                robot_sha256_before=tcp_fit['robot_sha256_before'],
                robot_sha256_after=tcp_fit['robot_sha256_after'],
                physical_calibration_verified=False,
            )
        write_json(folder / 'delivery_manifest.json', manifest)
        write_instructions(folder, offline, tool_tcp_flange_mm=tool_tcp_flange_mm)
        if destination.exists():
            raise FileExistsError(destination)
        folder.rename(destination)
    return destination
