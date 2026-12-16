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


def write_instructions(folder, offline):
    scope = ('仅供离线核对。只验证了机器人自碰撞，未验证牙面避碰或动力学。禁止上机执行。'
             if offline else
             '离线打包通过。现场仍须核对设备、工具、标定、配准、起点和授权。')
    steps = '' if offline else """
### 方式 A：ROS 1 + MoveIt（Linux 工作站）

先执行只读检查。仅当现场授权有效、状态为 `read_only_checked` 且首点已停稳时，才可单独启动本档。
以下命令禁用自动就位。按 S 启动，空格请求软件停止，不能代替实体急停。

```bash
python3 ur7e_saved_trajectory_executor.py check --trajectory "$file" --out ../check_001
```

现场核准后另行启动。`--out` 可省略，省略或目录已存在时会自动新建不重复目录（如 `run_001_1` 或 `execute_<时间戳>`）。

```bash
python3 ur7e_saved_trajectory_executor.py execute --trajectory "$file" --keyboard --no-auto-start --out ../run_001
```

### 方式 B：ur_rtde 直连（Windows / Linux，不依赖 ROS）

需要 Python 3、NumPy 和 `ur_rtde`（`inspect` 不需要 `ur_rtde`）。与方式 A 保持相同检查与启停逻辑：
先用只读 `check`（仅连 `RTDEReceiveInterface`），确认 `read_only_checked` 且首点已停稳后再单独启动。
按 S 启动，空格请求软件停止，不能代替实体急停。

```powershell
$file = "standoff_1mm/trajectory.json"
$ip = "192.168.1.102"
python ur7e_ur_rtde_trajectory_executor.py check --trajectory $file --robot-ip $ip --out ../check_rtde_001
```

现场核准后另行启动。`--out` 可省略，省略或目录已存在时会自动新建不重复目录（如 `run_001_1` 或 `execute_<时间戳>`）。

```powershell
python ur7e_ur_rtde_trajectory_executor.py execute --trajectory $file --robot-ip $ip --keyboard --no-auto-start --out ../run_rtde_001
```
"""
    (folder / 'README.md').write_text(f"""# UR7e 四档轨迹

{scope}

四档独立选择，不能串联。0 mm 是几何目标，未实现恒力控制。
本目录同时提供两种独立执行器，共用同一组四档 `trajectory.json`：
- `ur7e_saved_trajectory_executor.py`：ROS 1 + MoveIt 执行器
- `ur7e_ur_rtde_trajectory_executor.py`：无 ROS 的 `ur_rtde` 执行器（支持 Windows / Linux）

从本目录运行，离线检查仅需 Python 3 和 NumPy。修改文件名中的数字可选 0、1、2、3 mm。
请按 delivery_manifest.json 检查批次和 SHA256，通用脚本不会自行验证来源。

```bash
file=standoff_1mm/trajectory.json
python3 ur7e_saved_trajectory_executor.py inspect --trajectory "$file"
python3 ur7e_ur_rtde_trajectory_executor.py inspect --trajectory "$file"
```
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
        manifest = dict(schema=1, perception_session=Path(report['session']).name,
                        session_manifest_sha256=report['manifest_sha256'],
                        parameters=report['parameters'], check_mode=report['check_mode'],
                        dental_environment_collision_verified=not offline,
                        dynamics_verified=not offline, hardware_execution_ready=False,
                        script=file_record(folder, folder / SCRIPT),
                        ur_rtde_script=file_record(folder, folder / UR_RTDE_SCRIPT),
                        trajectories=entries)
        write_json(folder / 'delivery_manifest.json', manifest)
        write_instructions(folder, offline)
        if destination.exists():
            raise FileExistsError(destination)
        folder.rename(destination)
    return destination
