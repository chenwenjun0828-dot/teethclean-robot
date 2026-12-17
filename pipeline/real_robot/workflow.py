"""Orchestrate real-robot perception, independent session plans and packaging."""

from datetime import datetime
from pathlib import Path
from uuid import uuid4

from control.hardware.ros_export import export_plan
from control.hardware.trajectory_contract import read_json, write_json
from pipeline.simulation import PROJECT_ROOT
from planning import __main__ as planning_cli

from .delivery import publish
from .perception_stage import DEFAULT_PERCEPTION_CONFIG, run_perception_stage
from .sources import check_plan, check_session, load_settings

CONFIG = PROJECT_ROOT / "config/real_robot.json"
OUTPUT = PROJECT_ROOT / "outputs/real_robot"


def plan_one(session, settings, mm, mode, directory):
    argv = [
        "--perception-session",
        str(session),
        "--out",
        str(directory),
        "--jaw",
        settings["jaw"],
        "--region",
        settings["region"],
        "--planning-mode",
        settings["planning_mode"],
        "--pose-angles-deg",
        *map(str, settings["pose_angles_deg"]),
        "--standoff-mm",
        str(mm),
        "--check-mode",
        mode,
        "--orientation-audit",
        "strict",
        "--headless",
    ]
    try:
        result = planning_cli.main(argv)
    except SystemExit as exc:
        raise ValueError("Planning rejected its arguments") from exc
    if result:
        for name in ("failure.json", "planning_report.json"):
            if (directory / name).is_file():
                failure = read_json(directory / name)
                attempts = failure.get("attempts") or [{}]
                raise RuntimeError(
                    failure.get("error")
                    or attempts[-1].get("reason")
                    or failure.get("status")
                    or name
                )
        raise RuntimeError(f"Planning exited with {result}")


def _allocate_run_dir(output_root, label):
    run_id = datetime.now().strftime("%Y%m%d_%H%M%S") + "_" + uuid4().hex[:8]
    root = Path(output_root).resolve() / f"{label}_{run_id}"
    root.mkdir(parents=True, exist_ok=False)
    print(f"Run: {root}", flush=True)
    return root


def _plan_and_package(root, path, report, session, *, offline, config):
    mode = report["check_mode"]
    report["status"] = "checking_input"
    report["session"] = str(session)
    write_json(path, report)
    settings = report["parameters"] = load_settings(config)
    digest = report["manifest_sha256"] = check_session(session, settings, offline=offline)
    report["status"] = "planning"
    for mm in settings["standoffs_mm"]:
        name = f"standoff_{mm}mm"
        plan_dir = root / "planning" / name
        item = dict(standoff_mm=mm, status="planning", plan=f"planning/{name}")
        report["trajectories"].append(item)
        write_json(path, report)
        print(f"Planning {mm} mm ({mode})", flush=True)
        try:
            plan_one(session, settings, mm, mode, plan_dir)
            plan = check_plan(plan_dir, session, settings, mm, mode, digest)
            item.update(
                status="exporting",
                planning_status=plan["status"],
                motion_mode=plan["config"]["motion_mode"],
            )
            write_json(path, report)
            export = export_plan(plan_dir, root / "ros_export" / name)
            item.update(
                export=f"ros_export/{name}",
                points=export["points"],
                duration_s=export["duration_s"],
                execution_blockers=export["execution_blockers"],
                status="exported",
            )
            if export["execution_blockers"] and not offline:
                item.update(status="blocked", error=", ".join(export["execution_blockers"]))
        except (ValueError, RuntimeError, OSError, KeyError, TypeError, ImportError) as exc:
            item.update(failed_stage=item["status"], status="failed", error=str(exc))
        write_json(path, report)
    if any(row["status"] != "exported" for row in report["trajectories"]):
        report.update(status="blocked", error="All four validated exports are required")
    else:
        report["status"] = "packaging"
        write_json(path, report)
        package = publish(root, report)
        report.update(
            status="offline_unverified" if offline else "package_created",
            package=package.name,
        )


def run_batch(session, *, offline=False, output_root=OUTPUT, config=CONFIG):
    """Run one batch from an existing published optical session."""
    session = Path(session).resolve()
    root = _allocate_run_dir(output_root, session.name)
    path = root / "pipeline_report.json"
    mode = "self_collision" if offline else "full"
    report = dict(
        status="checking_input",
        session=str(session),
        check_mode=mode,
        motion_sent=False,
        hardware_validated=False,
        trajectories=[],
    )
    write_json(path, report)
    try:
        _plan_and_package(root, path, report, session, offline=offline, config=config)
    except (ValueError, RuntimeError, OSError, KeyError, TypeError, ImportError) as exc:
        report.update(failed_stage=report["status"], status="failed", error=str(exc))
    write_json(path, report)
    return root, report


def run_full_pipeline(
    *,
    session=None,
    source=None,
    offline=False,
    perception_only=False,
    output_root=OUTPUT,
    config=CONFIG,
    perception_config=DEFAULT_PERCEPTION_CONFIG,
    **perception_kwargs,
):
    """Unified entry point supporting published sessions and real perception sources."""
    if source is None:
        if session is None:
            raise ValueError("Provide a published session directory or --source")
        if perception_only:
            raise ValueError("--perception-only requires --source")
        return run_batch(session, offline=offline, output_root=output_root, config=config)
    if session is not None:
        raise ValueError("Provide either a session directory or --source, not both")

    root = _allocate_run_dir(output_root, f"perception_{source}")
    path = root / "pipeline_report.json"
    mode = "self_collision" if offline else "full"
    report = dict(
        status="running_perception",
        source=source,
        session=None,
        check_mode=mode,
        perception_only=bool(perception_only),
        motion_sent=False,
        hardware_validated=False,
        trajectories=[],
    )
    write_json(path, report)
    try:
        session_dir, perception_summary = run_perception_stage(
            root,
            source=source,
            perception_config=perception_config,
            **perception_kwargs,
        )
        report["perception"] = perception_summary
        report["session"] = str(session_dir)
        write_json(path, report)
        if perception_only:
            report["status"] = "perception_completed"
        else:
            _plan_and_package(root, path, report, session_dir, offline=offline, config=config)
    except (ValueError, RuntimeError, OSError, KeyError, TypeError, ImportError) as exc:
        report.update(failed_stage=report["status"], status="failed", error=str(exc))
    write_json(path, report)
    return root, report
