"""Run real-robot perception/registration and four-standoff offline planning."""

import argparse
from pathlib import Path

from .perception_stage import DEFAULT_PERCEPTION_CONFIG, SOURCES
from .workflow import run_full_pipeline


def build_argparser():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument(
        "session",
        nargs="?",
        type=Path,
        help="Existing published optical session directory (mutually exclusive with --source)",
    )
    parser.add_argument(
        "--source",
        choices=SOURCES,
        help="Start from real perception: live D405 (camera), saved capture (capture), or saved dual-jaw registrations (registrations)",
    )
    parser.add_argument("--capture", type=Path, help="Saved D405 capture directory for --source capture")
    parser.add_argument("--mandibular-run", type=Path, help="Saved mandibular registration run for --source registrations")
    parser.add_argument("--maxillary-run", type=Path, help="Saved maxillary registration run for --source registrations")
    parser.add_argument("--joint-observation", type=Path, help="Capture-time robot_joint_observation.json")
    parser.add_argument(
        "--joint-positions-deg",
        nargs=6,
        type=float,
        metavar=("J1", "J2", "J3", "J4", "J5", "J6"),
        help="Six capture-time UR7e joint angles in degrees (base..wrist3)",
    )
    parser.add_argument(
        "--robot-ip",
        help="Optional UR7e IP for read-only RTDEReceiveInterface joint capture at frame freeze",
    )
    parser.add_argument("--serial", help="Optional D405 camera serial number")
    parser.add_argument("--picker", choices=("legacy", "paired"), help="Manual landmark picker UI")
    parser.add_argument("--landmarks-mandibular", type=Path, help="Optional saved mandibular landmarks.json")
    parser.add_argument("--landmarks-maxillary", type=Path, help="Optional saved maxillary landmarks.json")
    parser.add_argument(
        "--perception-config",
        type=Path,
        default=DEFAULT_PERCEPTION_CONFIG,
        help="Perception & eye-on-hand calibration JSON",
    )
    parser.add_argument(
        "--perception-only",
        action="store_true",
        help="Stop after assembling and validating the optical session (skip four-standoff planning)",
    )
    parser.add_argument(
        "--publish-session",
        type=Path,
        help="Optionally publish a verified copy of the assembled session into a new directory",
    )
    parser.add_argument(
        "--tcp-mm",
        nargs=3,
        type=float,
        metavar=("X", "Y", "Z"),
        help="Optional calibrated flange TCP offset [X, Y, Z] in mm (attachment_site frame, Z > 0); "
             "updates the simulation tool model before perception/planning",
    )
    parser.add_argument("--view", action="store_true", help="Display registration overlay windows")
    parser.add_argument(
        "--offline-self-collision",
        action="store_true",
        help="Explicit offline compatibility test only, never releases a robot package",
    )
    return parser


def main(argv=None):
    parser = build_argparser()
    args = parser.parse_args(argv)
    if args.session is not None and args.source is not None:
        parser.error("Provide either a session directory or --source, not both")
    if args.session is None and args.source is None:
        parser.error("Provide an existing session directory or --source {camera,capture,registrations}")
    if args.perception_only and args.source is None:
        parser.error("--perception-only requires --source")

    root, report = run_full_pipeline(
        session=args.session,
        source=args.source,
        offline=args.offline_self_collision,
        perception_only=args.perception_only,
        tcp_mm=args.tcp_mm,
        perception_config=args.perception_config,
        capture_dir=args.capture,
        mandibular_run=args.mandibular_run,
        maxillary_run=args.maxillary_run,
        joint_observation=args.joint_observation,
        joint_positions_deg=args.joint_positions_deg,
        robot_ip=args.robot_ip,
        serial=args.serial,
        picker=args.picker,
        landmarks_mandibular=args.landmarks_mandibular,
        landmarks_maxillary=args.landmarks_maxillary,
        show_view=args.view,
        publish_session=args.publish_session,
    )
    print(f"Report: {root / 'pipeline_report.json'}")
    if report.get("tcp_fit"):
        fit = report["tcp_fit"]
        print(
            f"TCP fit: {fit['status']}  target_mm={fit['target_tcp_mm']}  "
            f"robot_sha256={fit['robot_sha256_after'][:12]}"
        )
    print(f"Session: {report.get('session') or '-'}  Region: {report.get('parameters', {}).get('region', '-')}")
    if report.get("perception", {}).get("published_session"):
        print(f"Published session: {report['perception']['published_session']}")
    for item in report["trajectories"]:
        print(
            f"{item['standoff_mm']} mm: {item['status']}  "
            f"{item.get('points', '-')} points  {item.get('duration_s', '-')} s  "
            f"{item.get('error', '')}"
        )
    if report["status"] == "perception_completed":
        print(f"Perception session ready: {report['session']}")
    elif report.get("package"):
        print(f"{report['status']}: {root / report['package']}")
    else:
        print(f"No package: {report.get('error', report['status'])}")
    print("Offline only. No hardware validation or motion.")
    return 0 if report["status"] in ("package_created", "offline_unverified", "perception_completed") else 2


if __name__ == "__main__":
    raise SystemExit(main())
