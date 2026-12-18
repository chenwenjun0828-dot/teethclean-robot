"""Manual static-pose calibration. Receive-only RTDE; no motion/control upload."""
import argparse
import json
from pathlib import Path
import time

import numpy as np

from control.hardware import KunweiForceSensor
from .gravity_comp import GravityCompensator, rotation_matrix, save_json
from .ur_rtde_transport import rotvec_to_matrix, finite_vector


class StaticSampleError(ValueError):
    """A pose must be reacquired; no invalid sample enters the fit."""


def collect_static_sample(sensor, receive, *, force_scale_to_n, R_flange_sensor,
                          R_flange_tcp, duration_s=1., clock=time.monotonic, sleep=time.sleep):
    if (not np.isfinite([force_scale_to_n, duration_s]).all()
            or force_scale_to_n <= 0 or duration_s <= 0):
        raise ValueError('Positive finite force scale and collection duration required')
    mount = rotation_matrix(R_flange_sensor, 'R_flange_sensor')
    tcp = rotation_matrix(R_flange_tcp, 'R_flange_tcp')
    begin = clock()
    frames, rotations = [], []
    last_sensor_time = None
    last_robot_time = None
    robot_fresh_at = begin
    while clock()-begin < duration_s:
        sample = sensor.get_latest_sample()
        if sample is None:
            raise StaticSampleError('No force sample; retry after sensor is ready')
        now = clock()
        try:
            stamp = float(sample['timestamp_monotonic_s'])
            raw = finite_vector(sample['wrench'], 6, 'sensor wrench')
        except (KeyError, ValueError, TypeError) as exc:
            raise StaticSampleError('Invalid sensor sample: '+str(exc)) from exc
        if not np.isfinite(stamp) or not 0 <= now-stamp <= .03:
            raise StaticSampleError('Force stream missing/stale or invalid timestamp')
        if last_sensor_time is not None and stamp < last_sensor_time:
            raise StaticSampleError('Force timestamps went backwards')
        if stamp == last_sensor_time:
            sleep(.002)
            continue
        if not receive.isConnected():
            raise StaticSampleError('Robot receive interface disconnected')
        robot_time = float(receive.getTimestamp())
        if not np.isfinite(robot_time) or (last_robot_time is not None and robot_time < last_robot_time):
            raise StaticSampleError('Invalid robot timestamp')
        if robot_time == last_robot_time:
            if now-robot_fresh_at > .03:
                raise StaticSampleError('Stale robot state')
            sleep(.002)
            continue
        robot_fresh_at, last_robot_time = now, robot_time
        try:
            dq = finite_vector(receive.getActualQd(), 6, 'joint velocity')
            pose = finite_vector(receive.getActualTCPPose(), 6, 'TCP pose')
        except (ValueError, TypeError) as exc:
            raise StaticSampleError('Invalid robot state: '+str(exc)) from exc
        if np.max(np.abs(dq)) >= .01:
            raise StaticSampleError('Robot is moving: joint speed >= 0.01 rad/s')
        rotation = rotvec_to_matrix(pose[3:])@tcp.T@mount
        if rotations:
            angle = np.arccos(np.clip((np.trace(rotations[0].T@rotation)-1)/2, -1, 1))
            if angle >= np.deg2rad(.5):
                raise StaticSampleError('Orientation drift >= 0.5 degrees')
        force = raw[:3]*force_scale_to_n
        if not np.isfinite(force).all():
            raise StaticSampleError('Force conversion overflow')
        frames.append({'sensor_timestamp_s': stamp, 'robot_timestamp_s': robot_time,
                       'raw_wrench_device': raw.tolist(), 'force_sensor_N': force.tolist(),
                       'tcp_pose': pose.tolist(), 'dq_rad_s': dq.tolist(),
                       'R_base_sensor': rotation.tolist()})
        rotations.append(rotation)
        last_sensor_time = stamp
        sleep(.002)
    if (len(frames) < 20 or
            frames[-1]['sensor_timestamp_s']-frames[0]['sensor_timestamp_s'] < duration_s-.03):
        raise StaticSampleError('Need at least 20 distinct fresh frames in one static window')
    forces = np.array([frame['force_sensor_N'] for frame in frames])
    std_3d = float(np.linalg.norm(np.std(forces, axis=0, ddof=1)))
    if not std_3d < .05:
        raise StaticSampleError(f'Std_3D={std_3d:.6f} N >= 0.05 N; retry this pose')
    return {'R_base_sensor': rotations[0].tolist(), 'force_sensor_N': forces.mean(axis=0).tolist(),
            'std_3d_N': std_3d, 'frames': frames}


def run_calibration(sensor, receive, *, out, force_scale_to_n, R_flange_sensor,
                    R_flange_tcp, poses=8, input_fn=input, print_fn=print,
                    clock=time.monotonic, sleep=time.sleep):
    """Inject receive-only interface and sensor; always attempt both cleanups."""
    out = Path(out)
    diagnostics_path = out.with_name(out.stem+'.samples.json')
    records = []
    primary = None
    try:
        if poses not in (6, 7, 8):
            raise ValueError('Collect 6, 7 or 8 poses')
        if out.exists() or diagnostics_path.exists():
            raise FileExistsError('Calibration/diagnostic output already exists')
        sensor.start()
        # Allow first arrival without manufacturing a zero-force initial frame.
        deadline = clock()+3.
        while sensor.get_latest_sample() is None and clock() < deadline:
            sleep(.002)
        for index in range(poses):
            while True:
                input_fn(f'姿态 {index+1}/{poses}：示教器摆好并停稳后按回车，采集 1 秒：')
                try:
                    record = collect_static_sample(sensor, receive, force_scale_to_n=force_scale_to_n,
                                                   R_flange_sensor=R_flange_sensor,
                                                   R_flange_tcp=R_flange_tcp, clock=clock, sleep=sleep)
                except StaticSampleError as exc:
                    print_fn(str(exc))
                    continue
                records.append(record)
                print_fn(f"静止度 Std_3D={record['std_3d_N']:.6f} N")
                break
        compensator = GravityCompensator(R_flange_sensor=R_flange_sensor)
        fit = compensator.fit_from_samples([r['R_base_sensor'] for r in records],
                                          [r['force_sensor_N'] for r in records])
        for index, residual in enumerate(fit['residuals_N'], 1):
            print_fn(f'姿态 {index} 拟合残差：{residual:.9f} N')
        print_fn(f"等效质量：{compensator.mass_kg:.6f} kg；RMS={fit['rms_N']:.9f} N")
        save_json(diagnostics_path, {'schema': 'ur7e_gravity_samples_v1', 'force_unit': 'N',
                                    'force_scale_to_n': force_scale_to_n,
                                    'R_flange_sensor': np.asarray(R_flange_sensor).tolist(),
                                    'R_flange_tcp': np.asarray(R_flange_tcp).tolist(),
                                    'poses': records, 'fit': fit})
        compensator.save(out)
        return fit
    except BaseException as exc:
        primary = exc
        raise
    finally:
        errors = []
        for label, cleanup in (('sensor.stop', sensor.stop), ('receive.disconnect', receive.disconnect)):
            try:
                cleanup()
            except Exception as exc:
                errors.append(label+': '+str(exc))
        if errors:
            message = 'Cleanup failed: '+'; '.join(errors)
            if primary is not None:
                primary.add_note(message)
                print_fn(message)
            else:
                raise RuntimeError(message)


def build_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--robot-ip', required=True)
    parser.add_argument('--sensor-ip', default='192.168.50.25:5152', help='IP[:port]')
    parser.add_argument('--out', type=Path, default=Path('gravity_calib.json'))
    parser.add_argument('--poses', type=int, choices=(6, 7, 8), default=8)
    parser.add_argument('--force-scale-to-n', type=float, required=True)
    parser.add_argument('--sensor-mode', choices=('stream', 'query'), default='stream',
                        help='Kunwei acquisition mode; stream is the continuous 0x48 feed')
    parser.add_argument('--mount-rotation-json', type=Path, required=True, help='3x3 R_flange_sensor array')
    parser.add_argument('--tcp-in-flange-json', type=Path, required=True, help='3x3 R_flange_tcp array')
    return parser


def main(argv=None):
    args = build_parser().parse_args(argv)
    mount = rotation_matrix(json.loads(args.mount_rotation_json.read_text(encoding='utf-8')))
    tcp = rotation_matrix(json.loads(args.tcp_in_flange_json.read_text(encoding='utf-8')))
    if not np.isfinite(args.force_scale_to_n) or args.force_scale_to_n <= 0:
        raise ValueError('--force-scale-to-n must be positive and finite')
    address = args.sensor_ip.rsplit(':', 1)
    host = address[0]
    port = int(address[1]) if len(address) == 2 else 5152
    if not host or not 1 <= port <= 65535:
        raise ValueError('Invalid sensor IP/port')
    if args.out.exists() or args.out.with_name(args.out.stem+'.samples.json').exists():
        raise FileExistsError('Output already exists')
    # Only receive is constructed: no RTDEControl script upload or motion.
    from rtde_receive import RTDEReceiveInterface
    sensor = KunweiForceSensor(ip=host, port=port, mode=args.sensor_mode)
    receive = RTDEReceiveInterface(args.robot_ip)
    run_calibration(sensor, receive, out=args.out, force_scale_to_n=args.force_scale_to_n,
                    R_flange_sensor=mount, R_flange_tcp=tcp, poses=args.poses)
    print(f'标定已保存：{args.out}')


if __name__ == '__main__':
    main()
