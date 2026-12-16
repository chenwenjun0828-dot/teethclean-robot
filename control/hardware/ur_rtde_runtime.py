"""Standalone ROS-free ur_rtde joint trajectory replay client."""
import argparse
from contextlib import nullcontext
import json
import math
from pathlib import Path
import time

import numpy as np

from .trajectory_contract import UR_JOINTS, write_json, unique_json_object
from .standalone_plain import PlainPoints, allocate_output_dir
from .standalone_keyboard import KeyboardControl


UR_RTDE_OPTIONS = dict(
    robot_ip=None,
    rtde_frequency_hz=500.,
    control_dt_s=.002,
    lookahead_time_s=.1,
    servo_gain=300.,
    stop_decel_rad_s2=2.,
    max_tracking_error_rad=.05,
    start_tolerance_rad=.01,
    stopped_rad_s=.01,
    state_timeout_s=1.,
    stop_timeout_s=5.,
    settle_s=.2,
    poll_s=.02,
    auto_start=True,
    alignment_joint_speed_rad_s=.1,
    alignment_joint_accel_rad_s2=.1,
    joint_velocity_limits=None,
    joint_acceleration_limits=None,
)
UR_ROBOT_MODE_RUNNING = 7
UR_SAFETY_MODE_NORMAL = 1


def effective_ur_rtde_limits(options):
    result = {}
    for key in ('velocity', 'acceleration'):
        supplied = options['joint_'+key+'_limits']
        if supplied is not None:
            if len(supplied) != 6 or any(isinstance(x, bool) or not np.isfinite(x) or x <= 0 for x in supplied):
                raise ValueError('Expected six finite positive joint '+key+' limits')
            result[key] = [float(x) for x in supplied]
        else:
            result[key] = [None]*6
    return result


def ur_rtde_alignment_curve(start, target, options):
    """Build a rest-to-rest quintic joint spline to align the robot to trajectory start."""
    start = np.asarray(start, float)
    target = np.asarray(target, float)
    delta = float(np.max(np.abs(target-start)))
    duration = max(.5,
                   1.875*delta/options['alignment_joint_speed_rad_s'],
                   math.sqrt(5.773502691896258*delta/options['alignment_joint_accel_rad_s2']))
    duration = round(duration*1000.)/1000.
    zeros = [0.]*6
    curve = PlainPoints(dict(joint_names=list(UR_JOINTS), points=[
        dict(positions=start.tolist(), velocities=zeros, accelerations=zeros, time_from_start=0.),
        dict(positions=target.tolist(), velocities=zeros, accelerations=zeros, time_from_start=duration),
    ]))
    detail = dict(
        mode='joint_quintic_no_collision_check',
        duration_s=curve.duration,
        start_joints_rad=start.tolist(),
        target_joints_rad=target.tolist(),
        max_joint_delta_rad=delta,
        joint_speed_limit_rad_s=options['alignment_joint_speed_rad_s'],
        joint_accel_limit_rad_s2=options['alignment_joint_accel_rad_s2'],
        collision_check_requested=False,
    )
    return curve, detail


class UrRtdeBackend:
    """Direct ur_rtde transport; read_only=True never instantiates RTDEControlInterface."""
    def __init__(self, options, curve, *, read_only=False):
        import rtde_receive
        self.options, self.curve, self.read_only = options, curve, bool(read_only)
        self.names = list(UR_JOINTS)
        self.receive = None
        self.control = None
        self._last_stamp = None
        self._last_change = None
        self._sequence = 0
        ip = options['robot_ip']
        freq = float(options['rtde_frequency_hz'])
        try:
            self.receive = rtde_receive.RTDEReceiveInterface(ip, freq)
            if not self.read_only:
                import rtde_control
                self.control = rtde_control.RTDEControlInterface(ip, freq)
        except BaseException:
            self.close()
            raise

    def snapshot(self):
        now_t = time.monotonic()
        try:
            connected = bool(self.receive.isConnected())
            control_connected = True if self.read_only else bool(self.control is not None and self.control.isConnected())
            stamp = float(self.receive.getTimestamp())
            q = [float(x) for x in self.receive.getActualQ()]
            dq = [float(x) for x in self.receive.getActualQd()]
            robot_mode = int(self.receive.getRobotMode())
            safety_mode = int(self.receive.getSafetyMode())
            if len(q) != 6 or len(dq) != 6 or not np.isfinite([stamp, *q, *dq]).all():
                raise ValueError('Nonfinite or malformed RTDE joint state')
            if self._last_stamp is None or stamp > self._last_stamp:
                self._last_stamp = stamp
                self._last_change = now_t
                self._sequence += 1
            age = (now_t-self._last_change) if (connected and self._last_change is not None and stamp > 0) else float('inf')
            return dict(q=q, dq=dq, stamp=stamp, age=age, sequence=self._sequence,
                        connected=connected, control_connected=control_connected,
                        robot_mode=robot_mode, safety_mode=safety_mode, error=None)
        except Exception as error:
            return dict(q=[], dq=[], stamp=0., age=float('inf'), sequence=self._sequence,
                        connected=False, control_connected=False,
                        robot_mode=None, safety_mode=None, error=str(error))

    def init_period(self):
        if self.control is None:
            raise RuntimeError('Control interface unavailable in read-only mode')
        return self.control.initPeriod()

    def servo_j(self, q):
        if self.control is None:
            raise RuntimeError('Control interface unavailable in read-only mode')
        ok = self.control.servoJ([float(x) for x in q], 0., 0.,
                                 float(self.options['control_dt_s']),
                                 float(self.options['lookahead_time_s']),
                                 float(self.options['servo_gain']))
        if ok is False:
            raise RuntimeError('ur_rtde_servoj_failed')

    def wait_period(self, start_handle):
        if self.control is None:
            raise RuntimeError('Control interface unavailable in read-only mode')
        self.control.waitPeriod(start_handle)

    def servo_stop(self):
        if self.control is None:
            return
        self.control.servoStop(float(self.options['stop_decel_rad_s2']))

    def stop(self):
        errors = []
        if self.control is not None:
            for name, args in (('servoStop', (float(self.options['stop_decel_rad_s2']),)),
                               ('stopScript', ())):
                method = getattr(self.control, name, None)
                if callable(method):
                    try:
                        method(*args)
                    except Exception as error:
                        errors.append(name+': '+str(error))
        return errors

    def close(self):
        for interface in (self.control, self.receive):
            if interface is not None:
                disconnect = getattr(interface, 'disconnect', None)
                if callable(disconnect):
                    try:
                        disconnect()
                    except Exception:
                        pass
        self.control = self.receive = None


def ur_rtde_state_fault(state, options, target=None, *, require_control=False):
    if state.get('error'):
        return 'invalid_joint_state: '+state['error']
    if state.get('connected') is not True:
        return 'rtde_receive_disconnected'
    if require_control and state.get('control_connected') is not True:
        return 'rtde_control_disconnected'
    if state.get('robot_mode') != UR_ROBOT_MODE_RUNNING:
        return 'robot_not_running: '+str(state.get('robot_mode'))
    if state.get('safety_mode') != UR_SAFETY_MODE_NORMAL:
        return 'safety_mode_not_normal: '+str(state.get('safety_mode'))
    age = state.get('age', float('inf'))
    if not np.isfinite(age) or not 0 <= age <= options['state_timeout_s']:
        return 'stale_joint_state'
    q, dq = np.asarray(state.get('q', [])), np.asarray(state.get('dq', []))
    if q.shape != (6,) or dq.shape != (6,) or not np.isfinite(np.r_[q, dq]).all():
        return 'invalid_joint_state'
    if target is not None:
        if np.max(abs(q-target)) > options['start_tolerance_rad']:
            return 'joint_position_mismatch'
        if np.max(abs(dq)) > options['stopped_rad_s']:
            return 'robot_not_stopped'
    return None


def ur_rtde_confirm_stop(backend, options, now, sleep, log):
    errors = []
    try:
        baseline = backend.snapshot().get('stamp', 0.)
    except (Exception, KeyboardInterrupt) as error:
        baseline = 0.
        errors.append(str(error) or type(error).__name__)
    try:
        errors.extend(backend.stop() or [])
    except Exception as error:
        errors.append(str(error))
    start, stable, first_stamp = now(), None, None
    while now()-start < options['stop_timeout_s']:
        try:
            state = backend.snapshot()
            clean = {k: None if isinstance(v, float) and not np.isfinite(v) else v for k, v in state.items()}
            log.write(json.dumps(dict(stage='stopping', **clean), allow_nan=False)+'\n')
            dq = np.asarray(state.get('dq', []))
            stopped = (state.get('error') is None and state.get('connected') is True
                       and np.isfinite(state.get('age', float('inf')))
                       and 0 <= state.get('age', float('inf')) <= options['state_timeout_s']
                       and dq.shape == (6,) and np.isfinite(dq).all()
                       and state.get('stamp', 0.) > baseline
                       and float(np.max(np.abs(dq))) <= options['stopped_rad_s'])
            if stopped:
                if stable is None:
                    stable, first_stamp = now(), state['stamp']
                if now()-stable >= options['settle_s'] and state['stamp'] > first_stamp:
                    return dict(confirmed=True, elapsed_s=now()-start, errors=errors)
            else:
                stable = None
        except Exception as error:
            stable = None
            errors.append(str(error))
        sleep(options['poll_s'])
    return dict(confirmed=False, elapsed_s=now()-start, errors=errors)


class UrRtdeOperatorStop(RuntimeError):
    pass


def ur_rtde_operation(command, trajectory, output=None, *, speed_factor=1., sample_points=None, operator=None,
                      options=None, allow_retiming=None, backend_factory=None,
                      now=time.monotonic, sleep=time.sleep):
    if command not in ('inspect', 'check', 'execute') or (operator is not None and command != 'execute'):
        raise ValueError('Invalid operation or keyboard mode')
    opts = dict(UR_RTDE_OPTIONS, **(options or {}))
    for key, default in UR_RTDE_OPTIONS.items():
        value = opts[key]
        if isinstance(default, float):
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not np.isfinite(value) or value <= 0:
                raise ValueError('Expected finite positive '+key)
        if isinstance(default, bool) and not isinstance(value, bool):
            raise ValueError('Expected boolean '+key)
    if not .03 <= opts['lookahead_time_s'] <= .2:
        raise ValueError('lookahead_time_s must be within [0.03, 0.2] s')
    if not 100. <= opts['servo_gain'] <= 2000.:
        raise ValueError('servo_gain must be within [100, 2000]')
    path = Path(trajectory).resolve()
    original_bytes = path.read_bytes()
    original = PlainPoints(json.loads(original_bytes.decode('utf-8'), object_pairs_hook=unique_json_object))
    ordered = original.reordered(UR_JOINTS)
    curve = ordered.resampled(sample_points).retimed(speed_factor)
    retiming = allow_retiming if allow_retiming is not None else globals().get('ALLOW_RETIMING', False)
    if speed_factor != 1. and not retiming:
        raise ValueError('Full-policy retiming requires a new audit/export')
    if sample_points is not None and not retiming:
        raise ValueError('Full-policy resampling requires a new audit/export')

    def unchanged():
        if path.read_bytes() != original_bytes:
            raise ValueError('trajectory_changed_before_send')

    unchanged()
    report = dict(
        status='blocked', backend='ur_rtde', points=len(curve.times), joint_names=curve.names,
        trajectory_file=str(path), original_points=len(original.times),
        sampling=dict(mode='uniform_time' if sample_points is not None else 'original',
                      requested_points=sample_points, endpoint_inclusive=True,
                      original_interpolation_audit_applies=sample_points is None),
        original_duration_s=original.duration, commanded_duration_s=curve.duration,
        speed_factor=speed_factor, motion_sent=False, motion_send_attempted=False, blockers=[],
        collision_dynamics_verified=False, hardware_validated=False, keyboard_control=operator is not None,
        source_validation='not_checked_by_generic_executor',
        runtime_validation='plain_json_schema_ur_joints_and_rtde_state',
        monitoring='rtde_joint_state_safety_mode_and_tracking_error',
        auto_start=opts['auto_start'],
        control=dict(method='servoJ_quintic_realtime', control_dt_s=opts['control_dt_s'],
                     lookahead_time_s=opts['lookahead_time_s'], servo_gain=opts['servo_gain'],
                     max_tracking_error_rad=opts['max_tracking_error_rad']),
        alignment=dict(status='not_needed', motion_send_attempted=False, motion_sent=False),
        main_motion_send_attempted=False, main_motion_sent=False,
    )
    audit = curve.speed_audit(effective_ur_rtde_limits(opts)) if speed_factor > 1 else None
    if command == 'inspect':
        if audit and not audit['passed']:
            report['blockers'] = audit['blockers']
        report.update(status='blocked' if report['blockers'] else 'offline_checks_passed', speed_limit_audit=audit)
        return report
    if not isinstance(opts['robot_ip'], str) or not opts['robot_ip'].strip():
        raise ValueError('check/execute requires --robot-ip')
    report['robot_ip'] = opts['robot_ip'].strip()
    output = allocate_output_dir(output, command)
    report['output_dir'] = str(output.resolve())
    backend, attempted = None, False
    require_control = command == 'execute'

    def check_operator():
        reason = operator.stop_reason() if operator is not None else None
        if reason is not None:
            raise UrRtdeOperatorStop(reason)

    with (output/'states.jsonl').open('w', encoding='utf-8', buffering=1) as log:
        def write_state(stage, state, **extra):
            clean = {k: None if isinstance(v, float) and not np.isfinite(v) else v for k, v in state.items()}
            log.write(json.dumps(dict(stage=stage, **clean, **extra), allow_nan=False)+'\n')

        def snapshot(stage):
            state = backend.snapshot()
            write_state(stage, state)
            return state

        def stationary(state, target=None):
            fault = ur_rtde_state_fault(state, opts, target, require_control=require_control)
            if fault is None and np.max(np.abs(state['dq'])) > opts['stopped_rad_s']:
                fault = 'robot_not_stopped'
            return fault

        def run_curve(motion, stage, target):
            nonlocal attempted
            unchanged()
            state = snapshot('before_'+stage)
            fault = stationary(state, motion.q[0])
            if fault:
                raise RuntimeError(fault)
            check_operator()
            unchanged()
            check_operator()
            attempted = True
            report.update(motion_sent=True if report['motion_sent'] is True else None,
                          motion_send_attempted=True, stage=stage)
            record = report['alignment'] if stage == 'alignment' else report
            prefix = '' if stage == 'alignment' else 'main_'
            record[prefix+'motion_send_attempted'] = True
            record[prefix+'motion_sent'] = None
            t0 = now()
            last_log = t0 - opts['poll_s']
            prev_cmd = motion.q[0].copy()
            max_err = 0.
            steps = 0
            while True:
                check_operator()
                handle = backend.init_period()
                state = backend.snapshot()
                check_operator()
                fault = ur_rtde_state_fault(state, opts, require_control=True)
                if fault:
                    write_state(stage, state)
                    raise RuntimeError(fault)
                err = float(np.max(np.abs(np.asarray(state['q'])-prev_cmd)))
                max_err = max(max_err, err)
                if err > opts['max_tracking_error_rad']:
                    write_state(stage, state, tracking_error_rad=err)
                    raise RuntimeError(stage+'_tracking_error_exceeded')
                elapsed = max(0., now()-t0)
                t_sample = min(elapsed, motion.duration)
                q_cmd, _, _ = motion.sample(t_sample)
                backend.servo_j(q_cmd)
                record[prefix+'motion_sent'] = True
                report['motion_sent'] = True
                prev_cmd = q_cmd
                steps += 1
                if now()-last_log >= opts['poll_s'] or t_sample >= motion.duration:
                    write_state(stage, state, t_sample_s=t_sample, tracking_error_rad=err)
                    last_log = now()
                backend.wait_period(handle)
                if elapsed >= motion.duration:
                    break
            backend.servo_stop()
            record[prefix+'max_tracking_error_rad'] = max_err
            record[prefix+'servo_steps'] = steps
            settle_start, stable, first_stamp = now(), None, None
            while now()-settle_start < opts['stop_timeout_s']:
                check_operator()
                state = snapshot(stage+'_settling')
                check_operator()
                fault = stationary(state, target)
                if fault is None:
                    if stable is None:
                        stable, first_stamp = now(), state.get('stamp', 0.)
                    if now()-stable >= opts['settle_s'] and state.get('stamp', 0.) > first_stamp:
                        return
                elif fault not in ('joint_position_mismatch', 'robot_not_stopped'):
                    raise RuntimeError(stage+'_final_'+fault)
                else:
                    stable = None
                sleep(opts['poll_s'])
            raise RuntimeError(stage+'_final_settle_timeout')

        try:
            check_operator()
            if audit and not audit['passed']:
                report['speed_limit_audit'] = audit
                report['blockers'] = audit['blockers']
                return report
            factory = UrRtdeBackend if backend_factory is None else backend_factory
            backend = factory(opts, curve, read_only=command == 'check')
            if list(backend.names) != list(UR_JOINTS):
                raise ValueError('ur_rtde backend joint order must match UR_JOINTS')
            if command == 'execute' and not callable(getattr(backend, 'stop', None)):
                raise ValueError('ur_rtde stop interface unavailable')
            start, stable = now(), None
            while True:
                check_operator()
                state = snapshot('preflight')
                accept_alignment = command == 'execute' and opts['auto_start']
                fault = stationary(state, None if accept_alignment else curve.q[0])
                if fault is None:
                    stable = now() if stable is None else stable
                    if now()-stable >= opts['settle_s']:
                        break
                elif fault == 'joint_position_mismatch' and command == 'check' and opts['auto_start']:
                    fault = stationary(state)
                    if fault is None:
                        report.update(status='alignment_required', blockers=['joint_position_mismatch'],
                                      start_joint_error_rad=(np.asarray(state['q'])-curve.q[0]).tolist())
                        report['alignment']['status'] = 'required_not_planned'
                        return report
                    raise RuntimeError(fault)
                elif fault != 'stale_joint_state':
                    raise RuntimeError(fault)
                else:
                    stable = None
                if now()-start > opts['state_timeout_s']+opts['settle_s']:
                    raise RuntimeError(fault or 'preflight_timeout')
                sleep(opts['poll_s'])
            if command == 'check':
                report['status'] = 'read_only_checked'
                return report
            observed_start = np.asarray(state['q']).copy()
            error = float(np.max(np.abs(observed_start-curve.q[0])))
            report['start_joint_error_rad'] = (observed_start-curve.q[0]).tolist()
            print('Start alignment: '+('required' if error > opts['start_tolerance_rad'] else 'not needed')+
                  '; max joint error = '+format(error, '.6g')+' rad', flush=True)
            if operator is not None:
                operator.arm()
                wait_start = now()
                while True:
                    check_operator()
                    fault = stationary(snapshot('waiting_start'), observed_start)
                    if fault:
                        raise RuntimeError(fault)
                    if operator.start_requested():
                        break
                    sleep(opts['poll_s'])
                report['operator_wait_s'] = now()-wait_start
            unchanged()
            state = snapshot('after_start')
            fault = stationary(state, observed_start)
            if fault:
                raise RuntimeError(fault)
            check_operator()
            observed_start = np.asarray(state['q']).copy()
            if np.max(np.abs(observed_start-curve.q[0])) > opts['start_tolerance_rad']:
                if not opts['auto_start']:
                    raise RuntimeError('joint_position_mismatch')
                alignment, detail = ur_rtde_alignment_curve(observed_start, curve.q[0], opts)
                report['alignment'].update(detail)
                report['alignment']['status'] = 'planned'
                run_curve(alignment, 'alignment', curve.q[0])
                report['alignment']['status'] = 'completed'
            run_curve(curve, 'main', curve.q[-1])
            report.update(status='completed', stage='completed')
            return report
        except UrRtdeOperatorStop as error:
            report['operator_stop_reason'] = str(error)
            report['status'] = ('operator_stopped' if attempted else 'cancelled_before_start') if str(error) == 'operator_space' else 'fault_latched'
            if str(error) != 'operator_space':
                report['fault'] = str(error)
        except (Exception, KeyboardInterrupt) as error:
            report.update(status='fault_latched', fault=str(error) or type(error).__name__)
        finally:
            if attempted and report['status'] != 'completed':
                try:
                    report['stop'] = ur_rtde_confirm_stop(backend, opts, now, sleep, log)
                except (Exception, KeyboardInterrupt) as error:
                    report['stop'] = dict(confirmed=False, errors=[str(error) or type(error).__name__])
                if not report['stop']['confirmed']:
                    report.update(status='fault_latched', stop_fault='stop_not_confirmed')
            if report['alignment']['status'] in ('planning', 'planned'):
                report['alignment']['status'] = report['status']
                if report.get('fault'):
                    report['alignment']['fault'] = report['fault']
            if backend is not None:
                try:
                    backend.close()
                except Exception as error:
                    report['close_error'] = str(error)
            write_json(output/'run_report.json', report)
    return report


def ur_rtde_main(argv=None):
    parser = argparse.ArgumentParser(description='Standalone ROS-free ur_rtde joint trajectory replay')
    commands = parser.add_subparsers(dest='command', required=True)
    for name in ('inspect', 'check', 'execute'):
        command = commands.add_parser(name, formatter_class=argparse.ArgumentDefaultsHelpFormatter)
        command.add_argument('--trajectory', required=True)
        command.add_argument('--speed-factor', type=float, default=1.)
        command.add_argument('--sample-points', type=int,
                             help='Uniform time samples including endpoints; omitted: use every original point')
        for key, default in UR_RTDE_OPTIONS.items():
            if key == 'robot_ip':
                if name != 'inspect':
                    command.add_argument('--robot-ip', required=True, help='UR7e controller IP address')
                continue
            if isinstance(default, bool):
                command.add_argument('--'+key.replace('_', '-'), dest=key,
                                     action='store_true', default=default,
                                     help='Align in joint space before the main curve if start joints differ (no collision check)')
                command.add_argument('--no-'+key.replace('_', '-'), dest=key, action='store_false',
                                     help='Refuse execution unless already at the JSON start')
                continue
            descriptions = dict(
                rtde_frequency_hz='RTDE interface frequency (Hz)',
                control_dt_s='servoJ control period (s), e.g. 0.002 for 500 Hz or 0.008 for 125 Hz',
                lookahead_time_s='UR servoJ lookahead_time in [0.03, 0.2] (s)',
                servo_gain='UR servoJ proportional gain in [100, 2000]',
                stop_decel_rad_s2='servoStop joint deceleration (rad/s^2)',
                max_tracking_error_rad='Maximum allowed |q_actual - q_cmd| before fault stop (rad)',
                state_timeout_s='Maximum accepted RTDE joint-state age (s)',
                alignment_joint_speed_rad_s='Joint-space alignment max speed (rad/s)',
                alignment_joint_accel_rad_s2='Joint-space alignment max acceleration (rad/s^2)',
            )
            command.add_argument('--'+key.replace('_', '-'), default=default, help=descriptions.get(key),
                                 **({'nargs': 6, 'type': float} if key.endswith('_limits')
                                    else {'type': float} if isinstance(default, float) else {}))
        if name != 'inspect':
            command.add_argument('--out',
                                 help='Output directory; omitted or existing: auto-creates a unique directory')
        if name == 'execute':
            command.add_argument('--keyboard', action='store_true')
    args = parser.parse_args(argv)
    try:
        context = KeyboardControl() if getattr(args, 'keyboard', False) else nullcontext(None)
        with context as operator:
            result = ur_rtde_operation(
                args.command, args.trajectory, getattr(args, 'out', None),
                speed_factor=args.speed_factor, sample_points=args.sample_points, operator=operator,
                options={k: getattr(args, k, None) for k in UR_RTDE_OPTIONS})
        print(json.dumps(result, indent=2, allow_nan=False))
        return 0 if result['status'] in ('offline_checks_passed', 'read_only_checked', 'completed',
                                         'cancelled_before_start', 'operator_stopped') else 2
    except (ValueError, RuntimeError, OSError, KeyError, TypeError, ImportError) as error:
        print('ur_rtde executor refused: '+str(error))
        return 2
