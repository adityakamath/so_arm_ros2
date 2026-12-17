#!/usr/bin/env python3
"""
Automated droop-compensator calibration (so_arm_control's README, "Automated fitting").

Runs against a stack that droop_calibration.launch.py (or follower.launch.py) has up, in one go:

  1. switches the compensator off and moves to `rest`;
  2. sweeps rest -> ready -> rest in steps, `rounds` times, so every interior pose is reached from
     both directions, and records where the arm settles (the mean of /joint_states, 1 s, after a
     3 s wait) against where it was commanded;
  3. fits k_eff, friction_offset and bias per joint by least squares against the URDF's gravity
     torque (so_arm_control.utilities.droop_fit) and checks the fit is plausible;
  4. writes the fit into droop_compensator.yaml - the workspace source and the installed copy - and
     retunes the running controller with it (no restart), switching it on;
  5. repeats the sweep `verify_rounds` times and compares it with step 2. If the error did not fall
     by `min_improvement`, the config and the controller are put back as they were.

The arm only ever moves between your `rest` and `ready` states (read from so_arm_moveit's
<model>_srdf_extras.xml unless given), through MoveIt's collision check, slowly, and ends at
`rest`. Needs MoveIt (move_group's /check_state_validity) and a controller built with runtime
retuning (the `live_reconfigure` parameter). Single arm, no namespace.
"""

import csv
from datetime import datetime
import json
from pathlib import Path
import shutil
import sys
import threading
import time
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration as DurationMsg
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers
import numpy as np
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParametersAtomically
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from so_arm_control.utilities import droop_fit
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectoryPoint

try:
    from moveit_msgs.srv import GetStateValidity
except ImportError as exc:  # so_arm_control deliberately does not depend on MoveIt
    raise SystemExit(f'droop calibration needs MoveIt installed ({exc})')

ARM = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_flex_joint', 'wrist_flex_joint',
       'wrist_roll_joint']
FIT = list(droop_fit.FIT_JOINTS)
FIT_COLUMNS = [ARM.index(j) for j in FIT]
REQUIRED_CONTROLLERS = (
    'joint_state_broadcaster',
    'arm_trajectory_controller',
    'droop_compensator',
)
TUNING = ('k_eff', 'friction_offset', 'bias', 'command_min', 'command_max')
# FollowJointTrajectory error codes that still mean the arm went there: a miss of the goal
# tolerance is exactly the droop being measured.
ACCEPTED_ERROR_CODES = (0, -5)
CHECK_SAMPLES = 15
MIN_SAMPLES = 10  # joint_states messages in the 1 s average; fewer means the stream stalled


class CalibrationError(Exception):
    """A reason to stop that the user can act on (not a bug)."""


class DroopCalibration(Node):

    def __init__(self):
        super().__init__('droop_calibration')
        declare = self.declare_parameter
        declare('model', 'so101')
        declare('rounds', 3)
        declare('verify_rounds', 1)
        declare('fractions', '0.25,0.5,0.75,1.0')
        declare('rest', '')    # 5 comma-separated joint values; empty: the SRDF's `rest` state
        declare('ready', '')   # likewise `ready`
        declare('settle_time', 3.0)
        declare('average_time', 1.0)
        declare('max_joint_speed', 0.35)
        declare('min_move_time', 2.0)
        declare('apply', True)  # false: measure and fit only, change nothing
        declare('profile', 'real')
        declare('min_improvement', 2.0)
        declare('improvement_floor', 0.002)  # rad; below it there is nothing left to improve
        declare('rollback_on_failure', True)
        declare('config_source', '')  # empty: found from the install tree
        declare('output_dir', '')
        declare('startup_timeout', 150.0)
        declare('use_mock', '')
        declare('allow_mock', False)  # tests only

        self._lock = threading.Lock()
        self._latest = None
        self._buffer = None
        self.urdf = None
        self.create_subscription(JointState, '/joint_states', self._on_joint_states, 50)
        self.create_subscription(
            String, '/robot_description', self._on_urdf,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE))
        self.traj = ActionClient(
            self, FollowJointTrajectory, '/arm_trajectory_controller/follow_joint_trajectory')
        self.validity = self.create_client(GetStateValidity, '/check_state_validity')
        self.set_params = self.create_client(
            SetParametersAtomically, '/droop_compensator/set_parameters_atomically')
        self.get_params = self.create_client(GetParameters, '/droop_compensator/get_parameters')
        self.controllers = self.create_client(
            ListControllers, '/controller_manager/list_controllers'
        )

    # ---- ROS plumbing ---------------------------------------------------------------------

    def _on_joint_states(self, msg):
        with self._lock:
            self._latest = msg
            if self._buffer is not None:
                self._buffer.append(msg)

    def _on_urdf(self, msg):
        self.urdf = msg.data

    def log(self, text):
        self.get_logger().info(text)

    @staticmethod
    def wait(future, timeout, what):
        end = time.time() + timeout
        while not future.done():
            if time.time() > end:
                raise CalibrationError(f'timed out after {timeout:.0f} s waiting for {what}')
            time.sleep(0.02)
        return future.result()

    def current(self):
        with self._lock:
            msg = self._latest
        return None if msg is None else dict(zip(msg.name, msg.position))

    def average(self, seconds):
        with self._lock:
            self._buffer = []
        time.sleep(seconds)
        with self._lock:
            msgs, self._buffer = self._buffer, None
        if len(msgs) < MIN_SAMPLES:
            raise CalibrationError(
                f'only {len(msgs)} /joint_states messages in {seconds} s: the stream stalled '
                '(is the hardware still connected?)'
            )
        mean = dict(zip(msgs[0].name, np.mean([m.position for m in msgs], axis=0)))
        return mean, len(msgs)

    def arm_vector(self, joint_positions):
        return np.array([joint_positions[j] for j in ARM])

    # ---- pre-flight -----------------------------------------------------------------------

    def preflight(self):
        timeout = self.get_parameter('startup_timeout').value
        self.log('waiting for the stack: joint_states, robot_description, controller, MoveIt ...')
        end = time.time() + timeout
        while time.time() < end:
            if (
                self.current() is not None
                and self.urdf is not None
                and self.traj.server_is_ready()
                and self.validity.service_is_ready()
                and self.set_params.service_is_ready()
                and self.get_params.service_is_ready()
                and self.controllers.service_is_ready()
            ):
                break
            time.sleep(0.25)
        else:
            raise CalibrationError(
                'the stack did not come up in time: '
                f'joint_states={self.current() is not None} urdf={self.urdf is not None} '
                f'arm_trajectory_controller={self.traj.server_is_ready()} '
                f'move_group={self.validity.service_is_ready()} '
                f'droop_compensator={self.get_params.service_is_ready()} '
                f'controller_manager={self.controllers.service_is_ready()}'
            )

        states = {
            c.name: c.state
            for c in self.wait(
                self.controllers.call_async(ListControllers.Request()), 15.0, 'list_controllers'
            ).controller
        }
        inactive = [n for n in REQUIRED_CONTROLLERS if states.get(n) != 'active']
        if inactive:
            raise CalibrationError(
                f'controllers not active: {inactive} (states: {states}). Check the launch output '
                'for hardware errors (serial port, servo power) first.'
            )

        marker = self.get_values(['live_reconfigure'])[0]
        if marker.type != ParameterType.PARAMETER_BOOL or not marker.bool_value:
            raise CalibrationError(
                'this droop_compensator cannot be retuned at runtime (no `live_reconfigure` '
                'parameter). Rebuild so_arm_control: colcon build --merge-install '
                '--packages-select so_arm_control'
            )

    # ---- controller parameters ------------------------------------------------------------

    def get_values(self, names):
        res = self.wait(
            self.get_params.call_async(GetParameters.Request(names=list(names))),
            10.0,
            'droop_compensator get_parameters',
        )
        return res.values

    def read_controller(self):
        values = self.get_values(['enabled', *TUNING])
        return {
            'enabled': values[0].bool_value,
            **{name: list(v.double_array_value) for name, v in zip(TUNING, values[1:])},
        }

    def set_controller(self, enabled=None, **tuning):
        params = []
        if enabled is not None:
            params.append(
                Parameter(
                    name='enabled',
                    value=ParameterValue(
                        type=ParameterType.PARAMETER_BOOL, bool_value=bool(enabled)
                    ),
                )
            )
        for name, values in tuning.items():
            params.append(
                Parameter(
                    name=name,
                    value=ParameterValue(
                        type=ParameterType.PARAMETER_DOUBLE_ARRAY,
                        double_array_value=[float(v) for v in values],
                    ),
                )
            )
        res = self.wait(
            self.set_params.call_async(SetParametersAtomically.Request(parameters=params)),
            10.0,
            'droop_compensator set_parameters',
        ).result
        if not res.successful:
            raise CalibrationError(f'droop_compensator rejected the parameters: {res.reason}')
        got = self.read_controller()
        if enabled is not None and got['enabled'] != bool(enabled):
            raise CalibrationError('droop_compensator `enabled` did not change')
        for name, values in tuning.items():
            if not np.allclose(got[name], values, atol=1e-12):
                raise CalibrationError(
                    f'droop_compensator {name} reads back {got[name]}, not {values}'
                )

    # ---- poses and motion -----------------------------------------------------------------

    def poses(self):
        model = self.get_parameter('model').value
        rest, ready = (self._pose_param('rest'), self._pose_param('ready'))
        if rest is None or ready is None:
            from_srdf = self._srdf_poses(model)
            rest = from_srdf['rest'] if rest is None else rest
            ready = from_srdf['ready'] if ready is None else ready
        for column in (0, 4):
            if abs(rest[column] - ready[column]) > 1e-9:
                raise CalibrationError(
                    f'{ARM[column]} differs between rest and ready: the fit only sweeps '
                    f'{FIT}, so the other joints must stay put'
                )
        if np.allclose(rest, ready):
            raise CalibrationError('rest and ready are the same pose')
        return np.array(rest, dtype=float), np.array(ready, dtype=float)

    def _pose_param(self, name):
        text = self.get_parameter(name).value.strip()
        if not text:
            return None
        values = [float(v) for v in text.split(',')]
        if len(values) != len(ARM):
            raise CalibrationError(
                f'`{name}` needs {len(ARM)} values for {ARM}, got {len(values)}'
            )
        return values

    @staticmethod
    def _srdf_poses(model):
        path = (
            Path(get_package_share_directory('so_arm_moveit'))
            / 'config'
            / f'{model}_srdf_extras.xml'
        )
        if not path.is_file():
            raise CalibrationError(f'{path} not found: give `rest` and `ready` explicitly')
        # the extras file is a list of elements without a root
        root = ET.fromstring('<extras>' + path.read_text() + '</extras>')
        poses = {}
        for state in root.iter('group_state'):
            if state.get('group') == 'manipulator' and state.get('name') in ('rest', 'ready'):
                values = {j.get('name'): float(j.get('value')) for j in state.iter('joint')}
                poses[state.get('name')] = [values[j] for j in ARM]
        missing = {'rest', 'ready'} - set(poses)
        if missing:
            raise CalibrationError(
                f'{path.name} has no {sorted(missing)} state: give `rest` and `ready` explicitly'
            )
        return poses

    def check_path(self, start, goal):
        for s in np.linspace(0.0, 1.0, CHECK_SAMPLES):
            q = start + s * (goal - start)
            req = GetStateValidity.Request()
            req.group_name = 'manipulator'
            req.robot_state.joint_state.name = list(ARM)
            req.robot_state.joint_state.position = [float(v) for v in q]
            res = self.wait(self.validity.call_async(req), 10.0, 'check_state_validity')
            if not res.valid:
                contacts = [f'{c.contact_body_1}-{c.contact_body_2}' for c in res.contacts]
                raise CalibrationError(
                    f'the path to {np.round(goal, 3)} is in collision at {s:.0%} ({contacts})'
                )

    def move(self, goal):
        start = self.arm_vector(self.current())
        self.check_path(start, goal)
        speed = self.get_parameter('max_joint_speed').value
        duration = max(
            self.get_parameter('min_move_time').value, float(np.max(np.abs(goal - start))) / speed
        )
        msg = FollowJointTrajectory.Goal()
        msg.trajectory.joint_names = list(ARM)
        point = JointTrajectoryPoint()
        point.positions = [float(v) for v in goal]
        point.velocities = [0.0] * len(ARM)
        seconds = int(duration)
        point.time_from_start = DurationMsg(sec=seconds, nanosec=int((duration - seconds) * 1e9))
        msg.trajectory.points = [point]
        handle = self.wait(self.traj.send_goal_async(msg), 10.0, 'goal acceptance')
        if not handle.accepted:
            raise CalibrationError('arm_trajectory_controller rejected the goal')
        result = self.wait(handle.get_result_async(), duration + 20.0, 'the move to finish').result
        if result.error_code not in ACCEPTED_ERROR_CODES:
            raise CalibrationError(
                f'trajectory failed: error_code {result.error_code} {result.error_string}'
            )
        return result.error_code

    # ---- the sweep ------------------------------------------------------------------------

    def sweep(self, label, rounds, rest, ready, fractions, csv_path):
        """Run `rounds` passes rest -> ready -> rest and return the measurements as arrays."""
        settle = self.get_parameter('settle_time').value
        averaging = self.get_parameter('average_time').value
        chain = droop_fit.sweep_fractions(fractions)
        self.log(f'{label}: moving to rest')
        self.move(rest)
        time.sleep(settle)
        rows = {
            k: [] for k in ('round', 'frac', 'code', 'target', 'direction', 'achieved', 'gripper')
        }
        previous = rest
        total = rounds * len(chain)
        with open(csv_path, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(
                ['round', 'step', 'frac', 'error_code']
                + [f'target_{j}' for j in ARM]
                + [f'dir_{j}' for j in ARM]
                + [f'achieved_{j}' for j in ARM]
                + ['achieved_gripper_joint']
            )
            for r in range(rounds):
                for step, frac in enumerate(chain):
                    target = rest + frac * (ready - rest)
                    direction = np.sign(target - previous)
                    code = self.move(target)
                    time.sleep(settle)
                    joints, _ = self.average(averaging)
                    achieved = self.arm_vector(joints)
                    gripper = joints.get('gripper_joint', 0.0)
                    writer.writerow([r, step, frac, code, *target, *direction, *achieved, gripper])
                    f.flush()
                    for key, value in zip(
                        rows, (r, frac, code, target, direction, achieved, gripper)
                    ):
                        rows[key].append(value)
                    error = achieved - target
                    done = r * len(chain) + step + 1
                    self.log(
                        f'{label} {done}/{total}  frac {frac:.2f}  error '
                        f'(lift, elbow, wrist) = {np.round(error[FIT_COLUMNS], 4).tolist()}'
                    )
                    previous = target
        return {key: np.array(value) for key, value in rows.items()}

    @staticmethod
    def errors(data):
        return {j: data['achieved'][:, c] - data['target'][:, c] for j, c in zip(FIT, FIT_COLUMNS)}

    # ---- fit ------------------------------------------------------------------------------

    def gravity(self, data):
        import pinocchio as pin

        model = pin.buildModelFromXML(self.urdf)
        pdata = model.createData()
        ids = {
            j: model.joints[model.getJointId(j)]
            for j in ARM + ['gripper_joint']
            if model.existJointName(j)
        }
        tau = {j: [] for j in FIT}
        for achieved, gripper in zip(data['achieved'], data['gripper']):
            q = pin.neutral(model)
            for joint, value in zip(ARM, achieved):
                q[ids[joint].idx_q] = value
            if 'gripper_joint' in ids:
                q[ids['gripper_joint'].idx_q] = gripper
            g = pin.computeGeneralizedGravity(model, pdata, q)
            for j in FIT:
                tau[j].append(g[ids[j].idx_v])
        return {j: np.array(v) for j, v in tau.items()}

    def fit(self, data):
        tau = self.gravity(data)
        errors = self.errors(data)
        fits = [
            droop_fit.fit_joint(
                j, tau[j], data['direction'][:, c], errors[j], data['target'][:, c]
            )
            for j, c in zip(FIT, FIT_COLUMNS)
        ]
        for f in fits:
            self.log(
                f'fit {f.joint}: k_eff {f.k_eff:.2f}  friction {f.friction_offset:+.5f}  bias '
                f'{f.bias:+.5f}  | rms {f.rms_before:.4f} -> {f.rms_after:.4f} rad  '
                f'(condition {f.condition:.0f}, gravity torque span {f.tau_span:.3f} N*m)'
            )
        return fits

    # ---- configuration files --------------------------------------------------------------

    def config_paths(self):
        installed = (
            Path(get_package_share_directory('so_arm_control'))
            / 'config'
            / 'droop_compensator.yaml'
        )
        if not installed.is_file():
            raise CalibrationError(f'{installed} not found')
        explicit = self.get_parameter('config_source').value
        source = explicit or droop_fit.locate_source_config(installed)
        paths = {'installed': installed}
        if source:
            paths['source'] = Path(source)
        else:
            self.get_logger().warning(
                'the workspace source of droop_compensator.yaml was not found, so only the '
                'installed copy is updated: the next colcon build would revert it. '
                'Pass config_source:=<path>.'
            )
        return paths

    def write_config(self, paths, backup_dir, values, note):
        model = self.get_parameter('model').value
        profile = self.get_parameter('profile').value
        backups = {}
        try:
            for which, path in paths.items():
                original = path.read_text()
                backup = backup_dir / f'droop_compensator.{which}.yaml'
                backup.write_text(original)
                backups[which] = backup
                path.write_text(
                    droop_fit.update_droop_config(
                        original, model, profile, note=note, enabled=True, **values
                    )
                )
                self.log(f'updated {path}')
        except Exception:
            self.restore_config(paths, backups)
            raise
        return backups

    def restore_config(self, paths, backups):
        for which, backup in backups.items():
            shutil.copyfile(backup, paths[which])
            self.log(f'restored {paths[which]}')

    # ---- the whole procedure --------------------------------------------------------------

    def run(self):
        stamp = datetime.now().strftime('%Y%m%d-%H%M%S')
        out = Path(
            self.get_parameter('output_dir').value or Path.cwd() / 'droop_calibration' / stamp
        )
        out.mkdir(parents=True, exist_ok=True)
        (out / 'backup').mkdir(exist_ok=True)
        self.log(f'results go to {out}')

        apply = self.get_parameter('apply').value
        if (
            apply
            and str(self.get_parameter('use_mock').value).lower() == 'true'
            and not self.get_parameter('allow_mock').value
        ):
            raise CalibrationError(
                'mock hardware does not droop: a fit on it would be noise. Use apply:=false to '
                'try the procedure, or the real arm to calibrate.'
            )
        rounds = int(self.get_parameter('rounds').value)
        verify_rounds = int(self.get_parameter('verify_rounds').value)
        if rounds < 1 or (apply and verify_rounds < 1):
            raise CalibrationError('rounds (and verify_rounds when applying) must be at least 1')
        try:
            fractions = [float(v) for v in self.get_parameter('fractions').value.split(',')]
            droop_fit.sweep_fractions(fractions)  # validates
        except ValueError as exc:
            raise CalibrationError(f'bad `fractions`: {exc}')

        self.preflight()
        rest, ready = self.poses()
        lo, hi = np.minimum(rest, ready)[FIT_COLUMNS], np.maximum(rest, ready)[FIT_COLUMNS]
        self.log(f'rest  {np.round(rest, 3).tolist()}\n  ready {np.round(ready, 3).tolist()}')

        original = self.read_controller()
        report = {
            'stamp': stamp,
            'apply': apply,
            'rest': rest.tolist(),
            'ready': ready.tolist(),
            'original_controller': original,
            'status': 'failed',
        }
        paths, backups = None, {}
        keep_new_settings = False
        try:
            self.log('compensator off for the baseline')
            self.set_controller(enabled=False)
            baseline = self.sweep('baseline', rounds, rest, ready, fractions, out / 'baseline.csv')
            fits = self.fit(baseline)
            report['fits'] = [vars(f) for f in fits]
            problems = {f.joint: droop_fit.check_fit(f) for f in fits}
            report['problems'] = problems
            if any(problems.values()):
                for joint, issues in problems.items():
                    for issue in issues:
                        self.get_logger().error(f'{joint}: {issue}')
                raise CalibrationError('the fit is not trustworthy, nothing was changed')

            k_eff, friction, bias = droop_fit.rounded(
                [f.k_eff for f in fits], [f.friction_offset for f in fits], [f.bias for f in fits]
            )
            values = {
                'k_eff': k_eff,
                'friction_offset': friction,
                'bias': bias,
                'command_min': [round(float(v), 4) for v in lo],
                'command_max': [round(float(v), 4) for v in hi],
            }
            report['values'] = values
            if not apply:
                self.log('apply:=false - fit only; the compensator and the config are unchanged')
                report['status'] = 'fit only'
                return report

            paths = self.config_paths()
            note = (
                f'fitted {datetime.now():%Y-%m-%d} by droop_calibration: {rounds} rounds '
                f'rest<->ready in {len(droop_fit.sweep_fractions(fractions))} poses each;\n'
                + 'rms error before -> after (rad, in-sample): '
                + ', '.join(
                    f'{f.joint.replace("_joint", "")} {f.rms_before:.4f} -> {f.rms_after:.4f}'
                    for f in fits
                )
            )
            backups = self.write_config(paths, out / 'backup', values, note)
            report['files'] = {k: str(v) for k, v in paths.items()}
            self.log('retuning the running compensator (no restart) and switching it on')
            self.set_controller(enabled=True, **values)

            verify = self.sweep(
                'verify', verify_rounds, rest, ready, fractions, out / 'verify.csv'
            )
            comparison = droop_fit.compare_runs(
                self.errors(baseline),
                baseline['frac'],
                self.errors(verify),
                verify['frac'],
                self.get_parameter('min_improvement').value,
                self.get_parameter('improvement_floor').value,
            )
            report['verification'] = comparison
            for joint, c in comparison.items():
                self.log(
                    f'verify {joint}: interior rms {c["rms_off"]:.4f} -> {c["rms_on"]:.4f} rad '
                    f'({c["improvement"]:.1f}x)  {"PASS" if c["passed"] else "FAIL"}'
                )
            if not all(c['passed'] for c in comparison.values()):
                raise CalibrationError(
                    'verification failed: the error did not fall by '
                    f'{self.get_parameter("min_improvement").value}x on every joint'
                )
            keep_new_settings = True
            report['status'] = 'passed'
            self.log(
                'PASSED: the new values are in the config and active in the running controller'
            )
            return report
        except CalibrationError as exc:
            report['error'] = str(exc)
            raise
        finally:
            self.finish(report, keep_new_settings, original, paths, backups, rest, out)

    def finish(self, report, keep_new_settings, original, paths, backups, rest, out):
        """Restore unless the new settings were verified, go to rest, write the report."""
        rollback = self.get_parameter('rollback_on_failure').value
        try:
            if not keep_new_settings and (rollback or not backups):
                if backups:
                    self.restore_config(paths, backups)
                self.set_controller(
                    enabled=original['enabled'], **{k: original[k] for k in TUNING if original[k]}
                )
                self.log(
                    f'compensator back to its previous settings (enabled={original["enabled"]})'
                )
                report['rolled_back'] = bool(backups)
        except Exception as exc:  # noqa: BLE001 - restoring must not hide the original error
            self.get_logger().error(f'could not restore the previous settings: {exc}')
        try:
            if self.current() is not None:
                self.move(rest)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning(f'could not return the arm to rest: {exc}')
        (out / 'report.json').write_text(json.dumps(report, indent=2, default=float))
        self.log(f'report: {out / "report.json"}')


def main(args=None):
    rclpy.init(args=args)
    node = DroopCalibration()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    code = 1
    try:
        report = node.run()
        code = 0 if report['status'] in ('passed', 'fit only') else 1
    except CalibrationError as exc:
        node.get_logger().error(f'droop calibration stopped: {exc}')
    except KeyboardInterrupt:
        node.get_logger().warning('interrupted')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return code


if __name__ == '__main__':
    sys.exit(main())
