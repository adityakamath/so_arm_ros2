"""
Check fitted servo stiffness and scaled dynamics against the shared xacro model.

The SO101's load-carrying joints take their stiffness from the fitted k_eff (passed to the
xacro by control.launch.py), scale damping, armature, friction and force limit with it, and
never go below the stiffness and friction floors.
"""

import xml.etree.ElementTree as ET

import pytest
from so_arm_mujoco.simulation import description_share_dir, mujoco_share_dir

xacro = pytest.importorskip('xacro')

KP = 42.911886  # the identified STS3215 stiffness (sts3215.mjcf.xacro)
FORCE = 8.537717
FRICTION = 0.195871
DROOP = ('shoulder_lift', 'elbow_flex', 'wrist_flex')


def _compile(**k_eff):
    path = f'{mujoco_share_dir()}/mjcf/so_arm.mjcf.xacro'
    with open(path) as f:
        raw = f.read()
    raw = raw.replace('$(find so_arm_description)', str(description_share_dir()))
    raw = raw.replace('$(find so_arm_mujoco)', str(mujoco_share_dir()))
    mappings = {'so_arm_config': 'so101', 'scene': 'flat', 'wrist_camera_mjcf': 'true'}
    mappings.update({f'k_eff_{joint}': str(value) for joint, value in k_eff.items()})
    doc = xacro.parse(raw)
    xacro.process_doc(doc, mappings=mappings)
    return ET.fromstring(doc.toxml())


def _servo(root, joint):
    actuator = root.find(f"actuator/position[@name='{joint}_joint']")
    body = root.find(f".//joint[@name='{joint}_joint']")
    low, high = (float(v) for v in actuator.get('forcerange').split())
    return {
        'kp': float(actuator.get('kp')),
        'force': high,
        'low': low,
        'damping': float(body.get('damping')),
        'friction': float(body.get('frictionloss')),
        'armature': float(body.get('armature')),
    }


def test_stiffness_follows_k_eff_above_the_floor():
    servo = _servo(_compile(shoulder_lift=30.0, elbow_flex=20.0, wrist_flex=15.0), 'elbow_flex')
    assert servo['kp'] == pytest.approx(20.0, abs=1e-3)


def test_stiffness_never_goes_below_30_percent_of_the_identified_value():
    floor = 0.3 * KP
    for joint in DROOP:
        servo = _servo(_compile(**dict.fromkeys(DROOP, 1.0)), joint)
        assert servo['kp'] == pytest.approx(floor, abs=1e-3), joint


def test_force_limit_and_damping_scale_with_stiffness():
    servo = _servo(
        _compile(shoulder_lift=KP / 2, elbow_flex=KP / 2, wrist_flex=KP / 2), 'shoulder_lift'
    )
    assert servo['force'] == pytest.approx(FORCE / 2, abs=1e-3)
    assert servo['low'] == pytest.approx(-FORCE / 2, abs=1e-3)
    assert servo['damping'] > 0 and servo['armature'] > 0


def test_passive_friction_never_goes_below_half_the_identified_value():
    for joint in DROOP:
        servo = _servo(_compile(**dict.fromkeys(DROOP, 1.0)), joint)
        assert servo['friction'] >= 0.5 * FRICTION - 1e-4, joint


def test_defaults_give_the_shipped_so101_model():
    root = _compile()
    kps = {joint: _servo(root, joint)['kp'] for joint in DROOP}
    assert kps['shoulder_lift'] == pytest.approx(25.74, abs=1e-3)
    assert kps['elbow_flex'] == pytest.approx(0.3 * KP, abs=1e-3)  # 7.73 is under the floor
    assert kps['wrist_flex'] == pytest.approx(0.3 * KP, abs=1e-3)  # 9.64 is under the floor


def test_the_other_joints_keep_the_identified_servo():
    root = _compile(shoulder_lift=10.0)
    for joint in ('shoulder_pan', 'wrist_roll', 'gripper'):
        actuator = root.find(f"actuator/position[@name='{joint}_joint']")
        assert actuator.get('kp') is None  # inherits the sts3215 class default
