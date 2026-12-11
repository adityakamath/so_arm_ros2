"""
The MJCF must describe the same robot as so_arm_description's URDF.

Every body pose, joint limit and reference frame in so_arm.mjcf.xacro is hand-transcribed from
the URDF, so the two can drift apart silently - and have: the wrist camera pointed the wrong
way and sat 30mm off its lens for several revisions before anyone rendered it from the right
angle. These tests rebuild the URDF's kinematics independently and check MuJoCo lands on them.

One known disagreement is recorded here as a strict xfail rather than papered over - see
test_forward_kinematics_matches_urdf.
"""

from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import pytest
from so_arm_mujoco.simulation import build_model_xml, description_share_dir, VALID_MODELS

# Existing hand-transcribed quats carry ~0.05 deg of rounding; real drift is mm/degrees.
HOME_POSITION_TOLERANCE_M = 2e-4
HOME_ANGLE_TOLERANCE_DEG = 0.1
# The camera is computed from the URDF chain rather than transcribed, so it should be exact.
CAMERA_POSITION_TOLERANCE_M = 1e-5
CAMERA_ANGLE_TOLERANCE_DEG = 0.01


def _rpy_to_R(r, p, y):
    """URDF fixed-axis XYZ convention: R = Rz(yaw) @ Ry(pitch) @ Rx(roll)."""
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return (
        np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
        @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
        @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    )


def _axis_angle_R(axis, angle):
    a = np.asarray(axis, float)
    a /= np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(angle) * K + (1 - np.cos(angle)) * (K @ K)


def _origin(joint):
    origin = joint.find('origin')
    xyz = origin.get('xyz', '0 0 0') if origin is not None else '0 0 0'
    rpy = origin.get('rpy', '0 0 0') if origin is not None else '0 0 0'
    transform = np.eye(4)
    transform[:3, :3] = _rpy_to_R(*[float(v) for v in rpy.split()])
    transform[:3, 3] = [float(v) for v in xyz.split()]
    return transform


def _angle_between(R_a, R_b):
    return float(np.degrees(np.arccos(np.clip((np.trace(R_a.T @ R_b) - 1) / 2, -1, 1))))


def _urdf_forward_kinematics(root, angles=None):
    """
    Compute URDF link poses independently of MuJoCo's kinematics.

    World pose of every URDF link at the given joint angles - an independent reimplementation
    of the kinematics, deliberately not reusing anything MuJoCo computed.
    """
    angles = angles or {}
    poses = {'base_link': np.eye(4)}
    joints = root.findall('./joint')
    for _ in range(len(joints)):  # relax until every reachable link is placed
        for joint in joints:
            parent = joint.find('parent').get('link')
            child = joint.find('child').get('link')
            if parent not in poses or child in poses:
                continue
            transform = _origin(joint)
            if joint.get('type') in ('revolute', 'continuous'):
                spin = np.eye(4)
                axis = [float(v) for v in joint.find('axis').get('xyz').split()]
                spin[:3, :3] = _axis_angle_R(axis, angles.get(joint.get('name'), 0.0))
                transform = transform @ spin
            poses[child] = poses[parent] @ transform
    return poses


@pytest.fixture(params=(*VALID_MODELS, 'so101_6dof'))
def model_name(request):
    return request.param


@pytest.fixture
def urdf(model_name):
    folder = model_name.removesuffix('_6dof')
    path = Path(description_share_dir()) / 'urdf' / folder / f'{model_name}.urdf'
    if not path.is_file():
        pytest.skip(f'{path} not found')
    return ET.parse(path).getroot()


@pytest.fixture
def compiled(model_name):
    model = mujoco.MjModel.from_xml_string(
        build_model_xml(model_name.removesuffix('_6dof'), six_dof=model_name.endswith('_6dof'))
    )
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    return model, data


def test_link_poses_match_urdf_at_home(urdf, compiled):
    """
    Check that URDF and MJCF shared links have matching zero-pose geometry.

    Geometry check, independent of joint sign conventions: at zero the two descriptions must
    place every shared link in the same spot.
    """
    model, data = compiled
    expected = _urdf_forward_kinematics(urdf)
    checked = 0
    for link, transform in expected.items():
        if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, link) < 0:
            continue  # URDF-only frames (wrist_camera_frame, end_effector_link) aren't bodies
        body = data.body(link)
        assert np.linalg.norm(body.xpos - transform[:3, 3]) < HOME_POSITION_TOLERANCE_M, link
        angle = _angle_between(body.xmat.reshape(3, 3), transform[:3, :3])
        # shoulder_link's frame is spun 180 deg about its own rotation axis in the MJCF, which
        # leaves the axis (and so the kinematics) untouched - a representation difference.
        if link != 'shoulder_link':
            assert angle < HOME_ANGLE_TOLERANCE_DEG, f'{link} rotated {angle:.3f} deg'
        checked += 1
    assert checked >= 7, f'only cross-checked {checked} links - did body naming change?'


def test_joint_limits_match_urdf(urdf, compiled):
    """
    Compare joint-range magnitudes independently of axis sign conventions.

    Magnitudes only: the MJCF negates so101's ranges to match its own axis convention (see
    test_forward_kinematics_matches_urdf), so compare the interval's extent, not its signs.
    """
    model, _ = compiled
    for joint in urdf.findall('./joint'):
        limit = joint.find('limit')
        if joint.get('type') != 'revolute' or limit is None:
            continue
        name = joint.get('name')
        if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name) < 0:
            continue
        expected = sorted(abs(float(limit.get(k))) for k in ('lower', 'upper'))
        actual = sorted(abs(v) for v in model.joint(name).range)
        assert np.allclose(expected, actual, atol=1e-3), f'{name}: {actual} vs URDF {expected}'


def test_joint_axes_reproduce_urdf_world_axes(urdf, compiled):
    """
    Each joint must spin about the same physical axis, in the same direction, as the URDF.

    Not the same as copying the URDF's axis attribute: some MJCF bodies don't share their URDF
    link's frame (so101's shoulder_link is turned 180 degrees), so the same world axis needs
    the opposite sign written here. Comparing in world space is what makes the check frame-
    agnostic:     axis_mjcf == R_body_mjcf^T . (R_link_urdf . axis_urdf)
    """
    model, data = compiled
    home = _urdf_forward_kinematics(urdf)
    checked = 0
    for joint in urdf.findall('./joint'):
        name = joint.get('name')
        child = joint.find('child').get('link')
        if joint.get('type') != 'revolute' or child not in home:
            continue
        if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name) < 0:
            continue
        axis = [float(v) for v in joint.find('axis').get('xyz').split()]
        urdf_world = home[child][:3, :3] @ axis
        mjcf_world = data.body(child).xmat.reshape(3, 3) @ model.joint(name).axis
        # ~1e-3 of slack for the hand-transcribed body quats, far tighter than a sign error
        assert (
            np.dot(urdf_world, mjcf_world) > 0.999
        ), f'{name} spins the wrong way: MJCF {mjcf_world} vs URDF {urdf_world}'
        checked += 1
    expected_count = sum(j.get('type') == 'revolute' for j in urdf.findall('./joint'))
    assert checked == expected_count


def test_forward_kinematics_matches_urdf(model_name, urdf, compiled):
    """
    The real sim-to-real invariant: the same joint values must produce the same pose.

    so101 used to fail this - its MJCF gave 5 of 6 joints axis="0 0 1" where the URDF says
    "0 0 -1", silently sign-flipping sim joint values against the URDF and against the real
    servos through sts_hardware_interface (nothing in so_arm_control compensated, and so100
    never did it). The axes now match the URDF verbatim; teleop keeps its original on-screen
    directions by negating in teleop_ik.py instead of in the model.
    """
    model, data = compiled
    rng = np.random.default_rng(0)
    names = [mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, i) for i in range(model.njnt)]

    for _ in range(5):
        angles = {name: float(rng.uniform(-0.6, 0.6)) for name in names}
        for name, value in angles.items():
            data.qpos[model.joint(name).qposadr[0]] = value
        mujoco.mj_forward(model, data)

        for link, transform in _urdf_forward_kinematics(urdf, angles).items():
            if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, link) < 0:
                continue
            body = data.body(link)
            assert np.linalg.norm(body.xpos - transform[:3, 3]) < HOME_POSITION_TOLERANCE_M, link


# --- wrist camera: computed from the URDF chain, so it should agree exactly ---


def _urdf_optical_in_world(urdf, data):
    """
    gripper_link -> wrist_camera_frame -> wrist_camera_optical_frame, in world coords.

    The URDF hangs wrist_camera_frame straight off gripper_link while MuJoCo must nest the
    camera under wrist_camera_body_link, so the MJCF rebases that chain - this walks the
    original to confirm the rebase still lands in the same place.
    """
    gripper = data.body('gripper_link')
    world_gripper = np.eye(4)
    world_gripper[:3, :3] = gripper.xmat.reshape(3, 3)
    world_gripper[:3, 3] = gripper.xpos
    by_child = {j.find('child').get('link'): j for j in urdf.findall('./joint')}
    chain = np.eye(4)
    link = 'wrist_camera_optical_frame'
    while link != 'gripper_link':  # the frame hangs off gripper_link or off the camera body
        chain = _origin(by_child[link]) @ chain
        link = by_child[link].find('parent').get('link')
    return world_gripper @ chain


def _pgripper_urdf():
    """Generate the pgripper URDF from the xacro: it has no checked-in static copy."""
    xacro_file = Path(description_share_dir()) / 'urdf' / 'so101' / 'so101.urdf.xacro'
    result = subprocess.run(
        ['xacro', str(xacro_file), 'pgripper:=true'], capture_output=True, text=True
    )
    assert result.returncode == 0, result.stderr
    return ET.fromstring(result.stdout)


@pytest.fixture(params=['stock', '6dof', 'pgripper'])
def so101(request):
    if request.param == 'pgripper':
        urdf = _pgripper_urdf()
    else:
        name = 'so101_6dof' if request.param == '6dof' else 'so101'
        path = Path(description_share_dir()) / 'urdf' / 'so101' / f'{name}.urdf'
        if not path.is_file():
            pytest.skip(f'{path} not found')
        urdf = ET.parse(path).getroot()
    model = mujoco.MjModel.from_xml_string(
        build_model_xml(
            'so101', six_dof=request.param == '6dof', pgripper=request.param == 'pgripper'
        )
    )
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    return urdf, model, data


def test_camera_position_matches_urdf_optical_frame(so101):
    urdf, _, data = so101
    expected = _urdf_optical_in_world(urdf, data)[:3, 3]

    error = np.linalg.norm(data.camera('wrist_cam').xpos - expected)

    assert error < CAMERA_POSITION_TOLERANCE_M, f'camera is {error * 1000:.2f}mm off the lens'


def test_camera_looks_along_urdf_optical_axis(so101):
    """Check camera -Z viewing direction against the REP-103 +Z optical convention."""
    urdf, _, data = so101
    expected = _urdf_optical_in_world(urdf, data)[:3, :3] @ [0, 0, 1]

    forward = -data.camera('wrist_cam').xmat.reshape(3, 3)[:, 2]

    angle = np.degrees(np.arccos(np.clip(np.dot(forward, expected), -1, 1)))
    assert angle < CAMERA_ANGLE_TOLERANCE_DEG, f'camera points {angle:.2f} deg off the lens axis'


def test_camera_roll_matches_urdf_optical_frame(so101):
    """
    Check optical-frame roll as well as the camera's forward direction.

    Forward alone leaves roll free - optical +Y is *down*, so an upside-down camera would
    still satisfy the axis check above.
    """
    urdf, _, data = so101
    expected_up = -(_urdf_optical_in_world(urdf, data)[:3, :3] @ [0, 1, 0])

    up = data.camera('wrist_cam').xmat.reshape(3, 3)[:, 1]

    angle = np.degrees(np.arccos(np.clip(np.dot(up, expected_up), -1, 1)))
    assert angle < CAMERA_ANGLE_TOLERANCE_DEG, f'camera is rolled {angle:.2f} deg'


def test_end_effector_site_matches_urdf_joint(so101):
    """
    Check that the MJCF end-effector site matches the URDF reference link.

    end_effector_link is a site in the MJCF but a link in the URDF - it anchors the teleop
    CONNECT constraint and backs ee_pose(), so its drift would be silent but pervasive.
    """
    urdf, model, data = so101
    joints = {j.get('name'): j for j in urdf.findall('./joint')}
    gripper = data.body('gripper_link')
    world_gripper = np.eye(4)
    world_gripper[:3, :3] = gripper.xmat.reshape(3, 3)
    world_gripper[:3, 3] = gripper.xpos
    expected = world_gripper @ _origin(joints['end_effector_joint'])

    site = data.site('end_effector_link')

    assert np.linalg.norm(site.xpos - expected[:3, 3]) < HOME_POSITION_TOLERANCE_M
    assert _angle_between(site.xmat.reshape(3, 3), expected[:3, :3]) < HOME_ANGLE_TOLERANCE_DEG


# --- pgripper: the ElRobot parallel gripper replaces the stock claw ---

PGRIPPER_LINKS = (
    'gripper_link',
    'gripper_pinion_link',
    'left_jaw_link',
    'right_jaw_link',
    'wrist_camera_mount_link',
    'wrist_camera_body_link',
)


def _pgripper_pose_by_urdf(urdf, pinion):
    """
    URDF link poses with the pinion at `pinion` rad and both jaws slid by their mimic ratio.

    Implemented here, not by extending _urdf_forward_kinematics, because the shared helper
    knows no prismatic joints and every other model has none.
    """
    angles = {'gripper_joint': pinion}
    poses = _urdf_forward_kinematics(urdf, angles)
    for joint in urdf.findall('./joint'):
        mimic = joint.find('mimic')
        if joint.get('type') != 'prismatic' or mimic is None:
            continue
        axis = np.array([float(v) for v in joint.find('axis').get('xyz').split()])
        slide = float(mimic.get('multiplier')) * pinion
        poses[joint.find('child').get('link')][:3, 3] += (
            poses[joint.find('parent').get('link')][:3, :3] @ axis * slide
        )
    return poses


@pytest.mark.parametrize('pinion', [0.0, 1.0, 2.17])
def test_pgripper_bodies_match_urdf_with_the_jaws_following_the_pinion(so101, pinion):
    urdf, model, data = so101
    if 'left_jaw_link' not in {link.get('name') for link in urdf.findall('./link')}:
        pytest.skip('stock gripper')
    ratio = float(urdf.find("./joint[@name='left_jaw_joint']/mimic").get('multiplier'))
    data.qpos[model.joint('gripper_joint').qposadr[0]] = pinion
    for jaw in ('left_jaw_joint', 'right_jaw_joint'):
        data.qpos[model.joint(jaw).qposadr[0]] = ratio * pinion
    mujoco.mj_forward(model, data)

    expected = _pgripper_pose_by_urdf(urdf, pinion)
    for link in PGRIPPER_LINKS:
        body = data.body(link)
        error = np.linalg.norm(body.xpos - expected[link][:3, 3])
        assert error < HOME_POSITION_TOLERANCE_M, f'{link}: {error * 1000:.3f} mm at {pinion} rad'


def test_pgripper_joint_axes_and_ranges_match_urdf(so101):
    urdf, model, data = so101
    if 'left_jaw_link' not in {link.get('name') for link in urdf.findall('./link')}:
        pytest.skip('stock gripper')
    home = _urdf_forward_kinematics(urdf)
    for joint in urdf.findall('./joint'):
        name = joint.get('name')
        if name not in ('gripper_joint', 'left_jaw_joint', 'right_jaw_joint'):
            continue
        axis = [float(v) for v in joint.find('axis').get('xyz').split()]
        urdf_world = home[joint.find('child').get('link')][:3, :3] @ axis
        body = data.body(joint.find('child').get('link'))
        mjcf_world = body.xmat.reshape(3, 3) @ model.joint(name).axis
        assert np.dot(urdf_world, mjcf_world) > 0.999, f'{name}: {mjcf_world} vs {urdf_world}'
        limit = joint.find('limit')
        lower, upper = float(limit.get('lower')), float(limit.get('upper'))
        assert np.allclose(model.joint(name).range, (lower, upper), atol=1e-3), name


def test_pgripper_jaws_are_tied_to_the_pinion_by_the_mimic_ratio(so101):
    urdf, model, _ = so101
    if 'left_jaw_link' not in {link.get('name') for link in urdf.findall('./link')}:
        pytest.skip('stock gripper')
    for jaw in ('left_jaw_joint', 'right_jaw_joint'):
        ratio = float(urdf.find(f"./joint[@name='{jaw}']/mimic").get('multiplier'))
        ties = [
            model.eq_data[i]
            for i in range(model.neq)
            if model.eq_type[i] == mujoco.mjtEq.mjEQ_JOINT
            and model.eq_obj1id[i] == model.joint(jaw).id
            and model.eq_obj2id[i] == model.joint('gripper_joint').id
        ]
        assert len(ties) == 1 and np.allclose(ties[0][:2], (0.0, ratio)), (jaw, ties)


def test_pgripper_jaws_follow_a_commanded_pinion_in_simulation():
    """The equality constraint holds against the position actuator, with no stuck contact."""
    from so_arm_mujoco.simulation import Simulation

    model = mujoco.MjModel.from_xml_string(build_model_xml('so101', pgripper=True))
    sim = Simulation(model)
    sim.reset()
    sim.step(count=1500, targets={'gripper_joint': 2.0})
    pinion = sim.data.joint('gripper_joint').qpos[0]
    assert pinion == pytest.approx(2.0, abs=0.05)
    for jaw in ('left_jaw_joint', 'right_jaw_joint'):
        assert sim.data.joint(jaw).qpos[0] == pytest.approx(0.0115 * pinion, abs=1e-3), jaw
    assert sim.data.ncon == 0, 'the gripper rests on a contact'


def test_pgripper_is_so101_only():
    with pytest.raises(ValueError, match='pgripper is supported only for so101'):
        build_model_xml('so100', pgripper=True)


@pytest.mark.parametrize('camera', [True, False])
def test_pgripper_wrist_camera_follows_the_camera_argument(camera):
    model = mujoco.MjModel.from_xml_string(
        build_model_xml('so101', wrist_camera=camera, pgripper=True)
    )
    bodies = {model.body(i).name for i in range(model.nbody)}
    assert ('wrist_camera_mount_link' in bodies) == camera
    assert ('wrist_camera_body_link' in bodies) == camera
    assert (model.ncam == 1) == camera
    assert 'gripper_pinion_link' in bodies
