"""so_arm_mujoco.simulation: asset discovery, xacro->MJCF compile, and physics stepping."""

from pathlib import Path

import mujoco
import numpy as np
import pytest
from so_arm_mujoco.cli import run_headless
from so_arm_mujoco.simulation import (
    build_model_xml,
    description_share_dir,
    mujoco_share_dir,
    Simulation,
)

# --- description_share_dir / mujoco_share_dir ---


def test_description_share_dir_source_checkout_fallback(monkeypatch):
    """With no env override and ROS unavailable, falls back to the sibling source checkout."""
    monkeypatch.delenv('SO_ARM_DESCRIPTION_SHARE', raising=False)

    result = description_share_dir()

    assert (Path(result) / 'meshes' / 'so100').is_dir()


def test_mujoco_share_dir_source_checkout_fallback(monkeypatch):
    """With no env override and ROS unavailable, falls back to the sibling source checkout."""
    monkeypatch.delenv('SO_ARM_MUJOCO_SHARE', raising=False)

    result = mujoco_share_dir()

    assert (Path(result) / 'mjcf' / 'so_arm.mjcf.xacro').is_file()


def test_description_share_dir_env_override(monkeypatch, tmp_path):
    """An explicit SO_ARM_DESCRIPTION_SHARE env var wins over auto-discovery."""
    monkeypatch.setenv('SO_ARM_DESCRIPTION_SHARE', str(tmp_path))

    result = description_share_dir()

    assert str(result) == str(tmp_path)


# --- build_model_xml ---


@pytest.mark.parametrize('model_name', ['so100', 'so101'])
def test_build_model_xml_loads_and_steps(model_name):
    xml = build_model_xml(model_name)

    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    mujoco.mj_step(model, data)

    assert model.nu == 6  # 5 arm joints + gripper
    assert np.all(np.isfinite(data.qpos))


def test_build_model_xml_wrist_camera_toggle_changes_body_count():
    with_cam = mujoco.MjModel.from_xml_string(build_model_xml('so101', wrist_camera=True))
    without_cam = mujoco.MjModel.from_xml_string(build_model_xml('so101', wrist_camera=False))

    assert with_cam.nbody > without_cam.nbody


@pytest.mark.parametrize('model_name', ['so100', 'so101'])
def test_sites_are_invisible(model_name):
    """
    Keep kinematic reference sites invisible even when viewer site groups are enabled.

    Regression: end_effector_link is a kinematic reference frame (ee_pose(), the teleop
    tracker's CONNECT-constraint anchor), not something meant to be looked at - it previously
    rendered as an unwanted grey sphere in the viewer once its site-group's visibility got
    toggled on (a viewer setting, outside this code's control). rgba alpha=0 makes it invisible
    regardless of that toggle; this guards against a future site losing that rgba (or a new one
    being added without it) and the sphere silently coming back.
    """
    model = mujoco.MjModel.from_xml_string(build_model_xml(model_name))

    for i in range(model.nsite):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_SITE, i)
        assert model.site_rgba[i][3] == 0, f'site {name!r} is visible (alpha != 0)'


# --- Simulation ---


@pytest.fixture
def sim():
    model = mujoco.MjModel.from_xml_string(build_model_xml('so101'))
    return Simulation(model)


def test_reset_zeroes_time(sim):
    sim.step(count=5)
    sim.reset(settle_seconds=0.1)

    assert sim.data.time == 0.0


def test_joint_names_match_actuators(sim):
    expected = {
        'shoulder_pan_joint',
        'shoulder_lift_joint',
        'elbow_flex_joint',
        'wrist_flex_joint',
        'wrist_roll_joint',
        'gripper_joint',
    }

    assert set(sim.joint_names) == expected


def test_set_joint_targets_converges_toward_target(sim):
    sim.reset(settle_seconds=0.1)
    start = sim.joint_state()['position']['shoulder_pan_joint']
    target = start + 0.3

    sim.set_joint_targets({'shoulder_pan_joint': target})
    sim.step(count=500)

    reached = sim.joint_state()['position']['shoulder_pan_joint']
    assert abs(reached - target) < 0.02


@pytest.mark.parametrize('bad', [float('nan'), float('inf'), -float('inf'), 'unknown'])
def test_invalid_target_update_is_atomic(sim, bad):
    before = sim.data.ctrl.copy()
    target = {'shoulder_pan_joint': 0.2}
    target['unknown' if bad == 'unknown' else 'wrist_roll_joint'] = (
        0.1 if bad == 'unknown' else bad
    )
    with pytest.raises(ValueError):
        sim.set_joint_targets(target)
    np.testing.assert_array_equal(sim.data.ctrl, before)


@pytest.mark.parametrize('six_dof', [False, True])
@pytest.mark.parametrize('camera', [False, True])
@pytest.mark.parametrize('scene', ['flat', 'arena'])
def test_seeded_waypoint_stress_stays_finite_and_within_force_limits(six_dof, camera, scene):
    model = mujoco.MjModel.from_xml_string(
        build_model_xml('so101', six_dof=six_dof, wrist_camera=camera, scene=scene)
    )
    simulation = Simulation(model)
    rng = np.random.default_rng(101)
    for _ in range(20):
        targets = {name: float(rng.uniform(-0.15, 0.15)) for name in simulation.joint_names}
        targets['gripper_joint'] = float(rng.uniform(0.0, 0.5))
        if six_dof:
            targets['wrist_yaw_joint'] = float(rng.uniform(-0.6, 0.6))
        simulation.step(count=250, targets=targets)
        assert np.isfinite(simulation.data.qpos).all()
        assert np.isfinite(simulation.data.qvel).all()
        assert not simulation.data.warning.number.any()
        limited = model.actuator_forcelimited.astype(bool)
        forces = simulation.data.actuator_force[limited]
        bounds = model.actuator_forcerange[limited]
        assert (forces >= bounds[:, 0] - 1e-8).all()
        assert (forces <= bounds[:, 1] + 1e-8).all()


def test_joint_state_covers_all_joints(sim):
    state = sim.joint_state()

    assert set(state['position']) == set(sim.joint_names)
    assert set(state['velocity']) == set(sim.joint_names)
    assert np.all(np.isfinite(list(state['position'].values())))


def test_ee_pose_is_finite(sim):
    pose = sim.ee_pose()

    assert np.all(np.isfinite(pose['position']))
    assert np.all(np.isfinite(pose['orientation']))
    assert len(pose['orientation']) == 4


def test_cli_run_headless_steps_without_crashing():
    info = run_headless(model='so101', steps=50)

    assert info['time'] > 0.0


@pytest.mark.parametrize('camera', [False, True])
@pytest.mark.parametrize('scene', ['flat', 'arena', 'none'])
def test_six_dof_loads_steps_and_drives_yaw(camera, scene):
    model = mujoco.MjModel.from_xml_string(
        build_model_xml('so101', six_dof=True, wrist_camera=camera, scene=scene)
    )
    sim = Simulation(model)
    assert model.nu == 7
    if scene != 'arena':  # arena also contains free joints for the graspable objects
        assert model.nq == 7
    assert 'wrist_yaw_joint' in sim.joint_names
    assert model.body('wrist_yaw_link').mass == pytest.approx(0.14)
    sim.step(count=500, targets={'wrist_yaw_joint': 0.3})
    assert sim.joint_state()['position']['wrist_yaw_joint'] == pytest.approx(0.3, abs=0.03)
    assert np.all(np.isfinite(sim.data.qpos))
    assert not np.any(sim.data.warning.number)


def test_six_dof_is_so101_only():
    with pytest.raises(ValueError, match='only for so101'):
        build_model_xml('so100', six_dof=True)


def test_actuator_transmissions_map_state_and_reset_by_joint_name():
    model = mujoco.MjModel.from_xml_string("""<mujoco><compiler angle="radian"/>
      <worldbody>
        <body><freejoint/><geom type="sphere" size=".01" mass=".1"/></body>
        <body><joint name="first" ref=".1"/><geom type="sphere" size=".01" mass=".1"/>
          <body pos="0 0 .1"><joint name="second" ref=".2"/>
            <geom type="sphere" size=".01" mass=".1"/></body>
        </body>
      </worldbody>
      <actuator><position name="second_motor" joint="second"/>
        <position name="first_motor" joint="first"/></actuator>
    </mujoco>""")
    sim = Simulation(model)
    assert sim.joint_names == ['second', 'first']
    sim.reset(settle_seconds=0)
    np.testing.assert_allclose(sim.data.ctrl, [0.2, 0.1])
    sim.data.joint('second').qpos[0] = 0.4
    sim.data.joint('first').qvel[0] = 0.5
    assert sim.joint_state()['position']['second'] == pytest.approx(0.4)
    assert sim.joint_state()['velocity']['first'] == pytest.approx(0.5)
    sim.set_joint_targets({'first': 0.3, 'second': -0.1})
    np.testing.assert_allclose(sim.data.ctrl, [-0.1, 0.3])
