"""
Resolve arm assets, compile the MJCF xacro and step standalone MuJoCo physics.

Standalone MuJoCo core for so_arm: resolve so_arm_description's assets, compile
so_arm.mjcf.xacro, and step physics. No ROS required.
"""

import math
import os
from pathlib import Path

import mujoco
import numpy as np
import xacro

VALID_MODELS = ('so100', 'so101')

# Mesh paths in the committed mjcf/<model>.xml are written relative to that file, so the
# checkout stays portable across machines; build_model_xml() swaps the resolved absolute path
# back in when it loads one. Shared by the fast path below and committed_model_xml(), so the
# reader and the writer can't drift apart on it.
COMMITTED_DESCRIPTION_PATH = '../../so_arm_description'


def _package_dir(package: str, env_var: str, marker: str) -> str:
    """
    Resolve a package from an environment override, ament or the source checkout.

    env_var override -> ament_index (if ROS is sourced) -> sibling source checkout (this
    package and `package` live side by side under so_arm_ros2/). `marker` is a path, relative
    to the package root, used to sanity-check the sibling-checkout fallback.
    """
    override = os.environ.get(env_var)
    if override:
        return override

    try:
        from ament_index_python.packages import get_package_share_directory

        return get_package_share_directory(package)
    except Exception:
        pass

    sibling = Path(__file__).resolve().parents[2] / package
    if (sibling / marker).exists():
        return str(sibling)

    raise FileNotFoundError(
        f'Could not locate {package} share dir. Set {env_var}, source a workspace with it '
        f'built, or check it out as a sibling of so_arm_mujoco.'
    )


def description_share_dir() -> str:
    """Where so_arm_description's meshes (and URDF) live - the mjcf itself moved here."""
    return _package_dir('so_arm_description', 'SO_ARM_DESCRIPTION_SHARE', 'meshes')


def mujoco_share_dir() -> str:
    """
    Locate this package's MJCF assets using the common package-resolution rules.

    Where this package's own mjcf/ lives - same resolution as description_share_dir, but
    for so_arm_mujoco itself, since mjcf/so_arm.mjcf.xacro's xacro:include of sts3215.mjcf.xacro
    needs `$(find so_arm_mujoco)` resolved too.
    """
    return _package_dir('so_arm_mujoco', 'SO_ARM_MUJOCO_SHARE', 'mjcf/so_arm.mjcf.xacro')


VALID_SCENES = ('flat', 'arena', 'none')


def build_model_xml(
    model: str,
    wrist_camera: bool = True,
    scene: str = 'flat',
    description_share: str = None,
    mujoco_share: str = None,
    six_dof: bool = False,
    pgripper: bool = False,
) -> str:
    """
    Xacro so_arm.mjcf.xacro -> compiled MJCF XML string.

    Resolves `$(find so_arm_description)` and `$(find so_arm_mujoco)` ourselves (via
    description_share_dir/mujoco_share_dir) before handing the xacro to the `xacro` library, so
    this works without a sourced ROS environment - xacro's own `$(find ...)` substitution needs
    ament_index + a built/sourced workspace, which standalone use explicitly should not require.

    `scene` selects one of the named MJCF scenes in mjcf/scenes/ (`flat`: skybox+floor, the
    default; `arena`: flat plus a small graspable-cubes-and-tray tabletop workspace, all within
    SO101's measured reach - see mjcf/scenes/arena.mjcf.xacro) or `'none'` to omit the
    free-standing scene entirely, e.g. to compose the arm into an external one instead.

    For the defaults (wrist_camera=True, scene='flat', no description_share override), this
    skips the xacro recompile and reads mjcf/<model>.xml directly instead - so100/so101's
    geometry is fixed (sourced from URDF, which doesn't change), so that committed file doesn't
    go stale. Any other combination still compiles live via xacro, as before. Regenerate the
    committed file via `python3 -m so_arm_mujoco.cli build --model <model>` if so_arm.mjcf.xacro
    (or the URDF it's derived from) ever actually changes.
    """
    if model not in VALID_MODELS:
        raise ValueError(f'model must be one of {VALID_MODELS}, got {model!r}')
    if six_dof and model != 'so101':
        raise ValueError('6dof is supported only for so101')
    if pgripper and model != 'so101':
        raise ValueError('pgripper is supported only for so101')
    if scene not in VALID_SCENES:
        raise ValueError(f'scene must be one of {VALID_SCENES}, got {scene!r}')

    mujoco_dir = mujoco_share or mujoco_share_dir()

    # No committed pgripper model: it is always compiled from the xacro.
    if wrist_camera and scene == 'flat' and description_share is None and not pgripper:
        static_path = committed_mjcf_path(model, mujoco_dir, six_dof=six_dof)
        if static_path.is_file():
            desc_dir = description_share_dir()
            return static_path.read_text().replace(COMMITTED_DESCRIPTION_PATH, str(desc_dir))

    desc_dir = description_share or description_share_dir()
    xacro_path = Path(mujoco_dir) / 'mjcf' / 'so_arm.mjcf.xacro'
    raw = xacro_path.read_text()
    raw = raw.replace('$(find so_arm_description)', str(desc_dir))
    raw = raw.replace('$(find so_arm_mujoco)', str(mujoco_dir))

    mappings = {
        'so_arm_config': model,
        'scene': scene,
        'wrist_camera_mjcf': 'true' if wrist_camera else 'false',
        '6dof': 'true' if six_dof else 'false',
        'pgripper': 'true' if pgripper else 'false',
    }
    doc = xacro.parse(raw)
    xacro.process_doc(doc, mappings=mappings)
    return doc.toprettyxml(indent='  ')


def committed_mjcf_path(model: str, mujoco_share: str = None, *, six_dof: bool = False) -> Path:
    """Where this model's committed, pre-compiled MJCF lives (build_model_xml's fast path)."""
    suffix = '_6dof' if six_dof else ''
    return Path(mujoco_share or mujoco_share_dir()) / 'mjcf' / f'{model}{suffix}.xml'


def _committed_header(model: str, six_dof: bool = False) -> str:
    variant = ' 6dof:=true' if six_dof else ''
    lines = [
        (
            f'Autogenerated from so_arm.mjcf.xacro (so_arm_config:={model}{variant}) '
            '- do not edit by hand.'
        ),
        'Regenerate every committed model after an mjcf/*.xacro (or URDF) change using',
        'the CLI build subcommand with its commit flag (see README).',
        '',
        'test_generated_assets.py fails if this file drifts from the xacro, so CI catches a',
        'missed regeneration instead of letting the stale copy silently win - build_model_xml()',
        'reads this file directly for default arguments rather than recompiling the xacro.',
        '',
        f'Mesh paths stay relative ({COMMITTED_DESCRIPTION_PATH}) so the checkout stays',
        'portable; build_model_xml() swaps the resolved absolute path back in when it loads.',
    ]
    width = max(len(line) for line in lines)
    rule = f'<!-- {"=" * (width + 2)} -->'
    body = '\n'.join(f'<!--   {line.ljust(width)} -->' for line in lines)
    return f'<?xml version="1.0" ?>\n{rule}\n{body}\n{rule}\n'


def committed_model_xml(
    model: str,
    description_share: str = None,
    mujoco_share: str = None,
    *,
    six_dof: bool = False,
) -> str:
    """
    Generate the exact MJCF text and relative mesh paths expected in a committed model.

    Exactly the text mjcf/<model>.xml should contain: a live xacro compile, mesh paths made
    relative, and the standard do-not-edit header in place of xacro's own preamble.

    Single source of truth for that format - `cli.py build --commit` writes it and
    test_generated_assets.py compares against it, so a regeneration can't disagree with the
    check that enforces it.
    """
    desc_dir = description_share or description_share_dir()
    # Passing description_share explicitly is what forces a live recompile here: otherwise
    # build_model_xml's fast path would hand back the very file we're regenerating.
    xml = build_model_xml(
        model, description_share=desc_dir, mujoco_share=mujoco_share, six_dof=six_dof
    )
    xml = xml.replace(str(desc_dir), COMMITTED_DESCRIPTION_PATH)
    # Drop xacro's own <?xml?> declaration and source preamble; ours replaces them.
    return _committed_header(model, six_dof) + xml[xml.index('<mujoco'):]  # fmt: skip


class Simulation:
    """
    Owns model/data, steps physics.

    No rendering, no wall-clock pacing - caller-paced, so
    the same class backs the interactive viewer, headless tests, and Gymnasium envs unmodified.
    """

    def __init__(self, model: mujoco.MjModel):
        self.model = model
        self.data = mujoco.MjData(model)
        # Use MuJoCo's transmission mapping; actuator order need not match qpos,
        # and a scene may contain free bodies before the robot.
        joint_ids = model.actuator_trnid[:, 0]
        if any(model.actuator_trntype != mujoco.mjtTrn.mjTRN_JOINT):
            raise ValueError('Simulation requires joint-transmission actuators')
        if any(model.jnt_type[joint_ids] != mujoco.mjtJoint.mjJNT_HINGE):
            raise ValueError('Simulation requires one hinge joint per actuator')
        self.joint_names = [model.joint(int(joint)).name for joint in joint_ids]
        if len(set(self.joint_names)) != len(self.joint_names):
            raise ValueError('Simulation requires a single actuator per joint')
        mujoco.mj_forward(self.model, self.data)

    def reset(self, settle_seconds: float = 0.5):
        mujoco.mj_resetData(self.model, self.data)
        mujoco.mj_forward(self.model, self.data)
        self.data.ctrl[:] = [self.data.joint(name).qpos[0] for name in self.joint_names]
        settle_steps = int(settle_seconds / self.model.opt.timestep)
        for _ in range(settle_steps):
            mujoco.mj_step(self.model, self.data)
        self.data.time = 0.0

    def set_joint_targets(self, targets: dict):
        # Validate the entire update before changing any actuator. A bad later entry
        # must not leave the simulator executing a partially applied command.
        updates = [(self.joint_names.index(name), value) for name, value in targets.items()]
        if not all(math.isfinite(value) for _, value in updates):
            raise ValueError('joint targets must be finite')
        for index, value in updates:
            self.data.ctrl[index] = value

    def step(self, count: int = 1, targets: dict = None):
        if targets:
            self.set_joint_targets(targets)
        for _ in range(count):
            mujoco.mj_step(self.model, self.data)

    def joint_state(self) -> dict:
        return {
            'position': {name: float(self.data.joint(name).qpos[0]) for name in self.joint_names},
            'velocity': {name: float(self.data.joint(name).qvel[0]) for name in self.joint_names},
        }

    def ee_pose(self, site_name: str = 'end_effector_link') -> dict:
        site = self.data.site(site_name)
        quat = np.empty(4)
        mujoco.mju_mat2Quat(quat, site.xmat)
        return {'position': np.array(site.xpos), 'orientation': quat}

    def info(self) -> dict:
        return {
            'time': float(self.data.time),
            'ncon': int(self.data.ncon),
            'warnings': [int(w) for w in self.data.warning.number if w],
        }
