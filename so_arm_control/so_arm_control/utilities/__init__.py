"""Lightweight joint-message and URDF helpers shared by arm control nodes."""

import math
from pathlib import Path
import xml.etree.ElementTree as ElementTree

import yaml

VALID_MODELS = ('so100', 'so101')


def deep_merge(base: dict, overlay: dict) -> dict:
    """Return `base` with `overlay` merged in: maps merge key by key, anything else is replaced."""
    merged = dict(base)
    for key, value in overlay.items():
        if isinstance(value, dict) and isinstance(merged.get(key), dict):
            merged[key] = deep_merge(merged[key], value)
        else:
            merged[key] = value
    return merged


def load_config(path, six_dof: bool = False) -> dict:
    """
    Return the YAML file at `path`.

    With `six_dof`, the section of `six_dof.yaml` (in the same folder) that is named after the
    file is merged over it, so the file itself stays the stock-wrist version.
    """
    path = Path(path)
    config = yaml.safe_load(path.read_text(encoding='utf-8'))
    if six_dof:
        overlay = yaml.safe_load((path.parent / 'six_dof.yaml').read_text(encoding='utf-8'))
        config = deep_merge(config, overlay.get(path.name, {}))
    return config


def load_urdf_config(path, model: str) -> dict:
    """
    Return urdf_config.yaml for `model`, flat.

    The top-level keys (shared by both arms) come first, then the section named after the model
    (a map, e.g. `so100:`) is merged over them. Sections are never returned, so the result can be
    passed to xacro as `key:=value`.
    """
    with open(path, encoding='utf-8') as stream:
        config = yaml.safe_load(stream)
    names = [key for key, value in config.items() if isinstance(value, dict)]
    sections = {name: config.pop(name) for name in names}
    return config | sections.get(model, {})


def joint_positions(message) -> dict[str, float]:
    """Return a position map, rejecting truncated, ambiguous or non-finite messages."""
    names, positions = message.name, message.position
    if not names or len(names) != len(positions):
        raise ValueError('joint names and positions must be nonempty and have equal lengths')
    if len(set(names)) != len(names) or not all(names):
        raise ValueError('joint names must be nonempty and unique')
    if not all(math.isfinite(value) for value in positions):
        raise ValueError('joint positions must be finite')
    return dict(zip(names, positions))


def parse_joint_velocity_and_limits(
    urdf_xml: str,
    joint_names: list[str] | None,
) -> tuple[dict[str, float], dict[str, tuple[float, float]]]:
    """
    Return (max_velocity, limits) parsed from urdf_xml.

    max_velocity prefers ros2_control's own <param name="max_velocity"> (the real, servo-derived
    ceiling) over the kinematic <joint>'s own <limit velocity="..."> (a dummy placeholder in this
    project's URDFs - see so_arm_description's *.urdf.xacro comments). limits is each joint's
    (lower, upper) position range, from its kinematic <joint>'s own <limit>.
    joint_names=None parses every joint found; otherwise only the given names are included.
    """
    root = ElementTree.fromstring(urdf_xml)

    limits: dict[str, tuple[float, float]] = {}
    max_velocity: dict[str, float] = {}
    for joint_elem in root.findall('joint'):
        name = joint_elem.get('name')
        if joint_names is not None and name not in joint_names:
            continue
        limit_elem = joint_elem.find('limit')
        if limit_elem is None:
            continue
        lower, upper = limit_elem.get('lower'), limit_elem.get('upper')
        if lower is not None and upper is not None:
            limits[name] = (float(lower), float(upper))
        velocity = limit_elem.get('velocity')
        if velocity is not None:
            max_velocity[name] = float(velocity)

    for ros2_control_elem in root.findall('ros2_control'):
        for joint_elem in ros2_control_elem.findall('joint'):
            name = joint_elem.get('name')
            if joint_names is not None and name not in joint_names:
                continue
            for param_elem in joint_elem.findall('param'):
                if param_elem.get('name') == 'max_velocity' and param_elem.text:
                    max_velocity[name] = float(param_elem.text)

    return max_velocity, limits
