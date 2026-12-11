#!/usr/bin/env python3
"""
The numeric half of the droop calibration (droop_calibration_node).

No ROS dependency, so it is unit-tested on its own: the pose sweep schedule, the per-joint
least-squares fit and its sanity checks, the compensator-on/off comparison, and the editor that
writes a fit into so_arm_control's droop_compensator.yaml without touching its comments or other
blocks.

The model is the one droop_compensator applies to every position command:

    offset = tau(q) / k_eff + dir * friction_offset - bias

With the compensator off, the arm settles `error = achieved - target` away from a command, which
is the negative of that offset:

    error = -tau * a - dir * w + b        (a = 1 / k_eff, w = friction_offset, b = bias)

tau is the URDF's gravity torque at the *achieved* pose and dir the sign of the joint's last move.
"""

from dataclasses import dataclass
import math
from pathlib import Path
import re

import numpy as np

# The joints droop_compensator compensates, in the order of droop_compensator.yaml's lists.
FIT_JOINTS = ('shoulder_lift_joint', 'elbow_flex_joint', 'wrist_flex_joint')

# Sanity bounds on a fit. Outside them the fit describes a measurement problem (no power, a loose
# joint, too little data), not the arm, and is never written to the config.
K_EFF_RANGE = (1.0, 1000.0)  # N*m/rad. The shipped SO-101 values are 8-26.
OFFSET_LIMIT = 0.08          # rad, for friction_offset and bias: below droop_compensator's 0.1 cap
MAX_CONDITION = 1000.0       # of the design matrix: above it the three terms cannot be separated
MIN_DROOP = 1e-3               # rad rms: less error than this means there is no droop to fit
MIN_POSES = 6  # distinct pose + approach direction combinations (the README's minimum)


def sweep_fractions(fractions):
    """
    Return the poses of one round, as fractions of the way from `rest` (0) to `ready` (1).

    `fractions` is the way out, strictly increasing and ending at 1.0, e.g. [0.25, 0.5, 0.75, 1.0].
    The round retraces it back to rest, so every interior pose is reached from both directions:
    [0.25, 0.5, 0.75, 1.0, 0.75, 0.5, 0.25, 0.0].
    """
    out = [float(f) for f in fractions]
    if not out:
        raise ValueError('fractions must not be empty')
    if any(not 0.0 < f <= 1.0 for f in out):
        raise ValueError(f'fractions must lie in (0, 1], got {out}')
    if any(b <= a for a, b in zip(out, out[1:])):
        raise ValueError(f'fractions must be strictly increasing, got {out}')
    if out[-1] != 1.0:
        raise ValueError(f'fractions must end at 1.0 (the `ready` pose), got {out}')
    return out + out[-2::-1] + [0.0]


def interior_mask(fractions):
    """
    Mark the rows reached strictly between the ends.

    At `rest` and `ready` the compensator is held back by its command range (it never pushes a
    command outside it), so they say nothing about it.
    """
    f = np.asarray(fractions, dtype=float)
    return (f > 0.0) & (f < 1.0)


@dataclass
class JointFit:
    joint: str
    k_eff: float  # nan if the gravity term fitted with the wrong sign
    friction_offset: float
    bias: float
    rms_before: float  # rad, of the measured error
    rms_after: float  # rad, of what the fit leaves unexplained (in-sample)
    condition: float
    poses: int  # distinct (commanded pose, approach direction) combinations
    tau_span: float  # N*m, max - min of the gravity torque over the data


def fit_joint(joint, tau, direction, error, target):
    """
    Fit one joint by least squares.

    All four arguments are per measurement: the gravity torque at the achieved pose, the
    direction of the joint's last move, the error (achieved - target) and the commanded position.
    """
    tau = np.asarray(tau, dtype=float)
    direction = np.asarray(direction, dtype=float)
    error = np.asarray(error, dtype=float)
    target = np.asarray(target, dtype=float)
    if not (len(tau) == len(direction) == len(error) == len(target)):
        raise ValueError('tau, direction, error and target must have one entry per measurement')
    design = np.column_stack([-tau, -direction, np.ones_like(tau)])
    solution, *_ = np.linalg.lstsq(design, error, rcond=None)
    a, w, b = (float(v) for v in solution)
    residual = error - design @ solution
    return JointFit(
        joint=joint,
        k_eff=1.0 / a if a > 0.0 else math.nan,
        friction_offset=w,
        bias=b,
        rms_before=float(np.sqrt(np.mean(error**2))),
        rms_after=float(np.sqrt(np.mean(residual**2))),
        condition=float(np.linalg.cond(design)),
        poses=len({(round(float(t), 4), float(d)) for t, d in zip(target, direction)}),
        tau_span=float(tau.max() - tau.min()),
    )


def check_fit(fit):
    """Why a fit cannot be trusted, as a list of sentences; empty if it can."""
    problems = []
    if not math.isfinite(fit.k_eff):
        problems.append('the gravity term fitted with the wrong sign (k_eff would be negative)')
    elif not K_EFF_RANGE[0] <= fit.k_eff <= K_EFF_RANGE[1]:
        problems.append(
            f'k_eff {fit.k_eff:.2f} is outside the plausible range {K_EFF_RANGE} N*m/rad'
        )
    for name, value in (('friction_offset', fit.friction_offset), ('bias', fit.bias)):
        if abs(value) > OFFSET_LIMIT:
            problems.append(f'{name} {value:+.4f} rad is larger than {OFFSET_LIMIT} rad')
    if fit.condition > MAX_CONDITION:
        problems.append(
            f'the data cannot separate gravity, friction and bias (condition {fit.condition:.0f})'
        )
    if fit.rms_before < MIN_DROOP:
        problems.append(
            f'the measured error is only {fit.rms_before:.5f} rad rms: there is no droop to fit '
            '(mock hardware, or the compensator was not off)'
        )
    if fit.poses < MIN_POSES:
        problems.append(
            f'only {fit.poses} distinct pose/direction combinations, '
            f'at least {MIN_POSES} are needed'
        )
    return problems


def rounded(k_eff, friction_offset, bias):
    """
    Round to the precision written to the config.

    The verification run uses these same rounded values, so what is verified is exactly what is
    stored.
    """
    return (
        [round(float(v), 2) for v in k_eff],
        [round(float(v), 5) for v in friction_offset],
        [round(float(v), 5) for v in bias],
    )


def compare_runs(error_off, fractions_off, error_on, fractions_on, min_improvement, floor):
    """
    Interior-pose rms error of the compensator-off run against the compensator-on run.

    Per joint, passed means the error fell by at least `min_improvement` times, or is already
    below `floor` (rad): the servos' deadband is about 0.006 rad, so a smaller error is not
    something the compensator can still improve. `error_*` map joint -> per-measurement errors.
    """
    mask_off = interior_mask(fractions_off)
    mask_on = interior_mask(fractions_on)
    result = {}
    for joint in error_off:
        before = float(np.sqrt(np.mean(np.asarray(error_off[joint])[mask_off] ** 2)))
        after = float(np.sqrt(np.mean(np.asarray(error_on[joint])[mask_on] ** 2)))
        result[joint] = {
            'rms_off': before,
            'rms_on': after,
            'improvement': before / after if after > 0.0 else math.inf,
            'passed': after <= floor or after * min_improvement <= before,
        }
    return result


# ---- droop_compensator.yaml editing -------------------------------------------------------------

NOTE_MARK = '# [droop_calibration]'


def _format_list(values, digits):
    return '[' + ', '.join(f'{v:.{digits}f}' for v in values) + ']'


def _indent(line):
    return len(line) - len(line.lstrip(' '))


def _find_key(lines, start, key, indent, end=None):
    """Index of the first line from `start` that is `key:` at exactly `indent` spaces."""
    pattern = re.compile(rf'^ {{{indent}}}{re.escape(key)}:(\s|$)')
    for i in range(start, len(lines) if end is None else end):
        if pattern.match(lines[i]):
            return i
    return None


def _block_end(lines, start, indent):
    """Index just past the block whose header is at `start` (child lines are indented deeper)."""
    for i in range(start + 1, len(lines)):
        if lines[i].strip() and _indent(lines[i]) <= indent:
            return i
    return len(lines)


def update_droop_config(
    text,
    model,
    profile,
    k_eff,
    friction_offset,
    bias,
    command_min,
    command_max,
    note,
    enabled=True,
):
    """
    `text` of droop_compensator.yaml with the `<model>: <profile>:` block updated.

    Only the lines of that block's `enabled`, `k_eff`, `friction_offset`, `bias`, `command_min`
    and `command_max` change; everything else, comments included, is preserved byte for byte.
    A `[droop_calibration]` note above the block's `k_eff` records how the values came about and is
    replaced by the next run (other comments are never touched). The lists are written as given,
    so round them first (rounded()). Raises ValueError if the block or its `k_eff` is missing.
    """
    lines = text.splitlines(keepends=True)
    newline = '\r\n' if text.count('\r\n') > text.count('\n') / 2 else '\n'

    i_model = _find_key(lines, 0, model, 0)
    if i_model is None:
        raise ValueError(f'no top-level `{model}:` block in the config')
    i_profile = _find_key(lines, i_model + 1, profile, 2, _block_end(lines, i_model, 0))
    if i_profile is None:
        raise ValueError(f'no `{profile}:` block under `{model}:` in the config')
    end = _block_end(lines, i_profile, 2)

    # Drop the previous note, then find where the values live.
    lines = [
        ln
        for i, ln in enumerate(lines)
        if not (i_profile < i < end and ln.lstrip().startswith(NOTE_MARK))
    ]

    def set_value(key, value_text, after=None):
        # The block grows when a missing key is inserted, so its end is looked up every time.
        end = _block_end(lines, i_profile, 2)
        i = _find_key(lines, i_profile + 1, key, 4, end)
        if i is not None:
            comment = re.search(r'\s+#.*$', lines[i].rstrip('\r\n'))
            lines[i] = f'    {key}: {value_text}{comment.group(0) if comment else ""}{newline}'
            return
        if after is None:
            raise ValueError(f'`{model}.{profile}` has no `{key}:` line to update')
        j = _find_key(lines, i_profile + 1, after, 4, end)
        lines.insert(j + 1, f'    {key}: {value_text}{newline}')

    set_value('enabled', 'true' if enabled else 'false')
    set_value('k_eff', _format_list(k_eff, 2))
    set_value('friction_offset', _format_list(friction_offset, 5), after='k_eff')
    set_value('bias', _format_list(bias, 5), after='friction_offset')
    set_value('command_min', _format_list(command_min, 4), after='bias')
    set_value('command_max', _format_list(command_max, 4), after='command_min')

    i_k = _find_key(lines, i_profile + 1, 'k_eff', 4, _block_end(lines, i_profile, 2))
    lines[i_k:i_k] = [f'    {NOTE_MARK} {ln}{newline}' for ln in note.splitlines()]
    return ''.join(lines)


def locate_source_config(installed_path):
    """
    Find the workspace-source copy of an installed droop_compensator.yaml, or None.

    colcon installs the config by copying it, so editing the installed file alone would be lost on
    the next build. Walks up from `<ws>/install/...` to `<ws>/src` and looks for the one
    so_arm_control/config/droop_compensator.yaml there.
    """
    for parent in Path(installed_path).resolve().parents:
        if parent.name == 'install' or parent.name.startswith('install_'):
            src = parent.parent / 'src'
            if src.is_dir():
                matches = sorted(src.glob('**/so_arm_control/config/droop_compensator.yaml'))
                return str(matches[0]) if len(matches) == 1 else None
    return None
