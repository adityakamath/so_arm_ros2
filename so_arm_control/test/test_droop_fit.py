#!/usr/bin/env python3
"""
Test the droop calibration's numeric half (utilities/droop_fit.py).

No ROS node and no hardware: the sweep schedule, the least-squares fit (recovering known
parameters from synthetic measurements), its sanity checks, the compensator on/off comparison,
and the droop_compensator.yaml editor.
"""

import math
from pathlib import Path

import numpy as np
import pytest
from so_arm_control.utilities import droop_fit

FRACTIONS = [0.25, 0.5, 0.75, 1.0]


# ---- sweep schedule ---------------------------------------------------------------------------

def test_sweep_goes_out_and_retraces_back_to_rest():
    assert droop_fit.sweep_fractions(FRACTIONS) == [0.25, 0.5, 0.75, 1.0, 0.75, 0.5, 0.25, 0.0]


def test_sweep_with_a_single_step_is_rest_ready_rest():
    assert droop_fit.sweep_fractions([1.0]) == [1.0, 0.0]


@pytest.mark.parametrize('bad', [
    [], [0.0, 1.0], [0.5, 0.25, 1.0], [0.25, 0.25, 1.0], [0.25, 0.5], [0.5, 1.2],
])
def test_sweep_rejects_unusable_fractions(bad):
    with pytest.raises(ValueError):
        droop_fit.sweep_fractions(bad)


def test_interior_mask_excludes_the_two_ends():
    mask = droop_fit.interior_mask(droop_fit.sweep_fractions(FRACTIONS))
    assert mask.tolist() == [True, True, True, False, True, True, True, False]


# ---- fit --------------------------------------------------------------------------------------

def _synthetic(k_eff, friction, bias, rounds=3, noise=0.0, seed=0):
    """Measurements of one joint that obeys the model exactly (plus optional noise)."""
    fractions = np.array(droop_fit.sweep_fractions(FRACTIONS) * rounds)
    direction = np.array(([1.0] * 4 + [-1.0] * 4) * rounds)
    target = -1.5 + 2.0 * fractions
    tau = 0.05 + 0.4 * np.sin(1.2 * fractions + 0.3)  # varies with the pose, not with direction
    error = -tau / k_eff - direction * friction + bias
    error = error + np.random.default_rng(seed).normal(0.0, noise, error.shape)
    return tau, direction, error, target


def test_fit_recovers_known_parameters_exactly():
    fit = droop_fit.fit_joint('elbow_flex_joint', *_synthetic(11.0, 0.025, 0.008))
    assert fit.k_eff == pytest.approx(11.0, rel=1e-9)
    assert fit.friction_offset == pytest.approx(0.025, abs=1e-12)
    assert fit.bias == pytest.approx(0.008, abs=1e-12)
    assert fit.rms_after < 1e-12
    assert fit.rms_before > 0.01
    assert fit.poses == 8
    assert droop_fit.check_fit(fit) == []


def test_fit_with_noise_stays_close_and_passes_the_checks():
    fit = droop_fit.fit_joint('elbow_flex_joint', *_synthetic(11.0, 0.025, 0.008, noise=0.002))
    assert fit.k_eff == pytest.approx(11.0, rel=0.25)
    assert fit.friction_offset == pytest.approx(0.025, abs=0.004)
    assert droop_fit.check_fit(fit) == []


def test_fit_rejects_mismatched_array_lengths():
    tau, direction, error, target = _synthetic(11.0, 0.02, 0.0)
    with pytest.raises(ValueError):
        droop_fit.fit_joint('j', tau, direction[:-1], error, target)


def test_a_gravity_term_with_the_wrong_sign_gives_no_k_eff_and_is_rejected():
    fit = droop_fit.fit_joint('j', *_synthetic(-11.0, 0.02, 0.0))
    assert math.isnan(fit.k_eff)
    assert any('wrong sign' in p for p in droop_fit.check_fit(fit))


def test_implausibly_stiff_or_soft_fits_are_rejected():
    for k in (0.2, 5000.0):
        fit = droop_fit.fit_joint('j', *_synthetic(k, 0.02, 0.0))
        assert any('plausible range' in p for p in droop_fit.check_fit(fit)), k


def test_large_friction_or_bias_is_rejected():
    fit = droop_fit.fit_joint('j', *_synthetic(11.0, 0.12, 0.0))
    assert any('friction_offset' in p for p in droop_fit.check_fit(fit))
    fit = droop_fit.fit_joint('j', *_synthetic(11.0, 0.02, -0.12))
    assert any('bias' in p for p in droop_fit.check_fit(fit))


def test_no_measurable_droop_is_rejected():
    """What mock hardware (or a compensator that was left on) produces: errors near zero."""
    tau, direction, _, target = _synthetic(11.0, 0.02, 0.0)
    fit = droop_fit.fit_joint('j', tau, direction, np.full_like(tau, 1e-5), target)
    assert any('no droop' in p for p in droop_fit.check_fit(fit))


def test_data_that_cannot_separate_the_terms_is_rejected():
    """Torque proportional to direction: gravity and friction are indistinguishable."""
    tau, direction, _, target = _synthetic(11.0, 0.02, 0.0)
    tau = 0.3 * direction
    error = -tau / 11.0 - direction * 0.02
    fit = droop_fit.fit_joint('j', tau, direction, error, target)
    assert any('cannot separate' in p for p in droop_fit.check_fit(fit))


def test_too_few_poses_is_rejected():
    tau, direction, error, target = _synthetic(11.0, 0.02, 0.005, rounds=1)
    fit = droop_fit.fit_joint('j', tau[:5], direction[:5], error[:5], target[:5])
    assert any('pose/direction' in p for p in droop_fit.check_fit(fit))


def test_rounding_is_what_gets_written_and_verified():
    k, w, b = droop_fit.rounded([37.2961, 11.99449, 10.4401], [0.0124449], [-0.000304])
    assert k == [37.3, 11.99, 10.44]
    assert w == [0.01244]
    assert b == [-0.0003]


# ---- on/off comparison ------------------------------------------------------------------------

def _runs(off, on):
    fractions = droop_fit.sweep_fractions(FRACTIONS)
    return ({'j': np.array(off)}, fractions, {'j': np.array(on)}, fractions)


def test_comparison_passes_when_the_error_falls_enough():
    off = [0.03, 0.03, 0.03, 0.03, -0.03, -0.03, -0.03, 0.01]
    on = [0.004, -0.004, 0.003, 0.03, 0.004, -0.004, 0.003, 0.01]
    result = droop_fit.compare_runs(*_runs(off, on), min_improvement=2.0, floor=0.002)['j']
    assert result['passed']
    assert result['improvement'] > 5  # the ends (0.03 and 0.01) are left out


def test_comparison_fails_when_the_error_does_not_fall_enough():
    off = [0.03] * 8
    on = [0.02] * 8
    result = droop_fit.compare_runs(*_runs(off, on), min_improvement=2.0, floor=0.002)
    assert not result['j']['passed']


def test_comparison_passes_below_the_resolution_floor_even_without_improvement():
    off = [0.001] * 8
    on = [0.0015] * 8
    assert droop_fit.compare_runs(*_runs(off, on), min_improvement=2.0, floor=0.002)['j']['passed']


def test_comparison_ignores_the_end_poses():
    off = [0.03, 0.03, 0.03, 0.5, 0.03, 0.03, 0.03, 0.5]
    on = [0.003, 0.003, 0.003, 0.5, 0.003, 0.003, 0.003, 0.5]  # ends unchanged, as designed
    assert droop_fit.compare_runs(*_runs(off, on), min_improvement=2.0, floor=0.002)['j']['passed']


# ---- config editor ----------------------------------------------------------------------------

SAMPLE = """\
# Header comment that must survive.
so101:
  real:
    enabled: true
    # Hand-written provenance that must survive.
    k_eff: [25.74, 7.73, 9.64]
    friction_offset: [0.01291, 0.02485, 0.01324]
    bias: [-0.00516, 0.01885, 0.00294]
    # The range it was validated in.
    command_min: [0.5, -1.55, -0.99]
    command_max: [1.72, 0.5, 0.5]
  mujoco:
    enabled: true
    k_eff: [25.74, 12.87, 12.87]  # overwritten by control.launch.py
    friction_offset: [0.0, 0.0, 0.0]
    bias: [0.0, 0.0, 0.0]
  mock:
    enabled: false
    k_eff: [25.74, 7.73, 9.64]
# Comment about the SO-100 between the models.
so100:
  real:
    enabled: false
    k_eff: [25.0, 10.0, 10.0]
    friction_offset: [0.0, 0.0, 0.0]
    bias: [0.0, 0.0, 0.0]
"""

NEW = {
    'k_eff': [37.3, 11.99, 10.44],
    'friction_offset': [0.01244, 0.02699, 0.01591],
    'bias': [-0.0003, 0.01013, 0.00419],
    'command_min': [0.5, -1.55, -0.99],
    'command_max': [1.72, 0.5, 0.5],
}


def _update(text, **overrides):
    args = {**NEW, 'note': 'fitted on test data', **overrides}
    return droop_fit.update_droop_config(text, 'so101', 'real', **args)


def _block(text, header):
    """Return the lines of one `header:` block, for comparing blocks that must not change."""
    lines = text.splitlines()
    start = lines.index(header)
    indent = len(header) - len(header.lstrip())
    out = [lines[start]]
    for line in lines[start + 1:]:
        if line.strip() and len(line) - len(line.lstrip()) <= indent:
            break
        out.append(line)
    return out


def test_update_writes_the_values_and_leaves_other_blocks_and_comments_alone():
    updated = _update(SAMPLE)
    assert '    k_eff: [37.30, 11.99, 10.44]\n' in updated
    assert '    friction_offset: [0.01244, 0.02699, 0.01591]\n' in updated
    assert '    bias: [-0.00030, 0.01013, 0.00419]\n' in updated
    assert '    command_max: [1.7200, 0.5000, 0.5000]\n' in updated
    for untouched in ('  mujoco:', '  mock:', 'so100:'):
        assert _block(updated, untouched) == _block(SAMPLE, untouched)
    for comment in (
        '# Header comment that must survive.',
        '# Hand-written provenance that must survive.',
        '# The range it was validated in.',
        '# Comment about the SO-100 between the models.',
    ):
        assert comment in updated
    assert '# overwritten by control.launch.py' in updated


def test_update_changes_only_the_lines_of_the_real_block():
    before, after = SAMPLE.splitlines(), _update(SAMPLE).splitlines()
    changed = [line for line in after if line not in before]
    assert all(line.startswith('    ') for line in changed)
    # the five value lines plus the one note line; enabled was already true
    assert len(changed) == 6, changed


def test_update_note_is_recorded_once_and_replaced_by_the_next_run():
    once = _update(SAMPLE, note='first run\nsecond line')
    assert once.count(droop_fit.NOTE_MARK) == 2
    twice = _update(once, note='later run')
    assert twice.count(droop_fit.NOTE_MARK) == 1
    assert 'later run' in twice and 'first run' not in twice
    assert twice.index(droop_fit.NOTE_MARK) < twice.index('    k_eff: [37.30')


def test_update_is_idempotent():
    once = _update(SAMPLE)
    assert _update(once) == once


def test_update_enables_a_disabled_block_and_can_disable():
    assert '    enabled: true\n' in droop_fit.update_droop_config(
        SAMPLE,
        'so100',
        'real',
        k_eff=[20.0] * 3,
        friction_offset=[0.0] * 3,
        bias=[0.0] * 3,
        command_min=[0.0] * 3,
        command_max=[1.0] * 3,
        note='n',
    )
    assert '    enabled: false\n' in _update(SAMPLE, enabled=False)


def test_update_adds_command_range_lines_a_block_does_not_have_yet():
    updated = droop_fit.update_droop_config(
        SAMPLE,
        'so100',
        'real',
        k_eff=[20.0] * 3,
        friction_offset=[0.0] * 3,
        bias=[0.0] * 3,
        command_min=[0.0, -1.0, -1.0],
        command_max=[1.0, 1.0, 1.0],
        note='n',
    )
    block = _block(updated, 'so100:')
    assert '    command_min: [0.0000, -1.0000, -1.0000]' in block
    assert block.index('    command_min: [0.0000, -1.0000, -1.0000]') > block.index(
        '    bias: [0.00000, 0.00000, 0.00000]'
    )
    assert _block(updated, '  real:')  # still parses as a block


def test_update_keeps_a_trailing_comment_on_a_replaced_line():
    text = SAMPLE.replace(
        '    command_max: [1.72, 0.5, 0.5]', '    command_max: [1.72, 0.5, 0.5]  # keep me'
    )
    assert '    command_max: [1.7200, 0.5000, 0.5000]  # keep me\n' in _update(text)


def test_update_preserves_windows_line_endings():
    updated = _update(SAMPLE.replace('\n', '\r\n'))
    assert '\r\n' in updated
    assert updated.count('\n') == updated.count('\r\n')


@pytest.mark.parametrize('model, profile', [('so102', 'real'), ('so101', 'sim')])
def test_update_raises_for_a_missing_block(model, profile):
    with pytest.raises(ValueError):
        droop_fit.update_droop_config(
            SAMPLE,
            model,
            profile,
            k_eff=[1.0] * 3,
            friction_offset=[0.0] * 3,
            bias=[0.0] * 3,
            command_min=[0.0] * 3,
            command_max=[1.0] * 3,
            note='n',
        )


def test_update_raises_when_the_block_has_no_k_eff():
    with pytest.raises(ValueError):
        _update(
            SAMPLE.replace(
                'so101:\n  real:\n    enabled: true\n',
                'so101:\n  real:\n    enabled: true\n    x: 1\n',
            ).replace(
                '    k_eff: [25.74, 7.73, 9.64]\n'
                '    friction_offset: [0.01291, 0.02485, 0.01324]\n'
                '    bias: [-0.00516, 0.01885, 0.00294]\n',
                '',
                1,
            )
        )


_SHIPPED = Path(__file__).resolve().parents[1] / 'config' / 'droop_compensator.yaml'


@pytest.mark.skipif(
    not _SHIPPED.is_file(), reason='so_arm_control sources not next to this package'
)
def test_update_handles_the_shipped_config():
    import yaml

    text = _SHIPPED.read_text()
    updated = _update(text)
    parsed = yaml.safe_load(updated)
    real = parsed['so101']['real']
    assert real['k_eff'] == [37.3, 11.99, 10.44]
    assert real['enabled'] is True
    original = yaml.safe_load(text)
    for model in ('so101', 'so100'):
        for profile in ('mujoco', 'mock') if model == 'so101' else ('real', 'mujoco', 'mock'):
            assert parsed[model][profile] == original[model][profile]
    assert _update(updated) == updated


def test_locate_source_config_finds_the_workspace_copy(tmp_path):
    source = (
        tmp_path / 'src' / 'so_arm_ros2' / 'so_arm_control' / 'config' / 'droop_compensator.yaml'
    )
    source.parent.mkdir(parents=True)
    source.write_text('so101: {}\n')
    installed = (
        tmp_path / 'install' / 'share' / 'so_arm_control' / 'config' / 'droop_compensator.yaml'
    )
    installed.parent.mkdir(parents=True)
    installed.write_text('so101: {}\n')
    assert Path(droop_fit.locate_source_config(installed)) == source.resolve()


def test_locate_source_config_gives_up_when_it_is_not_unique_or_not_found(tmp_path):
    installed = (
        tmp_path / 'install' / 'share' / 'so_arm_control' / 'config' / 'droop_compensator.yaml'
    )
    installed.parent.mkdir(parents=True)
    installed.write_text('x')
    assert droop_fit.locate_source_config(installed) is None  # no src/
    for name in ('a', 'b'):
        copy = tmp_path / 'src' / name / 'so_arm_control' / 'config' / 'droop_compensator.yaml'
        copy.parent.mkdir(parents=True)
        copy.write_text('x')
    assert droop_fit.locate_source_config(installed) is None  # ambiguous
