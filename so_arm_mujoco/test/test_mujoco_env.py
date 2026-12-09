"""Gymnasium envs: single-arm SoArmEnv and vectorized SoArmVecEnv (N independent instances)."""

import time

import numpy as np
import pytest
from so_arm_mujoco.mujoco_env import SoArmEnv, SoArmVecEnv


def test_soarm_env_reset_returns_obs_in_space():
    env = SoArmEnv()
    obs, info = env.reset()

    assert env.observation_space.contains(obs)


def test_soarm_env_step_returns_obs_in_space():
    env = SoArmEnv()
    env.reset()
    action = env.action_space.sample()

    obs, reward, terminated, truncated, info = env.step(action)

    assert env.observation_space.contains(obs)
    assert reward == 0.0
    assert terminated is False
    assert truncated is False


def test_vecenv_reset_shape_matches_num_envs():
    vec = SoArmVecEnv(num_envs=4)
    obs, infos = vec.reset()

    assert obs.shape == (4,) + vec.observation_space.shape


def test_vecenv_instances_are_independent():
    vec = SoArmVecEnv(num_envs=3)
    vec.reset()

    actions = np.zeros((3,) + vec.action_space.shape, dtype=np.float32)
    actions[0] = vec.action_space.high  # only env 0 gets pushed hard

    obs, rewards, terms, truncs, infos = vec.step(actions)

    assert not np.allclose(obs[0], obs[1])
    assert np.allclose(obs[1], obs[2])


def test_vecenv_100_instances_step_within_budget():
    vec = SoArmVecEnv(num_envs=100)
    vec.reset()
    actions = np.stack([vec.action_space.sample() for _ in range(100)])

    start = time.time()
    vec.step(actions)
    elapsed = time.time() - start

    assert elapsed < 5.0


@pytest.mark.parametrize('six_dof', [False, True])
def test_variant_spaces_and_invalid_actions_are_atomic(six_dof):
    env = SoArmEnv(six_dof=six_dof)
    vec = SoArmVecEnv(2, six_dof=six_dof)
    count = 7 if six_dof else 6
    assert env.action_space.shape == vec.action_space.shape == (count,)
    assert env.reset()[0].shape == (2 * count + 7,)
    assert vec.reset()[0].shape == (2, 2 * count + 7)
    for action in [np.zeros(count - 1), np.full(count, np.nan)]:
        with pytest.raises(ValueError, match='finite action'):
            env.step(action)
        assert env.sim.data.time == 0
    for actions in [np.zeros((1, count)), np.zeros((3, count)), np.full((2, count), np.inf)]:
        with pytest.raises(ValueError, match='finite actions'):
            vec.step(actions)
        assert all(sim.data.time == 0 for sim in vec.sims)
    assert env.step(np.zeros(count))[0].shape == env.observation_space.shape
    assert vec.step(np.zeros((2, count)))[0].shape == (2, 2 * count + 7)


def test_vector_environment_requires_positive_count():
    with pytest.raises(ValueError, match='positive'):
        SoArmVecEnv(0)
