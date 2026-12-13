import math

import numpy as np
import pytest
from fuga_rl.env import (ACTIONS, MAX_RANGE, N_RAYS, NO_RANDOMIZATION, OBS_SIZE,
                         ROBOT_RADIUS, FugaMazeEnv, ray_angles)
from fuga_rl.maze import Maze

RES = 0.05


def corridor_maze():
    """1 x 3 cells along x, open only at the east end (x = 3)."""
    occ = np.zeros((20, 60), bool)
    occ[0, :] = occ[-1, :] = True   # South and north walls (outer: 1 px)
    occ[:, 0] = True                # West wall, closed
    return Maze(occupied=occ, resolution=RES, bounds=(0, 0, 3, 1), start=(0.5, 0.5),
                cell=1.0, width=3, height=1, shortest_path=2.5)


def make_env():
    env = FugaMazeEnv([corridor_maze()], NO_RANDOMIZATION)
    env.reset(seed=0)
    return env


def ray(env, angle):
    return env.scan()[int(round((angle + math.pi) / (2 * math.pi / N_RAYS))) % N_RAYS]


def test_observation_shape_and_range():
    env = make_env()
    obs = env._observation()
    assert obs.shape == (OBS_SIZE,) and obs.dtype == np.float32
    assert env.observation_space.contains(obs)
    assert ray_angles()[0] == -math.pi and np.isclose(ray_angles()[18], 0.0)


def test_rays_hit_walls_at_the_right_distance():
    env = make_env()  # At (0.5, 0.5) looking east (+x)
    # Wall pixels start at y = 0.95 (north) and end at x = 0.05 (west)
    assert ray(env, math.pi / 2) == pytest.approx(0.45, abs=0.03)
    assert ray(env, math.pi) == pytest.approx(0.45, abs=0.03)
    assert ray(env, 0.0) == MAX_RANGE  # Down the open corridor and out


def test_rays_turn_with_the_robot():
    env = make_env()
    env.yaw = math.pi / 2  # Now looking north: the open end is on the right (-90 deg)
    assert ray(env, -math.pi / 2) == MAX_RANGE
    assert ray(env, 0.0) == pytest.approx(0.45, abs=0.03)


def test_bumping_a_wall_does_not_move_and_is_penalized():
    env = make_env()
    env.yaw = math.pi  # Facing the closed west wall, 0.45 m away
    rewards = [env.step(0)[1] for _ in range(20)]
    # The body never enters the wall (west wall surface at x = 0.05), up to one pixel
    assert env.x - 0.05 > ROBOT_RADIUS - RES
    assert min(rewards) < -0.05


def test_driving_out_ends_with_success():
    env = make_env()
    total, info, steps = 0.0, {}, 0
    terminated = truncated = False
    while not (terminated or truncated):
        _, reward, terminated, truncated, info = env.step(0)  # Straight east
        total += reward
        steps += 1
    assert terminated and info['is_success']
    assert env.x > 3.2
    # 3 cells: 2 new ones after the start (+0.5 each), exit +10, minus the steps
    assert total == pytest.approx(11.0 - 0.01 * steps)
    assert info['coverage'] == 1.0
    assert info['path_length'] == pytest.approx(steps * ACTIONS[0][0] * 0.1, rel=1e-4)


def test_exit_pays_the_cells_left_unvisited():
    env = make_env()
    env.x = 2.9  # Teleported next to the door: cell 2 gets visited, cell 1 never
    _, reward, terminated, _, _ = env.step(0)
    for _ in range(10):
        if terminated:
            break
        _, reward, terminated, _, _ = env.step(0)
    assert terminated
    assert reward == pytest.approx(10.0 + 0.5 * 1 - 0.01)


def test_truncates_after_max_steps():
    env = make_env()
    for _ in range(env.max_steps - 1):
        assert not env.step(3)[3]  # Turning in place forever
    assert env.step(3)[3]


def test_yaw_observation_is_relative_to_the_start():
    env = make_env()
    for _ in range(10):  # 1.5 rad/s for 1 s
        obs = env.step(3)[0]
    assert obs[-2] == pytest.approx(math.sin(1.5), abs=1e-5)
    assert obs[-1] == pytest.approx(math.cos(1.5), abs=1e-5)


def test_randomization_keeps_the_observation_valid():
    env = FugaMazeEnv([corridor_maze()])
    obs, _ = env.reset(seed=3)
    for _ in range(50):
        obs = env.step(env.action_space.sample())[0]
        assert env.observation_space.contains(obs)
