import numpy as np
import pytest
from fuga_rl.driver import GraphDriver, WheelOdometry, drive
from fuga_rl.env import MAX_RANGE, N_RAYS, NO_RANDOMIZATION, FugaMazeEnv

from test_env import corridor_maze

NORTH = 27  # Ray index: -pi + 27 * 10 degrees


def run(driver, lost_ray=None):
    """Drives the corridor to the end; lost_ray reads MAX_RANGE in the first scan."""
    env = FugaMazeEnv([corridor_maze()], NO_RANDOMIZATION, features=(), rewards=())
    obs, _ = env.reset(seed=0)
    odometry, done = WheelOdometry(env.yaw), False
    while not done:
        rays = obs[:N_RAYS].astype(np.float64) * MAX_RANGE
        if lost_ray is not None and env.steps == 0:
            rays[lost_ray] = MAX_RANGE
        action = driver.act(odometry.pose, rays)
        obs, _, terminated, truncated, info = env.step(action)
        odometry.move(action)
        done = terminated or truncated
    return info['is_success']


def test_exits_with_noise_and_a_wrong_odometry():
    results = drive([corridor_maze()] * 5, None, odom_error=0.05)
    assert all(r['is_success'] for r in results)


def test_walls_correct_the_pose():
    env = FugaMazeEnv([corridor_maze()], NO_RANDOMIZATION, features=(), rewards=())
    env.reset(seed=0)
    driver = GraphDriver(1.0)
    for _ in range(20):  # Standing still, with an odometry that is off
        driver.act((0.1, -0.1, 0.1), env.scan())
    assert driver.pose == pytest.approx((0.0, 0.0, 0.0), abs=0.03)


def test_comes_back_from_a_false_opening():
    driver = GraphDriver(1.0)
    driver.graph.visited |= {(1, 0), (2, 0)}  # So the false one, north, is the nearest
    assert run(driver, lost_ray=NORTH)
    assert not driver.graph.open[(0, 0), 1]


def test_explores_again_when_nothing_is_left():
    driver = GraphDriver(1.0)
    driver.graph.visited |= {(1, 0), (2, 0), (3, 0)}  # The exit, marked by mistake
    assert run(driver)
    assert driver.restarts == 1


def test_keeps_its_target_on_a_border():
    driver = GraphDriver(1.0, snap=False)
    rays = np.full(N_RAYS, MAX_RANGE)
    driver.act((0.0, 0.0, 0.0), rays)
    target = driver.target
    for x in (0.49, 0.51, 0.49, 0.51):
        assert driver.act((x, 0.0, 0.0), rays) == 0 and driver.target == target
