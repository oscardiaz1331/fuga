import math

import numpy as np
import pytest
from fuga_rl.env import (ACTIONS, FRONTIER_WEIGHT, GAMMA, MAX_RANGE, N_RAYS,
                         NO_RANDOMIZATION, OBS_SIZE, ROBOT_RADIUS, STUCK_PENALTY, CellGraph,
                         FugaMazeEnv, TremauxMarks, obs_size, ray_angles)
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
    # The v2 reward: the exact values below leave the frontier shaping out
    env = FugaMazeEnv([corridor_maze()], NO_RANDOMIZATION, rewards=('stuck', 'wall'))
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


def test_driving_into_a_wall_costs_more_than_turning_away():
    env = make_env()
    env.x, env.yaw = 0.21, math.pi  # Touching the west wall (surface x = 0.05), facing it
    wedged = env.step(0)[1]
    turning = env.step(3)[1]
    assert wedged < -STUCK_PENALTY < turning


def test_the_corridor_centre_costs_least():
    env = make_env()
    centre = env.step(3)[1]  # Turning in place at the centre: only the step cost
    env.y = 0.28             # 0.23 m from the south wall surface (y = 0.05)
    near = env.step(3)[1]
    env.y = 0.22
    nearer = env.step(3)[1]
    assert centre == pytest.approx(-0.01)
    assert nearer < near < centre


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
    assert obs[N_RAYS] == pytest.approx(math.sin(1.5), abs=1e-5)
    assert obs[N_RAYS + 1] == pytest.approx(math.cos(1.5), abs=1e-5)


def test_past_versions_are_options():
    # v1: rays and yaw, no stuck or wall penalty; v3: plus the marks
    v1 = FugaMazeEnv([corridor_maze()], NO_RANDOMIZATION, features=(), rewards=())
    v3 = FugaMazeEnv([corridor_maze()], NO_RANDOMIZATION, features=('marks',))
    assert v1.reset(seed=0)[0].shape == (N_RAYS + 2,) == (obs_size(()),)
    assert v3.reset(seed=0)[0].shape == (N_RAYS + 6,)
    for env in (v1, v3):
        env.yaw = math.pi  # Drive into the closed west wall until wedged
        rewards = [env.step(0)[1] for _ in range(20)]
    assert rewards[-1] < -STUCK_PENALTY  # v3 has the stuck penalty
    v1.yaw = math.pi
    assert -0.1 < v1.step(0)[1] < 0  # v1 only pays the step and the bump
    with pytest.raises(ValueError):
        FugaMazeEnv([corridor_maze()], features=('map',))


def test_randomization_keeps_the_observation_valid():
    env = FugaMazeEnv([corridor_maze()])
    obs, _ = env.reset(seed=3)
    for _ in range(50):
        obs = env.step(env.action_space.sample())[0]
        assert env.observation_space.contains(obs)


def test_tremaux_marks_both_sides_of_a_crossing():
    marks = TremauxMarks(1.0)
    marks.update(0.2, 0.0)        # Still the start cell: no mark
    assert marks.features(0.0) == [0, 0, 0, 0]
    marks.update(0.6, 0.0)        # Into the cell to the east
    assert marks.features(0.0) == [0, 0, 0.5, 0]          # Facing east: came from behind
    assert marks.features(math.pi) == [0.5, 0, 0, 0]      # Turned back: in front
    assert marks.features(math.pi / 2) == [0, 0.5, 0, 0]  # Facing north: on the left
    marks.update(0.4, 0.0)        # Back west: the start cell's east side, twice
    marks.update(1.2, 0.1)        # East again: 3 crossings saturate at 1
    marks.update(0.0, 0.0)
    assert marks.features(0.0) == [1, 0, 0, 0]


def test_tremaux_marks_ignore_jumps():
    marks = TremauxMarks(1.0)
    marks.update(1.0, 1.0)  # Diagonal: not a side of the cell
    assert marks.counts == {} and marks.cell == (1, 1)


def test_observation_carries_the_marks():
    env = make_env()  # Start cell (0, 0) of the corridor, looking east
    for _ in range(30):
        obs = env.step(0)[0]  # 0.9 m east: into the next cell
    assert list(obs[N_RAYS + 2:N_RAYS + 6]) == [0, 0, 0.5, 0]


def rays_open_towards(*angles):
    """Short rays (0.3 m: a wall) except the ones at these angles from the heading."""
    rays = np.full(N_RAYS, 0.3)
    for a in angles:
        rays[int(round((a + math.pi) / (2 * math.pi / N_RAYS))) % N_RAYS] = MAX_RANGE
    return rays


def test_graph_sees_the_open_sides_in_maze_axes():
    graph = CellGraph(1.0)
    graph.update(0.0, 0.0, math.pi / 2, rays_open_towards(-math.pi / 2))  # Facing north
    assert graph.open[(0, 0), 0] and not any(graph.open[(0, 0), s] for s in (1, 2, 3))
    assert graph.features(math.pi / 2) == [0, 0, 0, 1]  # Explore east: on the right
    assert graph.features(0.0) == [1, 0, 0, 0]          # Facing east: straight on


def test_graph_goes_back_to_the_nearest_unexplored_opening():
    graph = CellGraph(1.0)
    graph.read.add((0, 0))
    graph.visited |= {(1, 0), (2, 0)}
    graph.open.update({((0, 0), 0): True, ((1, 0), 0): True, ((2, 0), 1): True})
    assert graph.features(0.0) == [1, 0, 0, 0]  # Via (1, 0) to the north side of (2, 0)
    graph.open[(0, 0), 3] = True                # An opening right here wins
    assert graph.features(0.0) == [0, 0, 0, 1]
    graph.open.clear()                          # Nothing left to explore
    assert graph.features(0.0) == [0, 0, 0, 0]


def test_observation_points_down_the_open_corridor():
    env = make_env()  # 1 x 3 corridor open to the east, start at the west end
    obs = env._observation()
    assert list(obs[N_RAYS + 6:]) == [1, 0, 0, 0]


def test_graph_does_not_read_from_a_doorway():
    graph = CellGraph(1.0)
    graph.update(0.0, 0.45, 0.0, rays_open_towards(0.0))  # Cell (0, 0), at its north border
    assert graph.open == {} and graph.features(0.0) == [0, 0, 0, 0]  # Go in and look
    graph.update(0.0, 0.1, 0.0, rays_open_towards(0.0))   # Near the centre: read
    assert graph.features(0.0) == [1, 0, 0, 0]


def test_read_radius_is_an_option():
    rays = rays_open_towards(0.0)
    default, wide = CellGraph(1.0), CellGraph(1.0, read_radius=0.35)
    for graph in (default, wide):
        graph.update(0.3, 0.0, 0.0, rays)  # 0.3 m east of the centre
    assert default.open == {} and wide.open[(0, 0), 0]
    env = FugaMazeEnv([corridor_maze()], NO_RANDOMIZATION, read_radius=0.35)
    env.reset(seed=0)
    assert env.graph.read_radius == 0.35


def test_frontier_shaping_pays_driving_to_the_frontier_and_telescopes():
    def run(rewards, actions):
        env = FugaMazeEnv([corridor_maze()], NO_RANDOMIZATION, rewards=rewards)
        env.reset(seed=0)  # Start cell read, the frontier is the next cell east
        return [env.step(a)[1] for a in actions]
    east = [0] * 5  # Straight towards the open east end
    shaped, plain = run(('frontier',), east), run((), east)
    assert all(s > p for s, p in zip(shaped, plain))
    # Turning in place keeps the distance (1 m): only (1 - GAMMA) * |phi| per step, less
    # than the step cost, so standing still never pays
    spin = [3] * 20
    extra = sum(run(('frontier',), spin)) - sum(run((), spin))
    assert extra == pytest.approx(20 * (1 - GAMMA) * FRONTIER_WEIGHT * 1.0)
    assert (1 - GAMMA) * FRONTIER_WEIGHT < 0.01
