"""Hand-written agent: explores with CellGraph, always to the nearest frontier. No network.

  uv run python -m fuga_rl.driver --mazes mazes/hard
  uv run python -m fuga_rl.driver --mazes mazes/hard --randomized --odom-error 0.05
  uv run python -m fuga_rl.driver --mazes mazes/hard --randomized --odom-error 0.05 --no-snap
  uv run python -m fuga_rl.driver --parity ../../src/fuga_agents/test/driver_parity.txt
Ported to C++ (fuga_agents, graph_driver and graph_explorer): change both sides together,
and write the parity file again. It gets only what a robot has in Gazebo: the rays and a wheel odometry, which drifts and
keeps counting while the robot pushes a wall. Prints only, as graph_probe.py.
"""
import argparse
import math

import numpy as np

from fuga_rl.env import (ACTIONS, DT, MAX_RANGE, N_RAYS, NO_RANDOMIZATION, SIDES, CellGraph,
                         FugaMazeEnv, cell_of, ray_angles)
from fuga_rl.evaluate import summary
from fuga_rl.maze import load_pool

WALL = 0.1  # m, wall thickness of maze_gen (export.hpp)


class WheelOdometry:
    """/odom of DiffDrive: adds up the commanded motion, whatever the robot really did."""

    def __init__(self, yaw, scale_v=1.0, scale_w=1.0):
        self.pose = (0.0, 0.0, yaw)
        self.scale_v, self.scale_w = scale_v, scale_w  # Calibration error of the wheels

    def move(self, action):
        v, w = (float(value) for value in ACTIONS[action])
        x, y, yaw = self.pose
        for _ in range(2):  # As env.step
            yaw += self.scale_w * w * DT / 2
            x += self.scale_v * v * math.cos(yaw) * DT / 2
            y += self.scale_v * v * math.sin(yaw) * DT / 2
        self.pose = (x, y, yaw)


class GraphDriver:
    """act(odom, rays) -> action. odom: (x, y, yaw) from the start cell centre, in the maze
    axes. snap: correct its drift with the walls.

    It decides only at the centre of a cell and keeps that target until it gets there: on
    a border, a 1 cm correction of the pose changes the cell, and choosing again at every
    step it turned left and right for ever.
    """

    ARRIVED = 0.1       # m from the target centre
    SNAP_GATE = 0.2     # m: a hit farther than this from every wall line is not used
    SNAP_DAMPING = 5.0  # As this many rays saying "the odometry is right"

    def __init__(self, cell_size, snap=True):
        self.graph = CellGraph(cell_size)
        self.snap = snap
        self.odom = self.pose = None
        self.target = (0, 0)  # Cell it drives to
        self.side = None      # Side of graph.cell that leads to it; None: to its centre
        self.restarts = 0     # Times it ran out of frontiers and explored again
        self.wall = WALL / 2  # m from a wall line to its face, estimated with the pose
        self._angles = ray_angles()

    def act(self, odom, rays):
        self._move(odom)
        if self.snap:
            self._snap(rays)
        x, y, yaw = self.pose
        graph, size = self.graph, self.graph.cell_size
        if math.hypot(self.target[0] * size - x, self.target[1] * size - y) < self.ARRIVED:
            graph.update(x, y, yaw, rays)
            self._choose()
        error = self._heading_error()
        if self.side is not None and abs(error) < 0.35 and \
                cell_of(x, y, size) == graph.cell and \
                graph.read_side(self.side, x, y, yaw, rays) and \
                not graph.open[graph.cell, self.side]:
            self.target, self.side = graph.cell, None  # A false opening (a lost ray): back
            error = self._heading_error()
        if abs(error) > 0.35:
            return 3 if error > 0 else 4  # In place
        if abs(error) > 0.08:
            return 1 if error > 0 else 2  # Forward and turning
        return 0

    def _choose(self):
        graph = self.graph
        found = graph.frontier()
        if found is None:
            # All explored and still inside: something was read wrong. Explore again
            graph.visited, graph.open = {graph.cell}, {
                key: is_open for key, is_open in graph.open.items() if key[0] == graph.cell}
            graph.read = {graph.cell}
            self.restarts += 1
            found = graph.frontier()
        self.side = found[0] if found else None
        dx, dy = SIDES[self.side] if found else (0, 0)
        self.target = (graph.cell[0] + dx, graph.cell[1] + dy)

    def _heading_error(self):
        x, y, yaw = self.pose
        size = self.graph.cell_size
        return math.remainder(math.atan2(self.target[1] * size - y,
                                         self.target[0] * size - x) - yaw, 2 * math.pi)

    def _move(self, odom):
        """Apply to the corrected pose the motion since the last odometry."""
        if self.odom is None:
            self.pose = odom
        else:
            turn = self.pose[2] - self.odom[2]  # Between the odometry axes and ours
            dx, dy = odom[0] - self.odom[0], odom[1] - self.odom[1]
            self.pose = (self.pose[0] + dx * math.cos(turn) - dy * math.sin(turn),
                         self.pose[1] + dx * math.sin(turn) + dy * math.cos(turn),
                         odom[2] + turn)
        self.odom = odom

    def _snap(self, rays):
        """One least squares step that brings the ray hits onto the wall lines of the grid.
        It only fixes the position within a cell, so the error must stay below half a one."""
        hit = rays < MAX_RANGE - 0.05
        angles = self.pose[2] + self._angles[hit]
        ray = np.stack([rays[hit] * np.cos(angles), rays[hit] * np.sin(angles)])
        point = ray + np.array(self.pose[:2])[:, None]
        size, towards = self.graph.cell_size, np.sign(ray)
        # The face of the nearest wall line that looks at the robot, along x and along y
        error = (np.round(point / size - 0.5) + 0.5) * size - towards * self.wall - point
        axis = np.abs(error).argmin(axis=0)  # Wall across x or across y: the closer one
        k = np.arange(len(axis))
        e = error[axis, k]
        rows = np.stack([axis == 0, axis == 1, np.where(axis == 0, -ray[1], ray[0]),
                         towards[axis, k]], axis=1)  # x, y, yaw, wall
        near = np.abs(e) < self.SNAP_GATE
        a, e = rows[near].astype(float), e[near]
        *fix, wall = np.linalg.solve(a.T @ a + self.SNAP_DAMPING * np.eye(4), a.T @ e)
        self.pose = tuple(float(p + f) for p, f in zip(self.pose, fix))
        self.wall = float(np.clip(self.wall + wall, WALL / 2, 2 * WALL))


def drive(mazes, randomization=NO_RANDOMIZATION, odom_error=0.0, snap=True, limit=1,
          trace=None):
    """Final info of each maze for GraphDriver. odom_error: each episode draws the scale
    errors of the odometry up to it. limit: times the step limit of the environment.
    trace: list that gets (odom, rays, corrected pose, action) of every step."""
    env = FugaMazeEnv(mazes, randomization, features=(), rewards=())
    results = []
    for i, maze in enumerate(mazes):
        obs, _ = env.reset(seed=i, options={'maze_index': i})
        env.max_steps *= limit
        scales = 1 + np.random.default_rng(i).uniform(-odom_error, odom_error, 2)
        odometry = WheelOdometry(env.yaw, *scales)  # The start yaw is known, as the spawn's
        driver = GraphDriver(maze.cell, snap)
        done = False
        while not done:
            rays = obs[:N_RAYS].astype(np.float64) * MAX_RANGE
            action = driver.act(odometry.pose, rays)
            if trace is not None:
                trace.append((odometry.pose, rays, driver.pose, action))
            obs, _, terminated, truncated, info = env.step(action)
            odometry.move(action)
            done = terminated or truncated
        results.append(dict(info, restarts=driver.restarts))
    return results


def write_parity(path, maze):
    """One noisy episode step by step, for test_graph_driver.cpp."""
    trace = []
    drive([maze], None, odom_error=0.05, trace=trace)
    with open(path, 'w') as f:
        f.write('# steps, then per step: odometry (x y yaw), rays (m), corrected pose, action\n')
        f.write('%d\n' % len(trace))
        for odom, rays, pose, action in trace:
            f.write(' '.join(['%.17g' % v for v in odom] + ['%.9g' % v for v in rays] +
                             ['%.9g' % v for v in pose] + ['%d' % action]) + '\n')


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--mazes', default='mazes/val')
    parser.add_argument('--randomized', action='store_true',
                        help='with the training noise (rays, walls, slip, start)')
    parser.add_argument('--odom-error', type=float, default=0.0,
                        help='largest scale error of the odometry: 0.05 is 5 %%')
    parser.add_argument('--no-snap', action='store_true',
                        help='trust the odometry, without correcting it with the walls')
    parser.add_argument('--limit', type=int, default=1, help='times the normal time limit')
    parser.add_argument('--parity', help='only write the file of the C++ test here')
    args = parser.parse_args()
    mazes = load_pool(args.mazes)
    if args.parity:
        write_parity(args.parity, mazes[0])
        return
    results = drive(mazes, None if args.randomized else NO_RANDOMIZATION, args.odom_error,
                    not args.no_snap, args.limit)
    s = summary(results)
    exits = sum(r['is_success'] for r in results)
    print('Salen %d de %d (%.1f s, recorrido / optimo %.2f)' % (
        exits, len(results), s['time_s'], s['detour']))
    print('Con exploracion repetida: %d' % sum(r['restarts'] > 0 for r in results))
    for maze, r in zip(mazes, results):
        if not r['is_success']:
            print('  falla', maze.name)


if __name__ == '__main__':
    main()
