"""Does a policy use the CellGraph hint? The measurements of docs/09, section 2.4 (v5-v8).

  uv run python -m fuga_rl.graph_probe runs/attn_graph_r035_v7/ckpt_2500000_steps.zip
  uv run python -m fuga_rl.graph_probe <model> --hint zero      # or reverse: fake the hint
  uv run python -m fuga_rl.graph_probe --driver                 # obey it always, no network
Prints the success and, every time the robot leaves a cell, whether it went where the
hint said. Runs without the graph (v3, v4) are the control: they never see the hint. Only
prints: results.csv is for evaluate.py.
"""
import argparse
import collections
import math

import gymnasium as gym
import numpy as np
import torch

from fuga_rl.env import MAX_RANGE, N_RAYS, NO_RANDOMIZATION, SIDES, CellGraph, FugaMazeEnv
from fuga_rl.evaluate import run_episodes, summary
from fuga_rl.maze import load_pool
from fuga_rl.train import load_run, read_radius


class GraphProbe(gym.Wrapper):
    """Counts in counts whether the robot obeys the hint, and fakes what the policy sees.

    It keeps its own graph, so it also measures runs that do not have one. Keys: 'none',
    left a cell with no hint; 'new' and 'back', the hint led to a cell never visited or
    to a visited one; 'new_ok' and 'back_ok', the robot went there.
    """

    def __init__(self, env, counts, radius=CellGraph.READ_RADIUS, hint='real'):
        super().__init__(env)
        self.counts, self.radius, self.hint = counts, radius, hint

    def reset(self, **kwargs):
        obs, info = self.env.reset(**kwargs)
        self.graph = CellGraph(self.env.maze.cell, self.radius)
        self.side = None  # World side of the last hint
        return self._see(obs), info

    def step(self, action):
        obs, *rest = self.env.step(action)
        return self._see(obs), *rest

    def _see(self, obs):
        env, graph = self.env, self.graph
        old, visited = graph.cell, set(graph.visited)
        graph.update(env.x - env.maze.start[0], env.y - env.maze.start[1], env.yaw,
                     obs[:N_RAYS].astype(np.float64) * MAX_RANGE)
        step = (graph.cell[0] - old[0], graph.cell[1] - old[1])
        if step in SIDES:
            if self.side is None:
                self.counts['none'] += 1
            else:
                dx, dy = SIDES[self.side]
                kind = 'back' if (old[0] + dx, old[1] + dy) in visited else 'new'
                self.counts[kind] += 1
                self.counts[kind + '_ok'] += step == (dx, dy)
        self.side = (graph.frontier() or (None,))[0]
        if self.hint != 'real':  # The graph is the last part of the observation
            obs = obs.copy()
            obs[-4:] = 0 if self.hint == 'zero' else np.roll(obs[-4:], 2)  # Front <-> back
        return obs


def drive(mazes, radius=CellGraph.READ_RADIUS):
    """Final info of each maze for a driver that always obeys the hint: to the centre of
    the cell it points at, or of the current one without a hint. Exact pose, no noise."""
    env = FugaMazeEnv(mazes, NO_RANDOMIZATION, read_radius=radius)
    results = []
    for i, maze in enumerate(mazes):
        env.reset(seed=i, options={'maze_index': i})
        done = False
        while not done:
            found = env.graph.frontier()
            dx, dy = SIDES[found[0]] if found else (0, 0)
            x, y = env.x - maze.start[0], env.y - maze.start[1]
            target = math.atan2((env.graph.cell[1] + dy) * maze.cell - y,
                                (env.graph.cell[0] + dx) * maze.cell - x)
            error = math.remainder(target - env.yaw, 2 * math.pi)
            left = error > 0
            if abs(error) > 0.35:
                action = 3 if left else 4  # In place
            elif abs(error) > 0.08:
                action = 1 if left else 2  # Forward and turning
            else:
                action = 0
            _, _, terminated, truncated, info = env.step(action)
            done = terminated or truncated
        results.append(info)
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('model', nargs='?')
    parser.add_argument('--driver', action='store_true', help='obey the hint, no model')
    parser.add_argument('--mazes', default='mazes/val')
    parser.add_argument('--hint', choices=('real', 'zero', 'reverse'), default='real',
                        help='what the policy sees in place of the hint')
    parser.add_argument('--read-radius', type=float,
                        help="of the graph that measures; default: the run's own")
    parser.add_argument('--seed', type=int,
                        help="to sample the actions; default: the training seed, as evaluate.py")
    parser.add_argument('--threads', type=int, default=2, help='torch CPU threads')
    args = parser.parse_args()
    if args.driver == bool(args.model):
        parser.error('give a model or --driver')

    torch.set_num_threads(args.threads)
    mazes = load_pool(args.mazes)
    counts = collections.Counter()
    if args.driver:
        results = drive(mazes, args.read_radius or CellGraph.READ_RADIUS)
    else:
        model, wrap, config = load_run(args.model)
        if args.hint != 'real' and 'graph' not in config['features']:
            parser.error('this run has no graph hint to fake')
        if args.seed is not None:
            torch.manual_seed(args.seed)  # After load_run, which sets the training seed
        radius = args.read_radius or read_radius(config)

        def probed(env):
            env = GraphProbe(env, counts, radius, args.hint)
            return wrap(env) if wrap else env
        results = run_episodes(model, mazes, deterministic=False, wrap=probed,
                               features=config['features'], radius=read_radius(config))
    s = summary(results)
    print('Exito: %.0f %% de %d (%.1f s)' % (100 * s['success'], s['episodes'], s['time_s']))
    total = counts['none'] + counts['new'] + counts['back']
    if total:
        print('Salidas de celda sin indicacion: %.0f %% de %d' % (
            100 * counts['none'] / total, total))
    for kind, text in (('new', 'a celda nueva'), ('back', 'volver atras')):
        if counts[kind]:
            print('Indicacion %s: %d, obedecida el %.0f %%' % (
                text, counts[kind], 100 * counts[kind + '_ok'] / counts[kind]))


if __name__ == '__main__':
    main()
