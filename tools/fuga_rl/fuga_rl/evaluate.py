"""Success rate of a trained policy on mazes it has never seen (the test pool).

  uv run python -m fuga_rl.evaluate runs/ppo_lstm/model.zip
"""
import argparse
import statistics

import numpy as np
from sb3_contrib import RecurrentPPO
from stable_baselines3 import PPO

from fuga_rl.attention import windowed
from fuga_rl.env import NO_RANDOMIZATION, FugaMazeEnv
from fuga_rl.maze import load_pool


def run_episodes(model, mazes, randomization=NO_RANDOMIZATION, seed=0, deterministic=True,
                 wrap=None):
    """One episode per maze; returns the final info of each. wrap: as in training."""
    env = FugaMazeEnv(mazes, randomization)
    env = wrap(env) if wrap else env
    results = []
    for i, maze in enumerate(mazes):
        obs, _ = env.reset(seed=seed + i, options={'maze_index': i})
        state, start = None, np.ones((1,), bool)  # LSTM state starts at zero
        done = False
        while not done:
            action, state = model.predict(obs, state=state, episode_start=start,
                                          deterministic=deterministic)
            start = np.zeros((1,), bool)
            obs, _, terminated, truncated, info = env.step(int(action))
            done = terminated or truncated
        results.append(dict(info, maze=maze.name,
                            difficulty=int(maze.name.rsplit('_d', 1)[1])))
    return results


def summary(results):
    exits = [r for r in results if r['is_success']]
    mean = (lambda xs: statistics.fmean(xs) if xs else float('nan'))
    return {'episodes': len(results), 'success': len(exits) / len(results),
            'time_s': mean([r['time'] for r in exits]),
            'detour': mean([r['path_length'] / r['shortest_path']
                            for r in exits if r['shortest_path']]),
            'coverage': mean([r['coverage'] for r in results])}


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('model')
    parser.add_argument('--mazes', default='mazes/test')
    parser.add_argument('--attention', action='store_true', help='v4 model (train --attention)')
    parser.add_argument('--stochastic', action='store_true',
                        help='sample actions as in training instead of the argmax')
    parser.add_argument('--randomized', action='store_true',
                        help='with the training noise (rays, walls, slip)')
    args = parser.parse_args()

    if args.attention:
        model, wrap = PPO.load(args.model, device='cpu'), windowed
    else:
        model, wrap = RecurrentPPO.load(args.model, device='cpu'), None
    mazes = load_pool(args.mazes)
    results = run_episodes(model, mazes, None if args.randomized else NO_RANDOMIZATION,
                           deterministic=not args.stochastic, wrap=wrap)
    print('| Dificultad | Laberintos | Exito | Tiempo (s) | Recorrido / optimo | Celdas |')
    print('| --- | --- | --- | --- | --- | --- |')
    groups = sorted({r['difficulty'] for r in results}, reverse=True) + ['todas']
    for d in groups:
        s = summary([r for r in results if d == 'todas' or r['difficulty'] == d])
        print('| %s | %d | %.0f %% | %.1f | %.2f | %.0f %% |' % (
            d, s['episodes'], 100 * s['success'], s['time_s'], s['detour'],
            100 * s['coverage']))


if __name__ == '__main__':
    main()
