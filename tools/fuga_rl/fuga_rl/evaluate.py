"""Success rate of a trained policy on mazes it has never seen (the test pool).

  uv run python -m fuga_rl.evaluate runs/ppo_lstm/model.zip
"""
import argparse
import statistics

import numpy as np
from sb3_contrib import RecurrentPPO

from fuga_rl.env import NO_RANDOMIZATION, FugaMazeEnv
from fuga_rl.maze import load_pool


def run_episodes(model, mazes, randomization=NO_RANDOMIZATION, seed=0):
    """One deterministic episode per maze; returns the final info of each."""
    env = FugaMazeEnv(mazes, randomization)
    results = []
    for i, maze in enumerate(mazes):
        obs, _ = env.reset(seed=seed + i, options={'maze_index': i})
        state, start = None, np.ones((1,), bool)  # LSTM state starts at zero
        done = False
        while not done:
            action, state = model.predict(obs, state=state, episode_start=start,
                                          deterministic=True)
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
    parser.add_argument('--randomized', action='store_true',
                        help='with the training noise (rays, walls, slip)')
    args = parser.parse_args()

    model = RecurrentPPO.load(args.model, device='cpu')
    mazes = load_pool(args.mazes)
    results = run_episodes(model, mazes, None if args.randomized else NO_RANDOMIZATION)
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
