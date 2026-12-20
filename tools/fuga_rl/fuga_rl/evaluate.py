"""Success rate of a trained policy on mazes it has never seen (the test pool).

  uv run python -m fuga_rl.evaluate runs/ppo_lstm/model.zip
The network and observation come from the run's config.json (see train.py). Each
evaluation also adds a row to results.csv: the lab notebook to compare versions. With
MLFLOW_TRACKING_URI set, the row also goes to MLflow, nested under its training run.
"""
import argparse
import csv
import datetime
import os
import statistics

import mlflow
import numpy as np
import torch

from fuga_rl.env import NO_RANDOMIZATION, OBS_PARTS, CellGraph, FugaMazeEnv
from fuga_rl.maze import load_pool
from fuga_rl.train import EXPERIMENT, load_run, read_radius, tracking

RESULTS = ('date', 'run', 'checkpoint', 'network', 'features', 'rewards', 'mazes', 'actions',
           'randomized', 'episodes', 'success', 'time_s', 'detour', 'coverage')
METRICS = RESULTS[-5:]  # The rest of a row are MLflow params


def run_episodes(model, mazes, randomization=NO_RANDOMIZATION, seed=0, deterministic=True,
                 wrap=None, features=OBS_PARTS, radius=CellGraph.READ_RADIUS, batch=16):
    """One episode per maze; returns the final info of each, in maze order. wrap, features,
    radius: as trained.

    batch mazes run at once, one policy call for all of them: the call costs about the same
    for 1 or 16 observations. A slot that finishes takes the next maze, and episode_start
    resets its LSTM state (the window of the attention restarts on reset). Maze i always
    gets reset seed seed + i, so with argmax actions any batch gives the same results.
    """
    def make():
        env = FugaMazeEnv(mazes, randomization, features=features, read_radius=radius)
        return wrap(env) if wrap else env

    envs = [make() for _ in range(min(batch, len(mazes)))]
    queue = iter(range(len(mazes)))
    slot_maze = [None] * len(envs)  # Maze index run by each slot; None when idle
    obs = [None] * len(envs)

    def start(k):
        i = next(queue, None)
        slot_maze[k] = i
        if i is not None:
            obs[k], _ = envs[k].reset(seed=seed + i, options={'maze_index': i})
        return i is not None

    starting = np.array([start(k) for k in range(len(envs))])
    results = [None] * len(mazes)
    state = None
    while any(i is not None for i in slot_maze):
        # An idle slot repeats its last real observation: an all-zero window gives NaN
        # in the attention, as every step of it is masked as padding
        actions, state = model.predict(np.stack(obs), state=state, episode_start=starting,
                                       deterministic=deterministic)
        starting = np.zeros(len(envs), bool)
        for k, i in enumerate(slot_maze):
            if i is None:
                continue
            obs[k], _, terminated, truncated, info = envs[k].step(int(actions[k]))
            if terminated or truncated:
                maze = mazes[i]
                results[i] = dict(info, maze=maze.name,
                                  difficulty=int(maze.name.rsplit('_d', 1)[1]),
                                  algorithm=maze.algorithm)
                starting[k] = start(k)
    return results


def summary(results):
    exits = [r for r in results if r['is_success']]
    mean = (lambda xs: statistics.fmean(xs) if xs else float('nan'))
    return {'episodes': len(results), 'success': len(exits) / len(results),
            'time_s': mean([r['time'] for r in exits]),
            'detour': mean([r['path_length'] / r['shortest_path']
                            for r in exits if r['shortest_path']]),
            'coverage': mean([r['coverage'] for r in results])}


def log_evaluation(row, parent_run_id=None):
    """One MLflow run per results.csv row (a dict, values as numbers or as CSV text),
    nested under the training run when its id is known."""
    mlflow.set_experiment(EXPERIMENT)
    with mlflow.start_run(run_name='%s/%s' % (row['run'], row['checkpoint']),
                          parent_run_id=parent_run_id):
        mlflow.log_params({k: v for k, v in row.items() if k not in METRICS})
        mlflow.log_metrics({k: float(row[k]) for k in METRICS})


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('model')
    parser.add_argument('--mazes', default='mazes/test')
    parser.add_argument('--stochastic', action='store_true',
                        help='sample actions as in training instead of the argmax')
    parser.add_argument('--randomized', action='store_true',
                        help='with the training noise (rays, walls, slip)')
    parser.add_argument('--results', default='results.csv',
                        help='CSV the overall row is appended to; empty: none')
    parser.add_argument('--threads', type=int, default=2, help='torch CPU threads')
    parser.add_argument('--force', action='store_true',
                        help='evaluate again even if results.csv already has this row')
    args = parser.parse_args()

    # Each (model, pool, mode) is evaluated once: the pools are fixed (always
    # the same seeds), so a new run only needs its own rows to compare against the rest
    key = {'run': os.path.basename(os.path.dirname(os.path.abspath(args.model))),
           'checkpoint': os.path.splitext(os.path.basename(args.model))[0],
           'mazes': os.path.basename(os.path.normpath(args.mazes)),
           'actions': 'sampled' if args.stochastic else 'argmax',
           'randomized': str(args.randomized)}
    if args.results and os.path.exists(args.results) and not args.force:
        with open(args.results, newline='') as f:
            done = [r for r in csv.DictReader(f) if all(r[k] == v for k, v in key.items())]
        if done:
            print('Ya evaluado (--force para repetir):', dict(done[-1]))
            return

    torch.set_num_threads(args.threads)  # All cores by default: would starve a training

    model, wrap, config = load_run(args.model)
    radius = read_radius(config)
    mazes = load_pool(args.mazes)
    results = run_episodes(model, mazes, None if args.randomized else NO_RANDOMIZATION,
                           deterministic=not args.stochastic, wrap=wrap,
                           features=config['features'], radius=radius)
    # One table by difficulty and, in pools with several generators, one by generator
    for key, title in (('algorithm', 'Generador'), ('difficulty', 'Dificultad')):
        groups = sorted({r[key] for r in results}, reverse=key == 'difficulty')
        if key == 'algorithm' and len(groups) == 1:
            continue
        print('\n| %s | Laberintos | Exito | Tiempo (s) | Recorrido / optimo | Celdas |' % title)
        print('| --- | --- | --- | --- | --- | --- |')
        for g in groups + ['todas']:
            s = summary([r for r in results if g == 'todas' or r[key] == g])
            print('| %s | %d | %.0f %% | %.1f | %.2f | %.0f %% |' % (
                g, s['episodes'], 100 * s['success'], s['time_s'], s['detour'],
                100 * s['coverage']))
    row = dict(zip(RESULTS, [
        datetime.date.today().isoformat(),
        os.path.basename(os.path.dirname(os.path.abspath(args.model))),
        os.path.splitext(os.path.basename(args.model))[0],
        'attention' if config['attention'] else 'lstm',
        # graph@<radius> when the run changed the READ_RADIUS
        ' '.join(f + ('@%g' % radius if f == 'graph' and
                      radius != CellGraph.READ_RADIUS else '')
                 for f in config['features']), ' '.join(config['rewards']),
        os.path.basename(os.path.normpath(args.mazes)),
        'sampled' if args.stochastic else 'argmax', args.randomized, s['episodes'],
        round(s['success'], 3), round(s['time_s'], 1), round(s['detour'], 2),
        round(s['coverage'], 3)]))
    if args.results:
        new = not os.path.exists(args.results)
        with open(args.results, 'a', newline='') as f:
            writer = csv.writer(f)
            if new:
                writer.writerow(RESULTS)
            writer.writerow(row.values())
    if tracking():
        log_evaluation(row, config.get('mlflow_run_id'))


if __name__ == '__main__':
    main()
