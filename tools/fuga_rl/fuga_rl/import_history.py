"""Load the runs trained before MLflow (runs/*/) and results.csv into the MLflow server.

  MLFLOW_TRACKING_URI=http://localhost:5000 uv run python -m fuga_rl.import_history
Each run gets its config.json as params and the curves SB3 printed to its train.log;
each results.csv row of the run becomes an evaluation nested under it. The new run id
goes to the run's config.json: evaluate.py then nests later evaluations by itself, and a
second import skips the run.
"""
import argparse
import csv
import glob
import json
import os
import time

import mlflow
from mlflow.entities import Metric

from fuga_rl.evaluate import log_evaluation
from fuga_rl.train import EXPERIMENT, tracking

BATCH = 1000  # Most metrics one log_batch request takes


def parse_sb3_log(text):
    """{step: {'section/key': value}} from the tables SB3 prints with verbose=1; the step
    is each table's time/total_timesteps. Other lines are ignored."""
    curves, table, section = {}, {}, ''
    for line in text.splitlines():
        if line.startswith('-'):  # A table border: the table before it is complete
            if 'time/total_timesteps' in table:
                curves[int(table['time/total_timesteps'])] = table
            table = {}
            continue
        cells = [c.strip() for c in line.strip().strip('|').split('|')]
        if not line.startswith('|') or len(cells) != 2:
            continue
        key, value = cells
        if not value:  # Section header: "| time/ |  |"
            section = key
            continue
        try:
            table[section + key] = float(value)
        except ValueError:
            pass
    return curves


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--runs', default='runs')
    parser.add_argument('--results', default='results.csv')
    args = parser.parse_args()
    if not tracking():
        parser.error('set MLFLOW_TRACKING_URI to the server to import into')

    with open(args.results) as f:
        rows = list(csv.DictReader(f))
    client = mlflow.MlflowClient()
    mlflow.set_experiment(EXPERIMENT)
    for path in sorted(glob.glob(os.path.join(args.runs, '*', 'config.json'))):
        folder = os.path.dirname(path)
        name = os.path.basename(folder)
        with open(path) as f:
            config = json.load(f)
        if 'mlflow_run_id' in config:
            print('Skipped', name, '(already in MLflow)')
            continue
        with mlflow.start_run(run_name=name, tags={'imported': 'true'}) as run:
            mlflow.log_params(config)
            log = os.path.join(folder, 'train.log')
            curves = {}
            if os.path.exists(log):
                with open(log) as f:
                    curves = parse_sb3_log(f.read())
            now = int(time.time() * 1000)
            metrics = [Metric(key, value, now, step)
                       for step, table in curves.items() for key, value in table.items()]
            for i in range(0, len(metrics), BATCH):
                client.log_batch(run.info.run_id, metrics=metrics[i:i + BATCH])
        evaluations = [row for row in rows if row['run'] == name]
        for row in evaluations:
            log_evaluation(row, run.info.run_id)
        config['mlflow_run_id'] = run.info.run_id
        with open(path, 'w') as f:
            json.dump(config, f, indent=2)
        print('Imported %s: %d log tables, %d evaluations' % (name, len(curves),
                                                              len(evaluations)))


if __name__ == '__main__':
    main()
