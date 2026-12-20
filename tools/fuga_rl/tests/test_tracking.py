import mlflow
from fuga_rl.import_history import parse_sb3_log
from fuga_rl.train import MLflowOutputFormat

# Start of a real train.log: two tables, the second with a train/ section
LOG = """Using cpu device
-----------------------------
| time/              |      |
|    fps             | 1593 |
|    iterations      | 1    |
|    time_elapsed    | 0    |
|    total_timesteps | 1024 |
-----------------------------
-----------------------------------------
| time/                   |             |
|    fps                  | 409         |
|    iterations           | 2           |
|    time_elapsed         | 5           |
|    total_timesteps      | 2048        |
| train/                  |             |
|    approx_kl            | 0.000445523 |
|    entropy_loss         | -1.61       |
-----------------------------------------
Saved runs/x/model.zip
"""


def test_parse_sb3_log_reads_each_table_at_its_step():
    curves = parse_sb3_log(LOG)
    assert sorted(curves) == [1024, 2048]
    assert curves[1024]['time/fps'] == 1593
    assert curves[2048]['train/entropy_loss'] == -1.61
    assert 'train/approx_kl' not in curves[1024]


def test_mlflow_output_logs_numbers_not_excluded(tmp_path, monkeypatch):
    monkeypatch.setenv('MLFLOW_TRACKING_URI', 'sqlite:///%s' % (tmp_path / 'mlflow.db'))
    with mlflow.start_run() as run:
        MLflowOutputFormat().write(
            {'rollout/ep_rew_mean': 1.5, 'time/fps': 400, 'note': 'text', 'hidden': 2.0},
            {'rollout/ep_rew_mean': None, 'time/fps': None, 'note': None,
             'hidden': ('mlflow',)}, step=7)
    client = mlflow.MlflowClient()
    assert client.get_run(run.info.run_id).data.metrics == {'rollout/ep_rew_mean': 1.5,
                                                            'time/fps': 400.0}
    assert client.get_metric_history(run.info.run_id, 'time/fps')[0].step == 7
