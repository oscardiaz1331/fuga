"""Train the policy with RecurrentPPO (PPO + LSTM) on the train maze pool.

  uv run python -m fuga_rl.train --steps 3000000 --out runs/ppo_lstm
Writes runs/ppo_lstm/model.zip (and checkpoints every --save-every steps).
With --attention: PPO with the windowed attention of fuga_rl.attention instead (v4).
--features and --rewards pick the optional observation parts and reward terms (default:
all). The choice goes to runs/<out>/config.json, which evaluate.py reads, so every past
version can be evaluated or retrained mixed with new parts:
  v1: --features --rewards
  v2: --features --rewards stuck wall
  v3: --features marks --rewards stuck wall
  v4: --features marks --rewards stuck wall --attention
  v5: --features marks graph --rewards stuck wall
  v6: --features marks graph --rewards stuck wall --attention
  v7: --features marks graph --rewards stuck wall --attention --read-radius 0.35
  v8: --features marks graph --rewards stuck wall frontier --attention --read-radius 0.35
  v9: v4 and --mazes mazes/big_train            v10: v7 and --mazes mazes/big_train
  v11: --resume runs/attn/ckpt_3000000_steps.zip --mazes mazes/big_train  (v4, then 3M more)
With MLFLOW_TRACKING_URI set, the run also goes to that MLflow server: params, the
curves SB3 logs, and model.zip (see docs/09, section 2.3).
"""
import argparse
import json
import os
import sys

import mlflow
import numpy as np
import torch
from sb3_contrib import RecurrentPPO
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import CheckpointCallback
from stable_baselines3.common.logger import HumanOutputFormat, KVWriter, Logger
from stable_baselines3.common.monitor import Monitor
from stable_baselines3.common.vec_env import DummyVecEnv

from fuga_rl.attention import WindowAttention, windowed
from fuga_rl.env import GAMMA, OBS_PARTS, REWARD_PARTS, CellGraph, FugaMazeEnv
from fuga_rl.maze import load_pool

EXPERIMENT = 'fuga_rl'  # MLflow experiment of training runs and their evaluations


def tracking():
    """Whether to log to MLflow: only when a server is named."""
    return bool(os.environ.get('MLFLOW_TRACKING_URI'))


class MLflowOutputFormat(KVWriter):
    """SB3 logger output that sends each numeric value to the active MLflow run."""

    def write(self, key_values, key_excluded, step=0):
        mlflow.log_metrics({k: float(v) for k, v in key_values.items()
                            if isinstance(v, np.ScalarType) and not isinstance(v, str)
                            and 'mlflow' not in (key_excluded.get(k) or ())}, step=step)


def config_path(model_path):
    """config.json of the run a model or checkpoint belongs to: same folder."""
    return os.path.join(os.path.dirname(os.path.abspath(model_path)), 'config.json')


def load_run(model_path):
    """(model, wrap, config) of a model or checkpoint, as its run was trained."""
    with open(config_path(model_path)) as f:
        config = json.load(f)
    if config['attention']:
        return PPO.load(model_path, device='cpu'), windowed, config
    return RecurrentPPO.load(model_path, device='cpu'), None, config


def read_radius(config):
    """CellGraph READ_RADIUS of a run; runs older than the option used the default."""
    return config.get('read_radius', CellGraph.READ_RADIUS)


def make_env(mazes, config, wrap=None):
    # Monitor records each episode's return and length, and is_success for the
    # rollout/success_rate line of the log
    def make():
        env = FugaMazeEnv(mazes, features=config['features'], rewards=config['rewards'],
                          read_radius=read_radius(config))
        return Monitor(wrap(env) if wrap else env, info_keywords=('is_success',))
    return make


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--mazes', default='mazes/train')
    parser.add_argument('--steps', type=int, default=3_000_000)
    parser.add_argument('--envs', type=int, default=16)
    parser.add_argument('--out', default='runs/ppo_lstm')
    parser.add_argument('--save-every', type=int, default=500_000)
    parser.add_argument('--resume', help='model.zip to continue training from')
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--threads', type=int, default=2,
                        help='torch CPU threads: 2 suit the LSTM, the attention wants more')
    parser.add_argument('--attention', action='store_true',
                        help='v4: windowed attention (PPO) instead of the LSTM')
    parser.add_argument('--features', nargs='*', choices=OBS_PARTS, default=list(OBS_PARTS),
                        help='optional observation parts; none: rays and yaw only')
    parser.add_argument('--rewards', nargs='*', choices=REWARD_PARTS,
                        default=list(REWARD_PARTS),
                        help='optional reward terms; none: the v1 reward')
    parser.add_argument('--read-radius', type=float, default=CellGraph.READ_RADIUS,
                        help='m from a cell centre where the graph reads its sides')
    args = parser.parse_args()

    if args.resume:  # The run's own choice, whatever the flags say
        with open(config_path(args.resume)) as f:
            config = json.load(f)
    else:
        config = {'attention': args.attention, 'features': args.features,
                  'rewards': args.rewards, 'read_radius': args.read_radius}
    config['mazes'] = args.mazes
    os.makedirs(args.out, exist_ok=True)
    if tracking():
        mlflow.set_experiment(EXPERIMENT)
        mlflow.start_run(run_name=os.path.basename(os.path.normpath(args.out)))
        # A resumed run starts a new MLflow run: the old id is not a param
        mlflow.log_params({k: v for k, v in config.items() if k != 'mlflow_run_id'} |
                          {'steps': args.steps, 'envs': args.envs, 'seed': args.seed,
                           'mazes': args.mazes, 'resume': args.resume})
        # evaluate.py and export_onnx.py find the run here
        config['mlflow_run_id'] = mlflow.active_run().info.run_id
    with open(config_path(os.path.join(args.out, 'model.zip')), 'w') as f:
        json.dump(config, f, indent=2)

    torch.set_num_threads(args.threads)
    mazes = load_pool(args.mazes)
    # One process: stepping is cheap next to the LSTM update, and 16 subprocesses
    # with torch each would take ~3 GB of RAM
    wrap = windowed if config['attention'] else None
    env = DummyVecEnv([make_env(mazes, config, wrap) for _ in range(args.envs)])
    env.seed(args.seed)
    algo = PPO if config['attention'] else RecurrentPPO
    if args.resume:
        model = algo.load(args.resume, env=env)
    elif config['attention']:
        # Same settings as the LSTM below: only the network differs. Also one
        # transformer for the actor and another for the critic, as RecurrentPPO has
        # two LSTMs (shared_lstm=False): shared, the critic learnt nothing
        model = PPO('MlpPolicy', env, n_steps=64, batch_size=1024, n_epochs=4, gamma=GAMMA,
                    gae_lambda=0.95, ent_coef=0.01, learning_rate=3e-4,
                    policy_kwargs={'features_extractor_class': WindowAttention,
                                   'share_features_extractor': False,
                                   'net_arch': {'pi': [64], 'vf': [64]}},
                    seed=args.seed, verbose=1)
    else:
        model = RecurrentPPO(
            'MlpLstmPolicy', env,
            # Per env and rollout: 16 x 64 = 1024 steps per update. The LSTM is
            # trained on sequences of n_steps: 256 made each update ~10x slower
            n_steps=64,
            batch_size=1024,
            n_epochs=4,
            gamma=GAMMA,            # 10 Hz: 0.995 looks ~200 steps (20 s) ahead
            gae_lambda=0.95,
            ent_coef=0.01,          # Keeps exploring instead of fixing on one action
            learning_rate=3e-4,
            policy_kwargs={'lstm_hidden_size': 64, 'net_arch': {'pi': [64], 'vf': [64]}},
            seed=args.seed,
            verbose=1)
    if tracking():  # Console output kept; replaces what verbose=1 set up
        model.set_logger(Logger(None, [HumanOutputFormat(sys.stdout), MLflowOutputFormat()]))
    checkpoints = CheckpointCallback(max(args.save_every // args.envs, 1), args.out, 'ckpt')
    model.learn(args.steps, callback=checkpoints, reset_num_timesteps=not args.resume)
    model.save(os.path.join(args.out, 'model'))
    print('Saved', os.path.join(args.out, 'model.zip'))
    if tracking():
        mlflow.log_artifact(os.path.join(args.out, 'model.zip'))
        mlflow.log_artifact(config_path(os.path.join(args.out, 'model.zip')))
        mlflow.end_run()


if __name__ == '__main__':
    main()
