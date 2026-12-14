"""Train the policy with RecurrentPPO (PPO + LSTM) on the train maze pool.

  uv run python -m fuga_rl.train --steps 3000000 --out runs/ppo_lstm
Writes runs/ppo_lstm/model.zip (and checkpoints every --save-every steps).
With --attention: PPO with the windowed attention of fuga_rl.attention instead (v4).
"""
import argparse
import os

import torch
from sb3_contrib import RecurrentPPO
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import CheckpointCallback
from stable_baselines3.common.monitor import Monitor
from stable_baselines3.common.vec_env import DummyVecEnv

from fuga_rl.attention import WindowAttention, windowed
from fuga_rl.env import FugaMazeEnv
from fuga_rl.maze import load_pool


def make_env(mazes, wrap=None):
    # Monitor records each episode's return and length, and is_success for the
    # rollout/success_rate line of the log
    def make():
        env = FugaMazeEnv(mazes)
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
    args = parser.parse_args()

    torch.set_num_threads(args.threads)
    mazes = load_pool(args.mazes)
    # One process: stepping is cheap next to the LSTM update, and 16 subprocesses
    # with torch each would take ~3 GB of RAM
    wrap = windowed if args.attention else None
    env = DummyVecEnv([make_env(mazes, wrap) for _ in range(args.envs)])
    env.seed(args.seed)
    algo = PPO if args.attention else RecurrentPPO
    if args.resume:
        model = algo.load(args.resume, env=env)
    elif args.attention:
        # Same settings as the LSTM below: only the network differs. Also one
        # transformer for the actor and another for the critic, as RecurrentPPO has
        # two LSTMs (shared_lstm=False): shared, the critic learnt nothing
        model = PPO('MlpPolicy', env, n_steps=64, batch_size=1024, n_epochs=4, gamma=0.995,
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
            gamma=0.995,            # 10 Hz: 0.995 looks ~200 steps (20 s) ahead
            gae_lambda=0.95,
            ent_coef=0.01,          # Keeps exploring instead of fixing on one action
            learning_rate=3e-4,
            policy_kwargs={'lstm_hidden_size': 64, 'net_arch': {'pi': [64], 'vf': [64]}},
            seed=args.seed,
            verbose=1)
    os.makedirs(args.out, exist_ok=True)
    checkpoints = CheckpointCallback(max(args.save_every // args.envs, 1), args.out, 'ckpt')
    model.learn(args.steps, callback=checkpoints, reset_num_timesteps=not args.resume)
    model.save(os.path.join(args.out, 'model'))
    print('Saved', os.path.join(args.out, 'model.zip'))


if __name__ == '__main__':
    main()
