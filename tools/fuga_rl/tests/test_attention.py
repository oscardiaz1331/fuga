import dataclasses

import numpy as np
import torch
from fuga_rl.attention import WINDOW, WindowAttention, windowed
from fuga_rl.env import NO_RANDOMIZATION, OBS_SIZE, FugaMazeEnv
from fuga_rl.evaluate import run_episodes
from sb3_contrib import RecurrentPPO
from stable_baselines3 import PPO

from test_env import corridor_maze


def test_window_pads_with_zero_frames_that_the_mask_finds():
    env = windowed(FugaMazeEnv([corridor_maze()], NO_RANDOMIZATION))
    obs, _ = env.reset(seed=0)
    obs, *_ = env.step(0)
    assert obs.shape == (WINDOW, OBS_SIZE)
    padding = (torch.as_tensor(obs) == 0).all(dim=-1)
    assert padding.sum() == WINDOW - 2 and not padding[-2:].any()


def test_padding_frames_do_not_change_the_features():
    torch.manual_seed(0)
    env = windowed(FugaMazeEnv([corridor_maze()], NO_RANDOMIZATION))
    extractor = WindowAttention(env.observation_space).eval()
    window = torch.zeros(1, WINDOW, OBS_SIZE)
    window[0, -2:] = torch.rand(2, OBS_SIZE)
    with torch.no_grad():
        before = extractor(window)
        extractor.position.data[:-2] += 5.0  # Only the padded slots' positions change
        after = extractor(window)
    assert torch.allclose(before, after, atol=1e-6)


def test_train_and_evaluate_like_the_lstm():
    mazes = [dataclasses.replace(corridor_maze(), name='corridor_d10')]  # run_episodes reads _d
    model = PPO('MlpPolicy', windowed(FugaMazeEnv(mazes)), n_steps=32, batch_size=32,
                policy_kwargs={'features_extractor_class': WindowAttention}, device='cpu')
    model.learn(64)
    results = run_episodes(model, mazes, wrap=windowed)  # What evaluate.py runs
    assert len(results) == 1 and isinstance(results[0]['is_success'], (bool, np.bool_))


def test_batched_evaluation_matches_one_at_a_time():
    mazes = [dataclasses.replace(corridor_maze(), name='corridor%d_d10' % i) for i in range(5)]
    for wrap, model in ((windowed, PPO('MlpPolicy', windowed(FugaMazeEnv(mazes)), seed=0,
                                       policy_kwargs={'features_extractor_class':
                                                      WindowAttention}, device='cpu')),
                        (None, RecurrentPPO('MlpLstmPolicy', FugaMazeEnv(mazes), seed=0,
                                            policy_kwargs={'lstm_hidden_size': 16},
                                            device='cpu'))):
        one = run_episodes(model, mazes, wrap=wrap, batch=1)
        many = run_episodes(model, mazes, wrap=wrap, batch=3)  # Slots get reused
        keys = ('maze', 'is_success', 'time', 'path_length')
        assert [[r[k] for k in keys] for r in one] == [[r[k] for k in keys] for r in many]
