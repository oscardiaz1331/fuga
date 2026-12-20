"""Export the actor of a RecurrentPPO model to ONNX, plus a parity file for the C++ test.

  uv run python -m fuga_rl.export_onnx runs/ppo_lstm/model.zip
writes ../../src/fuga_agents/models/policy.onnx and policy_parity.txt.

The ONNX graph is one control step:
  inputs  obs (1, OBS_SIZE), h (1, 1, H), c (1, 1, H)
  outputs logits (1, N_ACTIONS), h_out (1, 1, H), c_out (1, 1, H)
policy_agent starts with h = c = 0, feeds h_out/c_out back in on the next step
and takes the action with the largest logit (what deterministic=True does).
With MLFLOW_TRACKING_URI set, the model also goes to the MLflow model registry as
policy_agent, logged in its training run.
"""
import argparse
import os

import mlflow
import mlflow.onnx
import numpy as np
import onnx
import onnxruntime as ort
import torch
from sb3_contrib import RecurrentPPO
from torch import nn

from fuga_rl.env import ACTIONS, NO_RANDOMIZATION, OBS_PARTS, FugaMazeEnv
from fuga_rl.maze import load_pool
from fuga_rl.train import EXPERIMENT, load_run, tracking

MODELS_DIR = os.path.normpath(os.path.join(
    os.path.dirname(__file__), '..', '..', '..', 'src', 'fuga_agents', 'models'))


class PolicyStep(nn.Module):
    """The actor half of RecurrentActorCriticPolicy, one step at a time.

    Same path as RecurrentActorCriticPolicy.get_distribution(): features
    extractor -> lstm_actor -> mlp_extractor.policy_net -> action_net. The
    critic is not needed to act, so it is left out.
    """

    def __init__(self, policy):
        super().__init__()
        self.features = policy.pi_features_extractor
        self.lstm = policy.lstm_actor
        self.mlp = policy.mlp_extractor.policy_net
        self.action_net = policy.action_net

    def forward(self, obs, h, c):
        features = self.features(obs)
        # nn.LSTM wants (sequence, batch, features): a sequence of one step
        out, (h, c) = self.lstm(features.unsqueeze(0), (h, c))
        return self.action_net(self.mlp(out.squeeze(0))), h, c


def rollout(step, mazes, n_steps, features=OBS_PARTS):
    """Poses, observations and logits of a real episode driven by the exported module.

    Pose: x, y from the start cell centre and the yaw, what policy_agent reads on /odom.
    """
    env = FugaMazeEnv(mazes, NO_RANDOMIZATION, features=features)
    obs, _ = env.reset(seed=0, options={'maze_index': 0})
    hidden = step.lstm.hidden_size
    h = c = torch.zeros(1, 1, hidden)
    poses, observations, logits_seq = [], [], []
    with torch.no_grad():
        for _ in range(n_steps):
            logits, h, c = step(torch.as_tensor(obs).unsqueeze(0), h, c)
            poses.append((env.x - env.maze.start[0], env.y - env.maze.start[1], env.yaw))
            observations.append(obs)
            logits_seq.append(logits[0].numpy())
            obs, _, terminated, truncated, _ = env.step(int(logits.argmax()))
            if terminated or truncated:
                break
    return np.array(poses), np.array(observations), np.array(logits_seq)


def onnx_logits(path, observations, hidden):
    """Run the ONNX model over the sequence with ONNX Runtime, carrying the state."""
    session = ort.InferenceSession(path, providers=['CPUExecutionProvider'])
    h = c = np.zeros((1, 1, hidden), np.float32)
    out = []
    for obs in observations:
        logits, h, c = session.run(None, {'obs': obs[None].astype(np.float32), 'h': h, 'c': c})
        out.append(logits[0])
    return np.array(out)


def export(model_path, onnx_path, parity_path, mazes, n_steps=200, features=OBS_PARTS):
    """features: the observation parts the model was trained with (its config.json)."""
    policy = RecurrentPPO.load(model_path, device='cpu').policy
    step = PolicyStep(policy).eval()
    hidden = step.lstm.hidden_size
    assert step.lstm.num_layers == 1, 'policy_agent assumes one LSTM layer'
    obs_size = policy.observation_space.shape[0]
    example = (torch.zeros(1, obs_size), torch.zeros(1, 1, hidden), torch.zeros(1, 1, hidden))
    torch.onnx.export(step, example, onnx_path, input_names=['obs', 'h', 'c'],
                      output_names=['logits', 'h_out', 'c_out'], dynamo=False)

    poses, observations, expected = rollout(step, mazes, n_steps, features)
    got = onnx_logits(onnx_path, observations, hidden)
    error = float(np.abs(got - expected).max())
    assert error < 1e-4, 'ONNX Runtime differs from PyTorch by %g' % error

    # Plain text so the C++ test needs no parser: a header, then pose, obs and logits per
    # step. The pose lets the C++ test rebuild the yaw and Tremaux part of each obs
    with open(parity_path, 'w') as f:
        f.write('# obs_size hidden n_actions steps, then per step: pose (x y yaw), obs,'
                ' expected logits\n')
        f.write('%d %d %d %d\n' % (obs_size, hidden, len(ACTIONS), len(observations)))
        for pose, obs, logits in zip(poses, observations, expected):
            f.write(' '.join('%.9g' % v for v in pose) + '\n')
            f.write(' '.join('%.9g' % v for v in obs) + '\n')
            f.write(' '.join('%.9g' % v for v in logits) + '\n')
    return error, len(observations)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('model')
    parser.add_argument('--out-dir', default=MODELS_DIR)
    parser.add_argument('--mazes', default='mazes/test')
    args = parser.parse_args()
    os.makedirs(args.out_dir, exist_ok=True)
    onnx_path = os.path.join(args.out_dir, 'policy.onnx')
    parity_path = os.path.join(args.out_dir, 'policy_parity.txt')
    _, wrap, config = load_run(args.model)
    if wrap or config['features'] != ['marks']:  # Change with policy_observation.hpp
        parser.error('policy_agent runs an LSTM with the v3 observation (--features marks)')
    error, steps = export(args.model, onnx_path, parity_path, load_pool(args.mazes),
                          features=config['features'])
    print('%s: PyTorch vs ONNX Runtime max error %.2g over %d steps' % (onnx_path, error, steps))
    print('Parity file:', parity_path)
    if tracking():  # A new run when the training was not in MLflow
        mlflow.set_experiment(EXPERIMENT)
        with mlflow.start_run(run_id=config.get('mlflow_run_id')):
            mlflow.onnx.log_model(onnx.load(onnx_path), name='policy',
                                  registered_model_name='policy_agent')
            mlflow.log_metric('onnx_parity_max_error', error)
            mlflow.log_artifact(parity_path)


if __name__ == '__main__':
    main()
