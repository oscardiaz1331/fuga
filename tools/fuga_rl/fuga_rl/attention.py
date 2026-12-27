"""Windowed attention policy (v4), to compare against the LSTM (v3).

  uv run python -m fuga_rl.train --features marks --rewards stuck wall --attention --out runs/attn
  uv run python -m fuga_rl.evaluate runs/attn/model.zip --mazes mazes/val

Trained by train.py with SB3's PPO and the same settings as RecurrentPPO: only the
network differs. It has no hidden state: it sees the last WINDOW observations at once
(FrameStackObservation), and the long memory is in the observation (the Tremaux marks).
"""
import torch
from gymnasium.wrappers import FrameStackObservation
from stable_baselines3.common.torch_layers import BaseFeaturesExtractor
from torch import nn

WINDOW = 32  # Observations seen at once: 3.2 s at 10 Hz


def windowed(env):
    """The last WINDOW observations, newest last, zeros before the episode start."""
    return FrameStackObservation(env, WINDOW, padding_type='zero')


class WindowAttention(BaseFeaturesExtractor):
    """(B, WINDOW, OBS_SIZE) -> transformer encoder -> features of the newest step."""

    def __init__(self, observation_space, d_model=64, heads=4, layers=2):
        super().__init__(observation_space, d_model)
        window, obs_size = observation_space.shape
        self.embed = nn.Linear(obs_size, d_model)
        self.position = nn.Parameter(torch.zeros(window, d_model))  # Learnt: "how long ago"
        layer = nn.TransformerEncoderLayer(d_model, heads, 2 * d_model, dropout=0.0,
                                           batch_first=True, norm_first=True)
        self.encoder = nn.TransformerEncoder(layer, layers, enable_nested_tensor=False)

    def forward(self, windows):
        # Padding = the zero frames before the episode start. A real observation is never
        # all zero: its sin and cos of the yaw cannot both be 0
        padding = (windows == 0).all(dim=-1)
        x = self.encoder(self.embed(windows) + self.position, src_key_padding_mask=padding)
        return x[:, -1]  # The current step, having attended to the window
