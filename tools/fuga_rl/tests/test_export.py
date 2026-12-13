from fuga_rl.env import ACTIONS, OBS_SIZE, FugaMazeEnv
from fuga_rl.export_onnx import export
from sb3_contrib import RecurrentPPO

from test_env import corridor_maze


def test_export_matches_pytorch_and_writes_parity_file(tmp_path):
    mazes = [corridor_maze()]
    model = RecurrentPPO('MlpLstmPolicy', FugaMazeEnv(mazes), n_steps=8, batch_size=8,
                         policy_kwargs={'lstm_hidden_size': 16}, device='cpu')
    model.save(tmp_path / 'model')

    error, steps = export(str(tmp_path / 'model.zip'), str(tmp_path / 'policy.onnx'),
                          str(tmp_path / 'parity.txt'), mazes, n_steps=30)

    assert error < 1e-4
    lines = (tmp_path / 'parity.txt').read_text().splitlines()
    assert lines[1].split() == [str(OBS_SIZE), '16', str(len(ACTIONS)), str(steps)]
    assert len(lines) == 2 + 3 * steps            # pose, obs and logits per step
    assert len(lines[2].split()) == 3
    assert len(lines[3].split()) == OBS_SIZE and len(lines[4].split()) == len(ACTIONS)
