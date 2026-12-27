import collections

import pytest
from fuga_rl.env import NO_RANDOMIZATION, FugaMazeEnv
from fuga_rl.graph_probe import GraphProbe, drive

from test_env import corridor_maze


def test_driver_obeys_the_hint_to_the_exit():
    assert [r['is_success'] for r in drive([corridor_maze()])] == [True]


@pytest.mark.parametrize('hint, seen', [('real', [1, 0, 0, 0]), ('zero', [0, 0, 0, 0]),
                                        ('reverse', [0, 0, 1, 0])])
def test_probe_fakes_the_hint_and_counts_obedience(hint, seen):
    counts = collections.Counter()
    env = GraphProbe(FugaMazeEnv([corridor_maze()], NO_RANDOMIZATION), counts, hint=hint)
    obs, _ = env.reset(seed=0)  # Looking east, down the open corridor
    assert list(obs[-4:]) == seen
    for _ in range(20):  # 0.6 m east: into the next cell, as the real hint says
        env.step(0)
    assert counts == {'new': 1, 'new_ok': 1}
