import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
from plot_benchmark import markdown_table, summarize  # noqa: E402


def row(algorithm, difficulty, result, time_s, path, shortest='5.0', coverage='0.5'):
    return {'algorithm': algorithm, 'difficulty': str(difficulty), 'result': result,
            'time_s': time_s, 'path_length_m': path, 'shortest_m': shortest,
            'coverage': coverage}


def test_success_and_means_only_over_exits():
    s = summarize([row('pledge', 10, 'exit', '10.0', '10.0'),
                   row('pledge', 10, 'exit', '20.0', '5.0'),
                   row('pledge', 10, 'timeout', '300.0', '90.0', coverage='1.0')])
    m = s[('pledge', 10)]
    assert m['races'] == 3
    assert abs(m['success'] - 2 / 3) < 1e-9
    assert m['time_s'] == 15.0          # El timeout no entra en la media
    assert m['path_length_m'] == 7.5
    assert m['detour'] == 1.5           # (10/5 + 5/5) / 2
    assert abs(m['coverage'] - 2 / 3) < 1e-9  # La cobertura cuenta todas


def test_groups_by_agent_and_difficulty():
    s = summarize([row('pledge', 10, 'exit', '1', '1'),
                   row('pledge', 5, 'exit', '1', '1'),
                   row('wall_follower', 10, 'exit', '1', '1')])
    assert set(s) == {('pledge', 10), ('pledge', 5), ('wall_follower', 10)}


def test_no_exits_gives_none_and_dashes():
    s = summarize([row('wall_follower', 0, 'timeout', '300', '80')])
    m = s[('wall_follower', 0)]
    assert m['success'] == 0 and m['time_s'] is None and m['detour'] is None
    assert '| wall_follower | 0 | 1 | 0 % | - | - | - |' in markdown_table(s)
