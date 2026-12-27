#!/usr/bin/env python3
"""Resume el CSV de benchmark.py: tabla markdown y grafica por agente y dificultad.

  ros2 run fuga_bringup plot_benchmark.py docs/benchmark/races.csv
escribe docs/benchmark/races.md (tabla) y docs/benchmark/races.png (grafica).
"""
import csv
import os
import statistics
import sys


def summarize(rows):
    """{(algorithm, difficulty): metricas} a partir de las filas del CSV.

    success: fraccion de carreras con result == exit. time_s, path_length_m y
    detour (recorrido / camino mas corto) son medias solo de las que salieron;
    None si no salio ninguna. coverage es la media de todas.
    """
    groups = {}
    for r in rows:
        groups.setdefault((r['algorithm'], int(r['difficulty'])), []).append(r)
    summary = {}
    for key, rs in sorted(groups.items()):
        exits = [r for r in rs if r['result'] == 'exit']

        def mean(values):
            return statistics.fmean(values) if values else None

        summary[key] = {
            'races': len(rs),
            'success': len(exits) / len(rs),
            'time_s': mean([float(r['time_s']) for r in exits]),
            'path_length_m': mean([float(r['path_length_m']) for r in exits]),
            'detour': mean([float(r['path_length_m']) / float(r['shortest_m'])
                            for r in exits if r['shortest_m']]),
            'coverage': mean([float(r['coverage']) for r in rs if r['coverage']]),
        }
    return summary


def markdown_table(summary):
    def fmt(value, pattern):
        return '-' if value is None else pattern % value

    lines = ['| Agente | Dificultad | Carreras | Exito | Tiempo (s) | Recorrido (m) '
             '| Recorrido / optimo | Celdas recorridas |',
             '| --- | --- | --- | --- | --- | --- | --- | --- |']
    for (algorithm, difficulty), m in summary.items():
        lines.append('| %s | %d | %d | %.0f %% | %s | %s | %s | %s |' % (
            algorithm, difficulty, m['races'], 100 * m['success'],
            fmt(m['time_s'], '%.1f'), fmt(m['path_length_m'], '%.1f'),
            fmt(m['detour'], '%.2f'),
            fmt(m['coverage'] and 100 * m['coverage'], '%.0f %%')))
    return '\n'.join(lines) + '\n'


def plot(summary, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    algorithms = sorted({a for a, _ in summary})
    difficulties = sorted({d for _, d in summary}, reverse=True)
    metrics = [('success', 'Exito (%)', 100), ('time_s', 'Tiempo hasta salir (s)', 1),
               ('detour', 'Recorrido / optimo', 1),
               ('coverage', 'Celdas recorridas (%)', 100)]
    fig, axes = plt.subplots(1, len(metrics), figsize=(4 * len(metrics), 3.6))
    width = 0.8 / len(algorithms)
    for ax, (key, title, scale) in zip(axes, metrics):
        for i, algorithm in enumerate(algorithms):
            values = [summary.get((algorithm, d), {}).get(key) for d in difficulties]
            ax.bar([x + i * width for x in range(len(difficulties))],
                   [scale * v if v is not None else 0 for v in values],
                   width, label=algorithm)
        ax.set_title(title)
        ax.set_xticks([x + width * (len(algorithms) - 1) / 2
                       for x in range(len(difficulties))])
        ax.set_xticklabels(['dif. %d' % d for d in difficulties])
        ax.grid(axis='y', alpha=0.3)
    fig.tight_layout(rect=(0, 0.08, 1, 1))  # hueco abajo para la leyenda: no tapa barras
    fig.legend(*axes[0].get_legend_handles_labels(), loc='lower center',
               ncol=len(algorithms), fontsize=8)
    fig.savefig(path, dpi=110)


def main():
    if len(sys.argv) != 2:
        sys.exit('Uso: plot_benchmark.py <races.csv>')
    with open(sys.argv[1], newline='') as f:
        summary = summarize(list(csv.DictReader(f)))
    base = os.path.splitext(sys.argv[1])[0]
    table = markdown_table(summary)
    with open(base + '.md', 'w') as f:
        f.write(table)
    plot(summary, base + '.png')
    print(table + '\nGuardado %s.md y %s.png' % (base, base))


if __name__ == '__main__':
    main()
