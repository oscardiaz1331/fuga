#!/usr/bin/env python3
"""Benchmark: lanza carreras sin GUI en bucle y acumula los resultados en un CSV.

Una carrera por (semilla, dificultad). Cada carrera es race.launch.py con
headless:=true exit_on_finish:=true results:=<csv>: el arbitro anade una fila
por robot y el launch se cierra solo. Las combinaciones que ya estan en el CSV
se saltan, asi que se puede cortar con Ctrl+C y seguir mas tarde.

Ejemplo (51 carreras de 3 robots):
  ros2 run fuga_bringup benchmark.py --seeds 17 --difficulties 10,5,0 \
      --out docs/benchmark/races.csv
  ros2 run fuga_bringup plot_benchmark.py docs/benchmark/races.csv
"""
import argparse
import csv
import os
import signal
import subprocess
import time

GZ_PATTERN = '(^|/)gz sim( |$)'  # El mismo que bringup.launch.py


def done_races(path):
    """(seed, difficulty, width, height) de las carreras que ya tienen filas."""
    if not os.path.exists(path):
        return set()
    with open(path, newline='') as f:
        return {(int(r['seed']), int(r['difficulty']), int(r['width']), int(r['height']))
                for r in csv.DictReader(f) if r['seed']}


def stop(proc):
    """Cierra el launch como Ctrl+C y, si no responde, lo mata con todo su grupo."""
    for sig, wait in ((signal.SIGINT, 30), (signal.SIGKILL, 10)):
        try:
            os.killpg(proc.pid, sig)
            proc.wait(wait)
            break
        except ProcessLookupError:
            break
        except subprocess.TimeoutExpired:
            continue
    # Gazebo a veces sobrevive a su launch; la siguiente carrera no arrancaria
    subprocess.run(['pkill', '-KILL', '-f', GZ_PATTERN])


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--seeds', type=int, default=17, help='semillas first_seed..first_seed+N-1')
    # seed 0 = una al azar en maze2world (cada robot tendria otro laberinto)
    parser.add_argument('--first-seed', type=int, default=1)
    parser.add_argument('--difficulties', default='10,5,0',
                        help='10 = laberinto perfecto; menos = bucles e islas')
    parser.add_argument('--size', type=int, default=6, help='celdas por lado')
    parser.add_argument('--agents', default='wall_follower,pledge,frontier_explorer')
    parser.add_argument('--timeout', type=float, default=300.0,
                        help='s de simulacion por robot')
    parser.add_argument('--rtf', default='1.0')
    parser.add_argument('--step', default='0.001',
                        help='paso de fisica (s); 0.005 va mas rapido')
    parser.add_argument('--out', default='races.csv')
    parser.add_argument('--logs', default='/tmp/fuga_benchmark',
                        help='carpeta con el log de cada carrera')
    args = parser.parse_args()

    out = os.path.abspath(args.out)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    os.makedirs(args.logs, exist_ok=True)
    agents = args.agents.split(',')
    done = done_races(out)
    todo = [(s, int(d)) for d in args.difficulties.split(',')
            for s in range(args.first_seed, args.first_seed + args.seeds)
            if (s, int(d), args.size, args.size) not in done]
    print('%d carreras pendientes -> %s' % (len(todo), out), flush=True)

    # Tiempo de reloj maximo: arranque + timeout simulado con margen. No depende de --rtf,
    # que solo es un maximo: con carga el real baja a ~0.3
    wall_limit = 180 + 4 * args.timeout
    for i, (seed, difficulty) in enumerate(todo, 1):
        cmd = ['ros2', 'launch', 'fuga_bringup', 'race.launch.py',
               'n:=%d' % len(agents), 'agent:=' + ','.join(agents),
               'seed:=%d' % seed, 'difficulty:=%d' % difficulty,
               'width:=%d' % args.size, 'height:=%d' % args.size,
               'timeout:=%g' % args.timeout, 'rtf:=' + args.rtf,
               'step:=' + args.step,
               'headless:=true', 'bag:=false', 'exit_on_finish:=true',
               'results:=' + out]
        log_path = os.path.join(args.logs, 'race_s%d_d%d.log' % (seed, difficulty))
        start = time.monotonic()
        with open(log_path, 'w') as log:
            # Grupo de procesos propio: stop() mata el launch y todos sus hijos
            proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT,
                                    start_new_session=True)
            try:
                proc.wait(wall_limit)
                status = 'rc=%d' % proc.returncode
            except subprocess.TimeoutExpired:
                status = 'COLGADA, matada (sin filas; se repite al reanudar)'
            finally:  # Tambien con Ctrl+C: no dejar Gazebo vivo
                stop(proc)
        print('[%d/%d] seed=%d difficulty=%d: %s en %.0f s (log %s)'
              % (i, len(todo), seed, difficulty, status,
                 time.monotonic() - start, log_path), flush=True)


if __name__ == '__main__':
    main()
