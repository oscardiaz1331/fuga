"""Load the mazes written by maze2world (maze.pgm + meta.yaml) and generate pools of them."""
import os
import subprocess
from dataclasses import dataclass

import numpy as np
import yaml


@dataclass
class Maze:
    """One maze as the simulator needs it.

    occupied[row, col] is True for wall pixels. Row 0 is y = 0 (the PGM is
    flipped on load: in the file row 0 is the top, y max), so pixel (row, col)
    covers x in [col * resolution, (col + 1) * resolution) and the same for y.
    """

    occupied: np.ndarray
    resolution: float           # m per pixel
    bounds: tuple               # (x_min, y_min, x_max, y_max) of the outer wall axes
    start: tuple                # (x, y) robot spawn, centre of a cell
    cell: float                 # cell size (m)
    width: int                  # cells
    height: int
    shortest_path: float        # m, from start to the closest exit door
    name: str = ''


def read_pgm(path):
    """Binary P5 PGM as a uint8 array (row 0 = top of the image)."""
    with open(path, 'rb') as f:
        data = f.read()
    # "P5 <w> <h> <maxval>" and one whitespace byte, then the pixels (no comments)
    magic, w, h, maxval = data.split(maxsplit=4)[:4]
    if magic != b'P5' or int(maxval) > 255:
        raise ValueError('%s: only 8-bit P5 PGM is supported' % path)
    width, height = int(w), int(h)
    # The pixels are the last w*h bytes: split() could eat a first pixel that looks like whitespace
    pixels = data[len(data) - width * height:]
    return np.frombuffer(pixels, np.uint8).reshape(height, width)


def load_maze(folder, resolution=0.05):
    with open(os.path.join(folder, 'meta.yaml')) as f:
        meta = yaml.safe_load(f)
    image = read_pgm(os.path.join(folder, 'maze.pgm'))
    return Maze(
        occupied=np.flipud(image < 128).copy(),
        resolution=resolution,
        bounds=tuple(float(v) for v in meta['bounds']),
        start=tuple(float(v) for v in meta['start']),
        cell=float(meta.get('cell', 1.0)),
        width=int(meta['width']),
        height=int(meta['height']),
        shortest_path=float(meta['shortest_path'] or 0.0),
        name=os.path.basename(os.path.normpath(folder)),
    )


def load_pool(folder):
    """All the mazes in the subfolders of folder, sorted by name."""
    names = sorted(d for d in os.listdir(folder)
                   if os.path.exists(os.path.join(folder, d, 'meta.yaml')))
    return [load_maze(os.path.join(folder, d)) for d in names]


def find_maze2world():
    """maze2world from the sourced ROS workspace (source install/setup.bash first)."""
    for prefix in os.environ.get('AMENT_PREFIX_PATH', '').split(os.pathsep):
        path = os.path.join(prefix, 'lib', 'maze_export', 'maze2world')
        if os.path.exists(path):
            return path
    raise RuntimeError('maze2world not found: source install/setup.bash of the workspace')


def generate_pool(folder, seeds, sizes=(3, 4, 5, 6, 7), difficulties=(10, 7, 5, 3, 0)):
    """Write one maze per seed in folder/<name>; size, difficulty and start come from the seed.

    The same seed always gives the same maze, so train and test pools are
    disjoint as long as their seeds are.
    """
    binary = find_maze2world()
    for seed in seeds:
        rng = np.random.default_rng(seed)
        width, height = (int(v) for v in rng.choice(sizes, 2))
        difficulty = int(rng.choice(difficulties))
        start_x, start_y = int(rng.integers(width)), int(rng.integers(height))
        out = os.path.join(folder, 's%05d_%dx%d_d%d' % (seed, width, height, difficulty))
        if os.path.exists(os.path.join(out, 'meta.yaml')):
            continue
        subprocess.run(
            [binary, '--ros-args', '--log-level', 'warn',
             '-p', 'width:=%d' % width, '-p', 'height:=%d' % height,
             '-p', 'seed:=%d' % seed, '-p', 'difficulty:=%d' % difficulty,
             '-p', 'start_x:=%d' % start_x, '-p', 'start_y:=%d' % start_y,
             '-p', 'folder:=' + out, '-p', "sdf_file:=''", '-p', "map_yaml_file:=''",
             '-p', "exit_tag_texture:=''"],
            check=True)


def main():
    import argparse
    parser = argparse.ArgumentParser(description='Generate the train, validation and test pools')
    parser.add_argument('--out', default='mazes')
    parser.add_argument('--train', type=int, default=400, help='train seeds 1000..')
    parser.add_argument('--val', type=int, default=100,
                        help='validation seeds 2000.. (pick a checkpoint without peeking at test)')
    parser.add_argument('--test', type=int, default=100, help='test seeds 1..')
    args = parser.parse_args()
    pools = {'train': range(1000, 1000 + args.train), 'val': range(2000, 2000 + args.val),
             'test': range(1, 1 + args.test)}
    for name, seeds in pools.items():
        folder = os.path.join(args.out, name)
        generate_pool(folder, seeds)  # Skips the mazes already there: resumes and grows
        print('%s: %d mazes in %s' % (name, len(os.listdir(folder)), folder))


if __name__ == '__main__':
    main()
