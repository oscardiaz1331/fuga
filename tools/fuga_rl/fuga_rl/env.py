"""Gymnasium environment: a differential robot with a 2D lidar inside one of my mazes.

Fast stand-in for Gazebo (thousands of steps per second) so PPO can train. It
keeps only what the policy sees and does: lidar distances, the yaw from the
odometry and a velocity command every DT seconds.
"""
import math
from dataclasses import dataclass

import gymnasium as gym
import numpy as np
from gymnasium import spaces

# ---- Contract with policy_agent (C++). Change both sides together ----
N_RAYS = 36          # one every 10 degrees, the first at -pi (behind), counter-clockwise
MAX_RANGE = 4.0      # m; farther readings and "no return" are clipped to this
DT = 0.1             # s between decisions: policy_agent runs at 10 Hz
# Discrete actions: (linear m/s, angular rad/s)
ACTIONS = np.array([[0.30, 0.0],    # straight
                    [0.20, 1.0],    # forward and left
                    [0.20, -1.0],   # forward and right
                    [0.0, 1.5],     # turn left in place
                    [0.0, -1.5]],   # turn right in place
                   dtype=np.float32)
# rays / MAX_RANGE, sin and cos of the yaw relative to the start, then the Tremaux marks
# of the current cell: front, left, back, right
OBS_SIZE = N_RAYS + 2 + 4

# ---- Simulation only ----
ROBOT_RADIUS = 0.15  # Circle around the 0.25 x 0.16 m body (Nav2 uses 0.16)
EXIT_MARGIN = 0.2    # As the judge: out when this far past the outer wall axis
PAD = 1.5            # Free metres around the maze so the robot can drive out of the door
RAY_STEP = 0.02      # m between samples along a ray (error of a reading <= this)
CELL_BONUS = 0.5
STUCK_PENALTY = 0.3     # Wanted to drive but moved less than half of it: wedged on a wall
SAFE_DISTANCE = 0.25    # m to the nearest wall; the corridor centre has >= 0.35
PROXIMITY_WEIGHT = 1.0  # Penalty per metre closer than SAFE_DISTANCE


class TremauxMarks:
    """How many times the robot crossed each side of each cell (Tremaux's marks).

    Memory handed to the policy instead of learnt: corridors carry no decision, the
    junctions do, and "which ways out of here did I already take" is what Tremaux's
    algorithm needs. Cells come from the position relative to the start cell centre,
    rounded to whole cells: what policy_agent gets from /odom, without the map (the robot
    spawns at yaw 0, so the odom axes are the maze axes). Mirrored in C++ in
    fuga_agents/policy_observation; keep both in step.
    shortcut: no odometry drift is simulated, add it to Randomization if it hurts in Gazebo.
    """

    SIDES = ((1, 0), (0, 1), (-1, 0), (0, -1))  # East, north, west, south

    def __init__(self, cell_size):
        self.cell_size = cell_size
        self.counts = {}
        self.cell = (0, 0)

    def update(self, x, y):
        """x, y: m from the start cell centre. Crossing a side marks it on both cells."""
        cell = (math.floor(x / self.cell_size + 0.5), math.floor(y / self.cell_size + 0.5))
        step = (cell[0] - self.cell[0], cell[1] - self.cell[1])
        if step in self.SIDES:  # Anything else (no move, a jump) leaves no mark
            side = self.SIDES.index(step)
            for key in ((self.cell, side), (cell, (side + 2) % 4)):
                self.counts[key] = self.counts.get(key, 0) + 1
        self.cell = cell

    def features(self, yaw):
        """Marks of the current cell's sides front, left, back, right: 0, 0.5 or 1 (2+)."""
        front = math.floor(yaw / (math.pi / 2) + 0.5) % 4
        return [min(self.counts.get((self.cell, (front + k) % 4), 0), 2) / 2 for k in range(4)]


def ray_angles():
    """Angle of each ray relative to the robot heading."""
    return -math.pi + np.arange(N_RAYS) * (2 * math.pi / N_RAYS)


@dataclass
class Randomization:
    """Domain randomization, so the policy also works in Gazebo (sim-to-sim gap)."""

    ray_noise: float = 0.02   # m: each episode draws a std in [0, ray_noise]
    ray_dropout: float = 0.02  # probability that a ray reads MAX_RANGE (lost return)
    wall_px: int = 2          # walls thickened by 0..wall_px pixels: narrower corridors
    slip: float = 0.1         # std of the multiplicative noise on v and w (wheel slip)
    start_yaw: bool = True    # random initial heading


NO_RANDOMIZATION = Randomization(0.0, 0.0, 0, 0.0, False)


def dilate(grid, radius_px):
    """grid OR'ed with itself shifted by every offset inside a disc of radius_px.

    np.roll wraps around the edges; that is fine because the PAD border is free.
    """
    out = grid.copy()
    r = int(math.ceil(radius_px))
    for dr in range(-r, r + 1):
        for dc in range(-r, r + 1):
            # + 1e-9: 0.15 / 0.05 is 2.9999999999999996 and would drop the rim
            if (dr or dc) and dr * dr + dc * dc <= radius_px * radius_px + 1e-9:
                out |= np.roll(grid, (dr, dc), axis=(0, 1))
    return out


class FugaMazeEnv(gym.Env):
    """Escape the maze. One episode = one maze from the pool, from its start cell.

    Reward: -0.01 per step, -0.05 per bump into a wall, +CELL_BONUS for each maze
    cell entered for the first time (to explore instead of circling), and on exit
    +10 plus CELL_BONUS for every cell not visited: leaving never pays less than
    exploring on, so it does not learn to dodge the door to collect cells.
    With -0.2 per bump and +0.1 per cell it learnt to turn in place forever.
    Also -STUCK_PENALTY when it drives but barely moves (wedged: in Gazebo the
    box-shaped body jams where this circle slides) and a penalty for driving
    closer than SAFE_DISTANCE to a wall, so it keeps to the corridor centre.
    """

    metadata = {'render_modes': ['rgb_array']}

    def __init__(self, mazes, randomization=None, render_mode=None):
        super().__init__()
        self.mazes = list(mazes)
        self.rand = Randomization() if randomization is None else randomization
        self.render_mode = render_mode
        self.observation_space = spaces.Box(-1.0, 1.0, (OBS_SIZE,), np.float32)
        self.action_space = spaces.Discrete(len(ACTIONS))
        self._angles = ray_angles()
        self._ts = np.arange(1, int(MAX_RANGE / RAY_STEP) + 1) * RAY_STEP

    # ---------------------------------------------------------------- gym API
    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)  # Seeds self.np_random
        options = options or {}
        rng = self.np_random
        index = options.get('maze_index', int(rng.integers(len(self.mazes))))
        self.maze = m = self.mazes[index]
        res = m.resolution

        pad_px = int(PAD / res)
        walls = np.pad(m.occupied, pad_px)
        if self.rand.wall_px:
            walls = dilate(walls, int(rng.integers(self.rand.wall_px + 1)))
        self._walls = walls
        self._blocked = dilate(walls, ROBOT_RADIUS / res)  # Centre here = body hits a wall

        x, y = m.start
        jitter = 0.1 if self.rand.start_yaw else 0.0
        self.x, self.y = x + rng.uniform(-jitter, jitter), y + rng.uniform(-jitter, jitter)
        self.yaw = rng.uniform(-math.pi, math.pi) if self.rand.start_yaw else 0.0
        self.start_yaw = self.yaw
        self._noise = rng.uniform(0, self.rand.ray_noise)
        self.steps = 0
        self.path_length = 0.0
        self.max_steps = 200 + 60 * m.width * m.height
        self.visited = {self._cell()}
        self.marks = TremauxMarks(m.cell)
        self.marks.update(self.x - x, self.y - y)
        self.trajectory = [(self.x, self.y)]
        return self._observation(), {}

    def step(self, action):
        rng = self.np_random
        v, w = (float(value) for value in ACTIONS[int(action)])
        if self.rand.slip:
            v *= 1.0 + rng.normal(0, self.rand.slip)
            w *= 1.0 + rng.normal(0, self.rand.slip)

        # Unicycle model in two half steps; turning never collides (the body is a circle)
        x, y, yaw = self.x, self.y, self.yaw
        for _ in range(2):
            yaw += w * DT / 2
            x += v * math.cos(yaw) * DT / 2
            y += v * math.sin(yaw) * DT / 2
        self.yaw = math.remainder(yaw, 2 * math.pi)
        bumped = self._is_blocked(x, y)
        if bumped:
            # Slide along the wall as in Gazebo: the walls are axis aligned, so keep
            # the part of the motion along x or along y that stays free
            x, y = ((x, self.y) if not self._is_blocked(x, self.y)
                    else (self.x, y) if not self._is_blocked(self.x, y)
                    else (self.x, self.y))
        moved = math.hypot(x - self.x, y - self.y)
        self.path_length += moved
        self.x, self.y = x, y
        self.steps += 1
        self.trajectory.append((self.x, self.y))
        self.marks.update(self.x - self.maze.start[0], self.y - self.maze.start[1])

        reward = -0.01 - (0.05 if bumped else 0.0)
        if v > 0 and moved < 0.5 * v * DT:
            reward -= STUCK_PENALTY
        # A penalty near walls, not a reward at the centre: a positive per-step term
        # could pay more than leaving (the policy would farm a long corridor)
        rays = self.scan()  # Noise free: the reward may use what the policy cannot see
        reward -= PROXIMITY_WEIGHT * max(0.0, SAFE_DISTANCE - float(rays.min()))
        cell = self._cell()
        if cell is not None and cell not in self.visited:
            self.visited.add(cell)
            reward += CELL_BONUS
        terminated = self._is_out()
        if terminated:
            m = self.maze
            reward += 10.0 + CELL_BONUS * (m.width * m.height - len(self.visited - {None}))
        truncated = not terminated and self.steps >= self.max_steps
        info = {}
        if terminated or truncated:
            m = self.maze
            info = {'is_success': terminated, 'time': self.steps * DT,
                    'path_length': self.path_length, 'shortest_path': m.shortest_path,
                    'coverage': len(self.visited - {None}) / (m.width * m.height)}
        return self._observation(rays), reward, terminated, truncated, info

    def render(self):
        """Top view as an RGB array: walls black, path blue, robot red."""
        res = self.maze.resolution
        image = np.where(self._walls[..., None], 0, 255).astype(np.uint8).repeat(3, axis=2)
        for px, py in self.trajectory:
            r, c = self._pixel(px, py)
            image[r, c] = (60, 110, 255)
        rr, cc = np.ogrid[:image.shape[0], :image.shape[1]]
        r, c = self._pixel(self.x, self.y)
        image[(rr - r) ** 2 + (cc - c) ** 2 <= (ROBOT_RADIUS / res) ** 2] = (220, 40, 40)
        return np.flipud(image)  # Row 0 at the top, like the PGM

    # ---------------------------------------------------------------- helpers
    def _pixel(self, x, y):
        res = self.maze.resolution
        return int(math.floor((y + PAD) / res)), int(math.floor((x + PAD) / res))

    def _is_blocked(self, x, y):
        r, c = self._pixel(x, y)
        h, w = self._blocked.shape
        return 0 <= r < h and 0 <= c < w and bool(self._blocked[r, c])

    def _is_out(self):
        x_min, y_min, x_max, y_max = self.maze.bounds
        return (self.x < x_min - EXIT_MARGIN or self.x > x_max + EXIT_MARGIN
                or self.y < y_min - EXIT_MARGIN or self.y > y_max + EXIT_MARGIN)

    def _cell(self):
        m = self.maze
        col = math.floor((self.x - m.bounds[0]) / m.cell)
        row = math.floor((self.y - m.bounds[1]) / m.cell)
        return (col, row) if 0 <= col < m.width and 0 <= row < m.height else None

    def scan(self):
        """Distance (m) along each ray to the first wall pixel, MAX_RANGE if none."""
        res = self.maze.resolution
        angles = self.yaw + self._angles
        xs = self.x + np.outer(np.cos(angles), self._ts)
        ys = self.y + np.outer(np.sin(angles), self._ts)
        cols = np.floor((xs + PAD) / res).astype(np.int64)
        rows = np.floor((ys + PAD) / res).astype(np.int64)
        h, w = self._walls.shape
        inside = (rows >= 0) & (rows < h) & (cols >= 0) & (cols < w)
        hit = np.zeros(xs.shape, bool)
        hit[inside] = self._walls[rows[inside], cols[inside]]
        first = hit.argmax(axis=1)
        return np.where(hit.any(axis=1), self._ts[first], MAX_RANGE)

    def _observation(self, rays=None):
        rays = self.scan() if rays is None else rays.copy()
        if self._noise:
            rays = rays + self.np_random.normal(0, self._noise, N_RAYS)
        if self.rand.ray_dropout:
            rays[self.np_random.random(N_RAYS) < self.rand.ray_dropout] = MAX_RANGE
        rel_yaw = self.yaw - self.start_yaw
        return np.concatenate([np.clip(rays, 0.0, MAX_RANGE) / MAX_RANGE,
                               [math.sin(rel_yaw), math.cos(rel_yaw)],
                               self.marks.features(self.yaw)]).astype(np.float32)
