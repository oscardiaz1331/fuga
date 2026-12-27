"""Gymnasium environment: a differential robot with a 2D lidar inside one of my mazes.

Fast stand-in for Gazebo (thousands of steps per second) so PPO can train. It
keeps only what the policy sees and does: lidar distances, the yaw from the
odometry and a velocity command every DT seconds.
"""
import collections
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
# Observation: rays / MAX_RANGE, sin and cos of the yaw relative to the start, then the
# optional parts chosen per run, always in this order. Each is 4 values, front, left,
# back, right: the Tremaux marks of the current cell (v3) and the CellGraph direction (v5).
# policy_agent (C++) builds the v3 observation: rays, yaw and marks.
OBS_PARTS = ('marks', 'graph')
# Optional reward terms: STUCK_PENALTY and the wall proximity penalty (v2), and the
# potential-based shaping towards the CellGraph frontier (v8)
REWARD_PARTS = ('stuck', 'wall', 'frontier')


def obs_size(features=OBS_PARTS):
    return N_RAYS + 2 + 4 * len(features)


OBS_SIZE = obs_size()  # With every part: the default of FugaMazeEnv

# ---- Simulation only ----
ROBOT_RADIUS = 0.15  # Circle around the 0.25 x 0.16 m body (Nav2 uses 0.16)
EXIT_MARGIN = 0.2    # As the judge: out when this far past the outer wall axis
PAD = 1.5            # Free metres around the maze so the robot can drive out of the door
RAY_STEP = 0.02      # m between samples along a ray (error of a reading <= this)
CELL_BONUS = 0.5
STUCK_PENALTY = 0.3     # Wanted to drive but moved less than half of it: wedged on a wall
SAFE_DISTANCE = 0.25    # m to the nearest wall; the corridor centre has >= 0.35
PROXIMITY_WEIGHT = 1.0  # Penalty per metre closer than SAFE_DISTANCE
FRONTIER_WEIGHT = 0.5   # Shaping per metre closer to the graph's frontier, as CELL_BONUS
GAMMA = 0.995           # PPO's gamma in train.py: shaping keeps the best policy only with it


SIDES = ((1, 0), (0, 1), (-1, 0), (0, -1))  # East, north, west, south


def cell_of(x, y, cell_size):
    """Cell of a point given in m from the start cell centre."""
    return math.floor(x / cell_size + 0.5), math.floor(y / cell_size + 0.5)


def relative_sides(yaw):
    """World side (index into SIDES) in front of, left of, behind and right of the robot."""
    front = math.floor(yaw / (math.pi / 2) + 0.5) % 4
    return [(front + k) % 4 for k in range(4)]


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

    def __init__(self, cell_size):
        self.cell_size = cell_size
        self.counts = {}
        self.cell = (0, 0)

    def update(self, x, y):
        """x, y: m from the start cell centre. Crossing a side marks it on both cells."""
        cell = cell_of(x, y, self.cell_size)
        step = (cell[0] - self.cell[0], cell[1] - self.cell[1])
        if step in SIDES:  # Anything else (no move, a jump) leaves no mark
            side = SIDES.index(step)
            for key in ((self.cell, side), (cell, (side + 2) % 4)):
                self.counts[key] = self.counts.get(key, 0) + 1
        self.cell = cell

    def features(self, yaw):
        """Marks of the current cell's sides front, left, back, right: 0, 0.5 or 1 (2+)."""
        return [min(self.counts.get((self.cell, side), 0), 2) / 2 for side in relative_sides(yaw)]


class CellGraph:
    """Map of the cells seen so far, from odometry and the rays: which way to explore (v5).

    Near the centre of a cell (READ_RADIUS), each of its sides is open if the ray towards
    it reaches OPEN_MARGIN past the border; the last reading wins, so a lost ray does not
    leave a false opening for ever. From a doorway the rays graze the wall corners and
    flicker, so there is no reading there. The policy gets the first step of the shortest
    path, over visited cells and open sides, to the nearest open side that leads to a cell
    never visited: a frontier explorer on the cell grid (N5 on the SLAM map). Zeros until
    the current cell has been read ("go in and look"). Python only: port it to
    fuga_agents/policy_observation (and its parity test) to deploy a graph run.
    """

    OPEN_MARGIN = 0.3  # m past the border: farther than a wall (0.1 m thick) is
    READ_RADIUS = 0.25  # m from the cell centre, along x and along y (v5, v6)

    def __init__(self, cell_size, read_radius=READ_RADIUS):
        self.cell_size = cell_size
        self.read_radius = read_radius
        self.cell = (0, 0)
        self.visited = {self.cell}
        self.read = set()  # Cells whose sides have been read
        self.open = {}  # (cell, side) -> bool

    def update(self, x, y, yaw, rays):
        """x, y from the start cell centre, yaw in the maze axes, rays: the N_RAYS readings (m)."""
        self.cell = cell_of(x, y, self.cell_size)
        self.visited.add(self.cell)
        cx, cy = self.cell[0] * self.cell_size, self.cell[1] * self.cell_size
        if abs(x - cx) > self.read_radius or abs(y - cy) > self.read_radius:
            return
        self.read.add(self.cell)
        for side in range(4):
            self.read_side(side, x, y, yaw, rays)

    def read_side(self, side, x, y, yaw, rays):
        """Reads one side of the current cell, open or not; True if that changed. Only from
        in front of it, at any distance: GraphDriver checks the side it drives to."""
        dx, dy = SIDES[side]
        x, y = x - self.cell[0] * self.cell_size, y - self.cell[1] * self.cell_size
        if abs(dx * y - dy * x) > self.read_radius:
            return False
        to_border = self.cell_size / 2 - dx * x - dy * y
        step = 2 * math.pi / N_RAYS
        # The ray closest to that world direction (rays start at -pi, counter-clockwise)
        k = math.floor((side * math.pi / 2 - yaw + math.pi) / step + 0.5) % N_RAYS
        before = self.open.get((self.cell, side))
        self.open[self.cell, side] = rays[k] > to_border + self.OPEN_MARGIN
        return self.open[self.cell, side] != before

    def features(self, yaw):
        """One-hot of the first step to explore, front, left, back, right; zeros if none."""
        first = (self.frontier() or (None,))[0]
        return [1.0 if side == first else 0.0 for side in relative_sides(yaw)]

    def frontier(self):
        """(first side, cells to the frontier) by breadth-first search, ties to the first
        side in SIDES order; None until the current cell is read or with no frontier."""
        if self.cell not in self.read:
            return None
        queue = collections.deque([(self.cell, None, 0)])
        seen = {self.cell}
        while queue:
            cell, first, depth = queue.popleft()
            for side, (dx, dy) in enumerate(SIDES):
                if not self.open.get((cell, side)):
                    continue
                neighbour = (cell[0] + dx, cell[1] + dy)
                step = side if first is None else first
                if neighbour not in self.visited:
                    return step, depth + 1
                if neighbour not in seen:
                    seen.add(neighbour)
                    queue.append((neighbour, step, depth + 1))
        return None

    def distance(self, x, y):
        """m along the graph from (x, y) to the frontier: to the centre of the next cell on
        the path, then whole cells. None when frontier() is."""
        found = self.frontier()
        if found is None:
            return None
        side, cells = found
        nx = (self.cell[0] + SIDES[side][0]) * self.cell_size
        ny = (self.cell[1] + SIDES[side][1]) * self.cell_size
        return math.hypot(x - nx, y - ny) + (cells - 1) * self.cell_size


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
    Optional terms (rewards): 'stuck', -STUCK_PENALTY when it drives but barely moves
    (wedged: in Gazebo the box-shaped body jams where this circle slides), and 'wall', a
    penalty for driving closer than SAFE_DISTANCE to a wall, so it keeps to the corridor
    centre. 'frontier': shaping towards the CellGraph frontier, so the policy learns to
    follow the graph hint. features: the optional OBS_PARTS in the observation. Both
    default to all, the newest version; v1 is features=(), rewards=().
    """

    metadata = {'render_modes': ['rgb_array']}

    def __init__(self, mazes, randomization=None, render_mode=None, features=OBS_PARTS,
                 rewards=REWARD_PARTS, read_radius=CellGraph.READ_RADIUS):
        super().__init__()
        unknown = set(features) - set(OBS_PARTS) | set(rewards) - set(REWARD_PARTS)
        if unknown:
            raise ValueError('unknown features or rewards: %s' % sorted(unknown))
        self.features = [f for f in OBS_PARTS if f in features]
        self.rewards = set(rewards)
        self.read_radius = read_radius
        self.mazes = list(mazes)
        self.rand = Randomization() if randomization is None else randomization
        self.render_mode = render_mode
        self.observation_space = spaces.Box(-1.0, 1.0, (obs_size(self.features),), np.float32)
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
        self.graph = CellGraph(m.cell, self.read_radius)
        self.trajectory = [(self.x, self.y)]
        obs = self._observation()
        self._potential = self._frontier_potential(0.0)
        return obs, {}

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
        if 'stuck' in self.rewards and v > 0 and moved < 0.5 * v * DT:
            reward -= STUCK_PENALTY
        # A penalty near walls, not a reward at the centre: a positive per-step term
        # could pay more than leaving (the policy would farm a long corridor)
        rays = self.scan()  # Noise free: the reward may use what the policy cannot see
        if 'wall' in self.rewards:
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
        obs = self._observation(rays)
        if 'frontier' in self.rewards:
            # Potential-based shaping, GAMMA * phi(s') - phi(s): along an episode it adds up
            # to about -phi(start), so circling cannot farm it, positive as it is
            potential = 0.0 if terminated else self._frontier_potential(self._potential)
            reward += GAMMA * potential - self._potential
            self._potential = potential
        return obs, reward, terminated, truncated, info

    def _frontier_potential(self, last):
        """-FRONTIER_WEIGHT * graph distance to the frontier; last if the graph has none."""
        d = self.graph.distance(self.x - self.maze.start[0], self.y - self.maze.start[1])
        return last if d is None else -FRONTIER_WEIGHT * d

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
        rays = (np.clip(rays, 0.0, MAX_RANGE) / MAX_RANGE).astype(np.float32)
        rel_yaw = self.yaw - self.start_yaw
        parts = [rays, [math.sin(rel_yaw), math.cos(rel_yaw)]]
        if 'marks' in self.features:
            parts.append(self.marks.features(self.yaw))
        if 'graph' in self.features or 'frontier' in self.rewards:
            # The graph reads the very float32 rays the policy sees
            self.graph.update(self.x - self.maze.start[0], self.y - self.maze.start[1],
                              self.yaw, rays.astype(np.float64) * MAX_RANGE)
        if 'graph' in self.features:
            parts.append(self.graph.features(self.yaw))
        return np.concatenate(parts).astype(np.float32)
