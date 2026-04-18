"""
MicroMouse Vehicle Model

Kinematic differential-drive model with pluggable sensor suite.
Physics fidelity can be upgraded to dynamic (torque/slip) without
changing sensor or controller interfaces.

Coordinate system:
- World frame: cell (x, y), origin top-left (matches maze parser)
- Heading (theta): radians, 0 = +X (east), pi/2 = +Y (south)
- One cell = 1.0 unit (scale to 180mm when interfacing with real hardware)
"""
from dataclasses import dataclass, field
from typing import Optional, Tuple, List
from math import cos, sin, pi, hypot, atan2
from mazes.parsers.ascii_parser import MazeStructure


# ---------- State ----------

@dataclass
class MouseState:
    """Ground-truth pose and velocities (simulator-side)."""
    x: float = 0.0          # cell units
    y: float = 0.0
    theta: float = -pi / 2  # facing north by default
    v: float = 0.0          # linear velocity (cells/sec)
    omega: float = 0.0      # angular velocity (rad/sec)


# ---------- Sensors ----------

@dataclass
class SensorReading:
    """All sensor outputs for one tick."""
    # Wall distances (cells). inf = no wall in range.
    dist_front: float = float("inf")
    dist_left: float = float("inf")
    dist_right: float = float("inf")
    # IMU
    gyro_z: float = 0.0       # rad/s
    accel_x: float = 0.0      # cells/s^2 (body frame, forward)
    accel_y: float = 0.0      # cells/s^2 (body frame, lateral)
    # Encoders (cumulative)
    enc_left: float = 0.0     # cells traveled
    enc_right: float = 0.0


class SensorSuite:
    """
    Simulates IR/ToF, IMU, and encoders against ground-truth maze + state.
    Noise is zero for now; add Gaussian noise per sensor when needed.
    """
    def __init__(self, maze: MazeStructure, max_range: float = 3.0):
        self.maze = maze
        self.max_range = max_range
        self._enc_l = 0.0
        self._enc_r = 0.0

    def read(self, state: MouseState, prev_state: MouseState, dt: float) -> SensorReading:
        # Wall distances — raycast from current pose
        d_front = self._raycast(state.x, state.y, state.theta)
        d_left  = self._raycast(state.x, state.y, state.theta - pi / 2)
        d_right = self._raycast(state.x, state.y, state.theta + pi / 2)

        # IMU — derive from state deltas
        dv = (state.v - prev_state.v) / dt if dt > 0 else 0.0
        gyro = state.omega
        accel_x = dv                         # forward accel in body frame
        accel_y = state.v * state.omega      # centripetal (lateral)


        return SensorReading(
            dist_front=d_front, dist_left=d_left, dist_right=d_right,
            gyro_z=gyro, accel_x=accel_x, accel_y=accel_y,
            enc_left=self._enc_l, enc_right=self._enc_r,
        )

    def _raycast(self, x: float, y: float, theta: float) -> float:
        """March forward in small steps until a wall is crossed."""
        step = 0.02
        dx, dy = cos(theta), sin(theta)
        traveled = 0.0
        cx, cy = int(x), int(y)

        while traveled < self.max_range:
            nx, ny = x + dx * step, y + dy * step
            ncx, ncy = int(nx), int(ny)

            # Crossed into new cell? Check the wall we crossed.
            if (ncx, ncy) != (cx, cy):
                if self._wall_between(cx, cy, ncx, ncy):
                    return traveled
                cx, cy = ncx, ncy

            x, y = nx, ny
            traveled += step

        return float("inf")

    def _wall_between(self, x1: int, y1: int, x2: int, y2: int) -> bool:
        cell = self.maze.get_cell(x1, y1)
        if cell is None:
            return True
        if x2 > x1: return cell.east_wall
        if x2 < x1: return cell.west_wall
        if y2 > y1: return cell.south_wall
        if y2 < y1: return cell.north_wall
        return False


# ---------- Vehicle ----------

class MicroMouse:
    """
    Kinematic differential-drive mouse.

    Controller calls set_velocity(v, omega) each tick.
    Simulator calls step(dt) to advance pose.
    Controller calls sense() to get sensor readings.
    """
    def __init__(self, maze: MazeStructure, start: Optional[Tuple[int, int]] = None):
        self.maze = maze
        sx, sy = start or maze.start_pos or (0, maze.height - 1)
        self.state = MouseState(x=sx + 0.5, y=sy + 0.5)
        self._prev_state = MouseState(x=self.state.x, y=self.state.y, theta=self.state.theta)
        self.sensors = SensorSuite(maze)
        self.path: List[Tuple[float, float]] = [(self.state.x, self.state.y)]
        self.collision_count = 0
        self.last_collision: Optional[Tuple[float, float]] = None

    def set_velocity(self, v: float, omega: float) -> None:
        self.state.v = v
        self.state.omega = omega
    """
    OLD CODE
    def step(self, dt: float) -> None:
        #Advance pose using kinematic bicycle (diff-drive) model.
        self._prev_state = MouseState(
            x=self.state.x, y=self.state.y, theta=self.state.theta,
            v=self.state.v, omega=self.state.omega,
        )
        # Integrate pose
        self.state.x += self.state.v * cos(self.state.theta) * dt
        self.state.y += self.state.v * sin(self.state.theta) * dt
        self.state.theta += self.state.omega * dt
        # Wrap theta to [-pi, pi]
        self.state.theta = (self.state.theta + pi) % (2 * pi) - pi
        self.path.append((self.state.x, self.state.y))

        # Integrate wheel encoders (differential drive, L = wheelbase)
        L = 0.5
        v_l = self.state.v - self.state.omega * L / 2
        v_r = self.state.v + self.state.omega * L / 2
        self.sensors._enc_l += v_l * dt
        self.sensors._enc_r += v_r * dt

        # Mark cell visited
        cell = self.maze.get_cell(int(self.state.x), int(self.state.y))
        if cell:
            cell.visited = True
    """
    def step(self, dt: float) -> float:
        """Advance pose. Returns collision magnitude (0 if no collision)."""
        self._prev_state = MouseState(
            x=self.state.x, y=self.state.y, theta=self.state.theta,
            v=self.state.v, omega=self.state.omega,
        )

        # Proposed new position
        new_x = self.state.x + self.state.v * cos(self.state.theta) * dt
        new_y = self.state.y + self.state.v * sin(self.state.theta) * dt

        # Collision check: did we cross a wall?
        collision = self._check_collision(self.state.x, self.state.y, new_x, new_y)

        if collision > 0:
            # Bounce back: cancel motion this tick, reduce velocity
            self.state.v *= -0.3
            self.collision_count += 1
            self.last_collision = (self.state.x, self.state.y)
        else:
            self.state.x = new_x
            self.state.y = new_y

        self.state.theta += self.state.omega * dt
        self.state.theta = (self.state.theta + pi) % (2 * pi) - pi
        self.path.append((self.state.x, self.state.y))

        # Encoders
        L = 0.5
        v_l = self.state.v - self.state.omega * L / 2
        v_r = self.state.v + self.state.omega * L / 2
        self.sensors._enc_l += v_l * dt
        self.sensors._enc_r += v_r * dt

        # Mark visited
        cell = self.maze.get_cell(int(self.state.x), int(self.state.y))
        if cell:
            cell.visited = True

        return collision

    def _check_collision(self, x1: float, y1: float, x2: float, y2: float) -> float:
        """Return collision magnitude if movement crosses a wall, else 0."""
        cx1, cy1 = int(x1), int(y1)
        cx2, cy2 = int(x2), int(y2)
        if (cx1, cy1) == (cx2, cy2):
            # Check proximity to walls within same cell (buffer = 0.15)
            buf = 0.15
            cell = self.maze.get_cell(cx1, cy1)
            if cell is None:
                return 1.0
            fx, fy = x2 - cx1, y2 - cy1  # fractional position in cell
            if cell.west_wall and fx < buf:  return buf - fx
            if cell.east_wall and fx > 1 - buf: return fx - (1 - buf)
            if cell.north_wall and fy < buf: return buf - fy
            if cell.south_wall and fy > 1 - buf: return fy - (1 - buf)
            return 0.0
        # Crossed cell boundary — check the wall we crossed
        if self.sensors._wall_between(cx1, cy1, cx2, cy2):
            return 1.0
        return 0.0

    def sense(self, dt: float = 0.01) -> SensorReading:
        return self.sensors.read(self.state, self._prev_state, dt)

    def pose(self) -> Tuple[float, float, float]:
        return self.state.x, self.state.y, self.state.theta