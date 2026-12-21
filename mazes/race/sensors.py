"""
Wall sensor models.

The solver never reads the maze. It gets three distances (front, left, right)
per sample, with the range, sample rate, noise and dropouts of a kind of
sensor you could put on the real mouse.

Units are cells (1.0 = 180 mm). Noise and dropout figures are ASSUMPTIONS, set
to be plausible rather than measured. Replace them with values logged from your
own hardware: hold the mouse still in front of a wall and take the standard
deviation of the readings at a few distances.
"""
from __future__ import annotations
from dataclasses import dataclass
from math import cos, inf, sin
from random import Random

from mazes.parsers.ascii_parser import MazeStructure
from mazes.robot.mouse import MouseState, SensorReading, SensorSuite


@dataclass(frozen=True)
class SensorSpec:
    key: str
    label: str
    max_range: float      # cells; nothing is returned beyond this
    rate_hz: float        # samples per second
    noise_base: float     # std dev at zero distance, cells
    noise_growth: float   # extra std dev per cell^2 (weaker echo further away)
    dropout: float        # chance that a sample misses a wall that is there

    @property
    def trusted_range(self) -> float:
        """How far out an edge may be and still be classified."""
        return self.max_range - 0.3


SENSORS = {
    s.key: s for s in (
        # Reflective IR (LED + phototransistor). Fast, but the echo fades
        # quickly, so it only sees the walls of the cell the mouse is in.
        SensorSpec("ir", "IR reflectance", max_range=1.2, rate_hz=60,
                   noise_base=0.01, noise_growth=0.06, dropout=0.02),
        # Laser time-of-flight, VL53L0X class: its default timing budget is
        # 33 ms (about 30 Hz). Sees several cells down a corridor.
        SensorSpec("tof", "Laser time-of-flight", max_range=3.0, rate_hz=30,
                   noise_base=0.02, noise_growth=0.006, dropout=0.02),
    )
}


class WallSensors(SensorSuite):
    """SensorSuite with a sample rate, limited range, noise and dropouts."""

    def __init__(self, maze: MazeStructure, spec: SensorSpec, seed: int = 0):
        super().__init__(maze, max_range=spec.max_range)
        self.spec = spec
        self.rng = Random(seed)
        self._since_sample = inf      # sample on the very first tick
        self._last = (inf, inf, inf)

    def read(self, state: MouseState, prev_state: MouseState, dt: float) -> SensorReading:
        self._since_sample += dt
        fresh = self._since_sample >= 1 / self.spec.rate_hz - 1e-9
        if fresh:
            self._since_sample = 0.0
            r = super().read(state, prev_state, dt)
            self._last = tuple(self._measure(d) for d in
                               (r.dist_front, r.dist_left, r.dist_right))
        front, left, right = self._last
        return SensorReading(
            dist_front=front, dist_left=left, dist_right=right,
            gyro_z=state.omega, enc_left=self._enc_l, enc_right=self._enc_r,
            fresh=fresh,
        )

    def _measure(self, true_distance: float) -> float:
        if true_distance == inf or self.rng.random() < self.spec.dropout:
            return inf
        sigma = self.spec.noise_base + self.spec.noise_growth * true_distance ** 2
        return max(0.0, self.rng.gauss(true_distance, sigma))

    def _raycast(self, x: float, y: float, theta: float) -> float:
        """Exact distance to the first wall, jumping from grid line to grid line."""
        dx, dy = cos(theta), sin(theta)
        cx, cy = int(x), int(y)
        step_x, step_y = (1 if dx > 0 else -1), (1 if dy > 0 else -1)
        tx = ((cx + (dx > 0)) - x) / dx if abs(dx) > 1e-9 else inf
        ty = ((cy + (dy > 0)) - y) / dy if abs(dy) > 1e-9 else inf
        while True:
            t = min(tx, ty)
            if t > self.max_range:
                return inf
            nx, ny = (cx + step_x, cy) if tx < ty else (cx, cy + step_y)
            if self._wall_between(cx, cy, nx, ny):
                return t
            if tx < ty:
                tx += 1 / abs(dx)
            else:
                ty += 1 / abs(dy)
            cx, cy = nx, ny
