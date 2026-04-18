"""
Wall-following controllers for the MicroMouse.

Right-hand rule: keep the right wall on your right.
Priorities: turn right > go straight > turn left > U-turn.
"""
from math import pi
from mazes.robot.mouse import MicroMouse, SensorReading


class WallFollower:
    """
    Discrete right-hand wall follower.
    Decides action based on sensor readings, issues velocity commands.
    """
    # Tunables
    WALL_THRESHOLD = 0.5   # cells — closer than this = "wall present"
    FORWARD_SPEED = 0.8    # cells/sec
    TURN_SPEED = pi        # rad/sec (one 90° turn per 0.5s)

    def __init__(self, mouse: MicroMouse):
        self.mouse = mouse
        self.mode = "forward"   # "forward" | "turn_left" | "turn_right" | "uturn"
        self.turn_remaining = 0.0

    def update(self, reading: SensorReading, dt: float) -> None:
        wall_front = reading.dist_front < self.WALL_THRESHOLD
        wall_right = reading.dist_right < self.WALL_THRESHOLD
        wall_left  = reading.dist_left  < self.WALL_THRESHOLD

        # If currently executing a turn, keep turning
        if self.mode.startswith("turn") or self.mode == "uturn":
            self.turn_remaining -= self.TURN_SPEED * dt
            if self.turn_remaining <= 0:
                self.mode = "forward"
                self.mouse.set_velocity(self.FORWARD_SPEED, 0.0)
            return

        # Decide next action (right-hand rule)
        if not wall_right:
            self._start_turn("turn_right", -pi / 2)
        elif not wall_front:
            self.mouse.set_velocity(self.FORWARD_SPEED, 0.0)
        elif not wall_left:
            self._start_turn("turn_left", pi / 2)
        else:
            self._start_turn("uturn", pi)

    def _start_turn(self, mode: str, angle: float) -> None:
        self.mode = mode
        self.turn_remaining = abs(angle)
        omega = self.TURN_SPEED if angle > 0 else -self.TURN_SPEED
        self.mouse.set_velocity(0.0, omega)