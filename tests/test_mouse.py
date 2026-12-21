"""Sanity check for the MicroMouse vehicle model."""
from pathlib import Path

from mazes.parsers.ascii_parser import parse_maze_file
from mazes.robot.mouse import MicroMouse

DATA = Path(__file__).resolve().parent.parent / "data"


def test_mouse_drives_and_senses():
    maze = parse_maze_file(DATA / "uk2025-spring-classic.txt")
    mouse = MicroMouse(maze)
    x0, y0, _ = mouse.pose()

    mouse.set_velocity(v=0.5, omega=0.0)
    for _ in range(100):
        mouse.step(dt=0.01)

    x1, y1, _ = mouse.pose()
    reading = mouse.sense()
    # Facing north by default, so y decreases and both wheels turn equally.
    assert y1 < y0
    assert abs(x1 - x0) < 1e-9
    assert reading.enc_left > 0
    assert abs(reading.enc_left - reading.enc_right) < 1e-9
