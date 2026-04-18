"""Sanity check for the MicroMouse vehicle model."""
from pathlib import Path
from mazes.parsers.ascii_parser import parse_maze_file
from mazes.robot.mouse import MicroMouse

maze = parse_maze_file(Path("data/uk2025-spring-classic.txt"))
mouse = MicroMouse(maze)

mouse.set_velocity(v=0.5, omega=0.0)
for _ in range(100):
    mouse.step(dt=0.01)

reading = mouse.sense()
print(f"Pose: {mouse.pose()}")
print(f"Front wall: {reading.dist_front:.2f} cells away")
print(f"Encoders: L={reading.enc_left:.2f} R={reading.enc_right:.2f}")