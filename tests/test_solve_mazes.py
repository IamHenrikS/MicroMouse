"""
Headless end-to-end run of the competition controller on every maze in
data/manifest.json: 5 exploration runs + 1 speed run, same tick rate as the
live web sim. Each maze takes a few seconds.
"""
import json
from pathlib import Path

import pytest

from mazes.parsers.ascii_parser import parse_maze_file
from mazes.robot.controller import CompetitionController, KnownMap, astar
from mazes.robot.mouse import MicroMouse

DATA = Path(__file__).resolve().parent.parent / "data"
MANIFEST = json.loads((DATA / "manifest.json").read_text(encoding="utf-8"))

DT = 1 / 60                  # matches main.py
MAX_TICKS = 600_000          # ~2.8 h of sim time; real runs need ~200k


def _true_map(maze) -> KnownMap:
    kmap = KnownMap(maze.width, maze.height)
    for row in maze.cells:
        for c in row:
            for d, attr in (("N", "north_wall"), ("S", "south_wall"),
                            ("E", "east_wall"), ("W", "west_wall")):
                if getattr(c, attr):
                    kmap.set_wall(c.x, c.y, d, True)
    return kmap


@pytest.mark.parametrize("name", list(MANIFEST))
def test_controller_solves_maze(name):
    maze = parse_maze_file(DATA / MANIFEST[name])
    mouse = MicroMouse(maze)
    ctrl = CompetitionController(mouse)

    ticks = 0
    while ctrl.phase != "done" and ticks < MAX_TICKS:
        reading = mouse.sense(DT)
        ctrl.update(reading, DT)
        mouse.step(DT)
        ticks += 1

    assert ctrl.phase == "done", (
        f"stalled in {ctrl.phase} run {ctrl.run_number} at cell {ctrl._current_cell()}"
    )
    runs = ctrl.metrics
    assert [m.phase for m in runs] == ["explore"] * 5 + ["speed"]
    assert all(m.reached_goal for m in runs)
    assert mouse.collision_count == 0

    # The robot's map must never contain a wall that isn't really there
    # (this is what used to make the planner oscillate).
    truth = _true_map(maze)
    for y in range(maze.height):
        for x in range(maze.width):
            for side in ("north", "south", "east", "west"):
                known = getattr(ctrl.kmap, f"wall_{side}")(x, y)
                real = getattr(truth, f"wall_{side}")(x, y)
                assert not (known and not real), f"phantom {side} wall at {(x, y)}"

    # After exploring, the speed run should find the true shortest path.
    best = astar(truth, ctrl.start_cell, ctrl.goals)
    found = astar(ctrl.kmap, ctrl.start_cell, ctrl.goals)
    assert len(found) == len(best)
