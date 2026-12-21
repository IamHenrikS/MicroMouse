"""Run every method on the same maze and collect the numbers and replay data."""
from __future__ import annotations
from pathlib import Path

from mazes.parsers.ascii_parser import MazeStructure, parse_maze_file
from mazes.race.belief_map import WALL
from mazes.race.explorer import Explorer
from mazes.race.generator import generate
from mazes.race.planners import PLANNERS, DijkstraTime
from mazes.race.sensors import SENSORS, WallSensors
from mazes.robot.controller import KnownMap
from mazes.robot.mouse import MicroMouse

DT = 1 / 60               # same tick as the live sim
MAX_SECONDS = 3600.0
GENERATED = "Generated "
SIDES = {"N": "north_wall", "E": "east_wall", "S": "south_wall", "W": "west_wall"}


def true_map(maze: MazeStructure) -> KnownMap:
    """The real walls. Used for scoring only, never given to a planner."""
    m = KnownMap(maze.width, maze.height)
    for row in maze.cells:
        for c in row:
            for d, attr in SIDES.items():
                m.set_wall(c.x, c.y, d, getattr(c, attr))
    return m


def run_solver(maze: MazeStructure, solver: str, sensor: str = "ir", seed: int = 0) -> dict:
    """One method, one maze: search, return, speed run."""
    spec = SENSORS[sensor]
    mouse = MicroMouse(maze, sensors=WallSensors(maze, spec, seed))
    bot = Explorer(mouse, PLANNERS[solver], spec.trusted_range)
    while bot.phase not in ("done", "failed") and bot.t < MAX_SECONDS:
        bot.update(mouse.sense(DT), DT)
        before = bot._current_cell()
        mouse.step(DT)
        bot.after_step(before)
    bot._keyframe()
    return _result(maze, solver, bot, mouse)


def _result(maze, solver, bot, mouse) -> dict:
    t = bot.times
    search_end = t.get("search", bot.t)
    truth = true_map(maze)

    # Edges identified during the search, and whether they are right.
    final = {}
    for when, x, y, d, state in bot.wall_events:
        if when <= search_end:
            final[bot.kmap._edge((x, y), d)] = state
    wrong = sum((state == WALL) != getattr(truth, {"N": "north", "W": "west"}[d])[y][x]
                for (x, y, d), state in final.items())

    # How good is the route learned from one round trip, against the best
    # route anyone could drive on the real maze?
    timer = DijkstraTime(bot.goals, bot.CRUISE_SPEED)
    _, best = timer.route(truth, bot.start_cell, "N")
    found = timer.route(bot.kmap.confirmed(), bot.start_cell, "N")[1] if "return" in t else None

    work = [d[3] for d in bot.decisions]
    planner = PLANNERS[solver]
    return {
        "key": solver, "label": planner.label, "summary": planner.summary,
        "reached": "search" in t,
        "goal_s": t.get("search"),
        "return_s": round(t["return"] - t["search"], 2) if "return" in t else None,
        "speed_s": round(t["speed"] - t["return"], 2) if "speed" in t else None,
        "route_quality": round(best / found, 4) if found else None,
        "search_end": round(search_end, 2),
        "end": round(bot.t, 2),
        "steps": len(bot.decisions),
        "cells_seen": len({(d[1], d[2]) for d in bot.decisions}),
        "edges": len(final), "wrong_edges": wrong,
        "samples": dict(bot.samples),
        "spent": {k: round(v, 1) for k, v in bot.spent.items()},
        "work_mean": round(sum(work) / len(work), 1), "work_max": max(work),
        "collisions": mouse.collision_count,
        "times": t,
        "keyframes": bot.keyframes, "walls": bot.wall_events, "decisions": bot.decisions,
    }


def load_maze(name: str, competition: dict[str, Path]) -> MazeStructure:
    """`competition` maps names to files; "Generated 7" is built from seed 7."""
    if name.startswith(GENERATED):
        return generate(int(name[len(GENERATED):]))
    return parse_maze_file(competition[name])


def run_race(maze: MazeStructure, name: str, sensor: str = "ir", seed: int = 0) -> dict:
    """All methods on one maze, as a JSON-ready dict for the replay page."""
    truth = true_map(maze)
    return {
        "maze": name, "sensor": sensor, "seed": seed,
        "width": maze.width, "height": maze.height,
        "start": maze.start_pos, "goals": maze.goal_positions,
        "north": [[int(v) for v in row] for row in truth.north],
        "west": [[int(v) for v in row] for row in truth.west],
        "solvers": [run_solver(maze, key, sensor, seed) for key in PLANNERS],
    }
