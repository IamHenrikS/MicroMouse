"""Checks for the solver comparison: fair sensing, correct planners, honest results."""
import json
from random import Random

import pytest
from fastapi.testclient import TestClient

import compare
from mazes.parsers.ascii_parser import parse_maze_string
from mazes.race.belief_map import OPEN, UNKNOWN, WALL, BeliefMap
from mazes.race.generator import SIZE, generate
from mazes.race.planners import PLANNERS, AStar, DijkstraTime, FloodFill, ModifiedFloodFill
from mazes.race.race import run_solver, true_map
from mazes.race.sensors import SENSORS
from mazes.robot.controller import astar

GOALS = [(7, 7), (8, 7), (7, 8), (8, 8)]


@pytest.mark.parametrize("sensor", SENSORS)
@pytest.mark.parametrize("solver", [k for k in PLANNERS if k != "wall"])
def test_search_methods_reach_the_goal(solver, sensor):
    r = run_solver(generate(2), solver, sensor)
    assert r["reached"] and r["speed_s"]
    assert r["wrong_edges"] == 0 and r["collisions"] == 0
    assert 0 < r["route_quality"] <= 1


def test_wall_follower_gives_up_instead_of_claiming_the_goal():
    r = run_solver(generate(2), "wall")
    assert not r["reached"] and r["goal_s"] is None


def test_single_bad_sample_does_not_make_a_wall():
    m = BeliefMap(16, 16)
    m.vote((3, 3), "E", True)
    assert m.state((3, 3), "E") == UNKNOWN
    for _ in range(4):
        m.vote((3, 3), "E", False)
    assert m.state((4, 3), "W") == OPEN              # same edge from the other side
    for _ in range(7):
        m.vote((4, 3), "W", True)
    assert m.state((3, 3), "E") == WALL and m.wall_east(3, 3)


def test_modified_flood_keeps_exact_distances():
    """It must agree with a full flood after every wall, including walled-off areas."""
    rng = Random(1)
    m = BeliefMap(16, 16)
    mod, full = ModifiedFloodFill(GOALS), FloodFill(GOALS)
    for _ in range(300):
        cell, d, wall = (rng.randrange(16), rng.randrange(16)), rng.choice("NESW"), rng.random() < .8
        for _ in range(14):
            m.vote(cell, d, wall)
        mod.next_cell(m, (0, 15), "N")
        full.next_cell(m, (0, 15), "N")
        assert {c: v for c, v in mod.dist.items() if v < 10 ** 9} == full.dist


def test_astar_first_step_is_on_a_shortest_path():
    for seed in range(5):
        m = true_map(generate(seed))
        full, star, cell = FloodFill(GOALS), AStar(GOALS), (0, 15)
        steps = len(astar(m, cell, GOALS)) - 1
        for left in range(steps, 0, -1):
            full.dist = full._flood(m)
            assert full.dist[cell] == left
            cell = star.next_cell(m, cell, "N")
        assert cell in GOALS


def test_dijkstra_prefers_fewer_turns():
    # All routes from bottom left to top right take 4 steps. A staircase turns more.
    maze = parse_maze_string("\n".join(["o---o---o---o"] + ["|           |", "o   o   o   o"] * 2 +
                                       ["|           |", "o---o---o---o"]))
    path, _ = DijkstraTime([(2, 0)]).route(true_map(maze), (0, 2), "N")
    assert path == [(0, 2), (0, 1), (0, 0), (1, 0), (2, 0)]


def test_generated_mazes_follow_the_rules():
    for seed in range(20):
        maze = generate(seed)
        m = true_map(maze)
        assert m.neighbors_open(*maze.start_pos) == [(0, 14)]
        entrances = [n for g in GOALS for n in m.neighbors_open(*g) if n not in GOALS]
        assert len(entrances) == 1
        full = FloodFill(GOALS)
        assert len(full._flood(m)) == SIZE * SIZE      # every cell can reach the goal


def test_web_routes(monkeypatch):
    import main
    monkeypatch.setattr(main, "_get_race", lambda maze, sensor: {"maze": maze, "sensor": sensor})
    client = TestClient(main.app)
    page = client.get("/compare/").text
    assert "/*CONFIG*/null" not in page and "Generated 17" in page
    file = compare.race_file("UK Minos 2025", "tof")
    assert client.get(f"/compare/races/{file}").json() == {"maze": "UK Minos 2025", "sensor": "tof"}
    assert client.get("/compare/races/nope.json").status_code == 404
    assert json.loads(client.get("/compare/races/benchmark.json").text)[0]["mazes"] == 5
