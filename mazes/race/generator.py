"""
Seeded random mazes that follow the classic competition layout: 16x16, start in
the bottom-left corner with one way out, a 2x2 goal in the middle with one
entrance, and at least one wall on every other post.

Why they exist: the five competition mazes in data/ are mostly long corridors
with few real choices, so nearly every method drives the same route. These have
more junctions and loops, which is where methods differ.
"""
from __future__ import annotations
from random import Random

from mazes.parsers.ascii_parser import MazeStructure

SIZE = 16
SIDE = {(0, -1): ("north_wall", "south_wall"), (1, 0): ("east_wall", "west_wall"),
        (0, 1): ("south_wall", "north_wall"), (-1, 0): ("west_wall", "east_wall")}


def generate(seed: int, loops: int = 30, wander: float = 0.3) -> MazeStructure:
    """
    loops:  walls removed after carving, each one creating an alternative route
    wander: 0 gives long corridors, 1 gives many short branches
    """
    rng = Random(seed)
    maze = MazeStructure(SIZE, SIZE)
    for row in maze.cells:
        for c in row:
            c.north_wall = c.south_wall = c.east_wall = c.west_wall = True
    mid = SIZE // 2
    maze.start_pos = start = (0, SIZE - 1)
    maze.goal_positions = [(x, y) for y in (mid - 1, mid) for x in (mid - 1, mid)]
    goals = set(maze.goal_positions)

    def set_wall(a, step, present):
        mine, theirs = SIDE[step]
        setattr(maze.get_cell(*a), mine, present)
        setattr(maze.get_cell(a[0] + step[0], a[1] + step[1]), theirs, present)

    def steps(a):
        return [(s, (a[0] + s[0], a[1] + s[1])) for s in SIDE
                if maze.get_cell(a[0] + s[0], a[1] + s[1])]

    # Carve a tree through every cell except the start and goal.
    first = (0, SIZE - 2)
    seen, active = {first, start} | goals, [first]
    while active:
        i = rng.randrange(len(active)) if rng.random() < wander else -1
        fresh = [(s, n) for s, n in steps(active[i]) if n not in seen]
        if not fresh:
            active.pop(i)
            continue
        s, n = rng.choice(fresh)
        set_wall(active[i], s, False)
        seen.add(n)
        active.append(n)

    # One way out of the start, an open goal room, one way into it.
    set_wall(start, (0, -1), False)
    for g in goals:
        for s, n in steps(g):
            if n in goals:
                set_wall(g, s, False)
    g, s = rng.choice([(g, s) for g in sorted(goals) for s, n in steps(g) if n not in goals])
    set_wall(g, s, False)

    # Knock out walls to make loops, leaving every post with a wall.
    def walls_at_post(px, py):          # post at the top-left corner of (px, py)
        nw, se = maze.get_cell(px - 1, py - 1), maze.get_cell(px, py)
        return nw.east_wall + nw.south_wall + se.north_wall + se.west_wall

    inner = [((x, y), s) for y in range(SIZE) for x in range(SIZE)
             for s in ((1, 0), (0, 1)) if maze.get_cell(x + s[0], y + s[1])]
    rng.shuffle(inner)
    for (x, y), s in inner:
        n = (x + s[0], y + s[1])
        if loops == 0:
            break
        if not getattr(maze.get_cell(x, y), SIDE[s][0]) or {(x, y), n} & (goals | {start}):
            continue
        ends = [(x + 1, y), (x + 1, y + 1)] if s == (1, 0) else [(x, y + 1), (x + 1, y + 1)]
        if all(walls_at_post(*p) > 1 for p in ends if 0 < p[0] < SIZE and 0 < p[1] < SIZE):
            set_wall((x, y), s, False)
            loops -= 1
    return maze
