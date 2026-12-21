"""
What the robot believes about the walls.

Every edge between two cells has a small vote counter. A sensor sample adds +1
("wall") or -1 ("open"). The edge counts as identified once one side leads by
CONFIRM votes, so a single bad sample cannot create or remove a wall. One int8
per edge is enough on a microcontroller.
"""
from __future__ import annotations
from typing import List, Tuple

from mazes.robot.controller import KnownMap

Cell = Tuple[int, int]
STEP = {'N': (0, -1), 'E': (1, 0), 'S': (0, 1), 'W': (-1, 0)}
ORDER = "NESW"                       # clockwise, so +1 = right turn

UNKNOWN, OPEN, WALL = 0, 1, 2


def direction_to(a: Cell, b: Cell) -> str:
    return next(d for d, (dx, dy) in STEP.items() if (a[0] + dx, a[1] + dy) == b)


class BeliefMap(KnownMap):
    """
    KnownMap whose walls come from votes.

    The inherited view (`neighbors_open`) is optimistic: an unidentified edge
    counts as open, so planners head for the goal through unexplored cells.
    `confirmed()` gives the cautious view used for the speed run.
    """
    CONFIRM = 3
    LIMIT = 10

    def __init__(self, width: int, height: int):
        super().__init__(width, height)
        self.votes = {}
        self.states = {}
        self.changed: List[Cell] = []   # cells next to an edge that opened/closed

    def _edge(self, cell: Cell, d: str):
        """One key per physical edge: always stored as a North or West side."""
        x, y = cell
        if d == 'S': return x, y + 1, 'N'
        if d == 'E': return x + 1, y, 'W'
        return x, y, d

    def is_border(self, cell: Cell, d: str) -> bool:
        x, y = cell[0] + STEP[d][0], cell[1] + STEP[d][1]
        return not (0 <= x < self.width and 0 <= y < self.height)

    def state(self, cell: Cell, d: str) -> int:
        if self.is_border(cell, d):
            return WALL
        return self.states.get(self._edge(cell, d), UNKNOWN)

    def vote(self, cell: Cell, d: str, wall: bool) -> bool:
        """Add one sample. Returns True if the edge's state changed."""
        if self.is_border(cell, d):
            return False
        e = self._edge(cell, d)
        v = self.votes.get(e, 0) + (1 if wall else -1)
        return self._store(cell, d, max(-self.LIMIT, min(self.LIMIT, v)))

    def mark_passed(self, cell: Cell, d: str) -> bool:
        """The mouse just drove through this edge, so it is certainly open."""
        return self._store(cell, d, -self.LIMIT)

    def _store(self, cell: Cell, d: str, votes: int) -> bool:
        e = self._edge(cell, d)
        self.votes[e] = votes
        old = self.states.get(e, UNKNOWN)
        new = WALL if votes >= self.CONFIRM else OPEN if votes <= -self.CONFIRM else old
        if new == old:
            return False
        self.states[e] = new
        if (new == WALL) != (old == WALL):
            self.set_wall(cell[0], cell[1], d, new == WALL)
            self.changed += [cell, (cell[0] + STEP[d][0], cell[1] + STEP[d][1])]
        return True

    def confirmed(self) -> KnownMap:
        """Cautious copy: anything not identified as open is a wall."""
        m = KnownMap(self.width, self.height)
        for y in range(self.height):
            for x in range(self.width):
                for d in "NW":
                    m.set_wall(x, y, d, self.state((x, y), d) != OPEN)
        return m
