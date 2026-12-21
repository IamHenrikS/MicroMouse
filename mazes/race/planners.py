"""
The solving methods being compared.

Each planner answers one question at every cell: "given the walls identified so
far, which neighbour do I drive to next?" Everything else (motion, sensors, wall
map) is shared, so differences in the result come from the method alone.

`work` is the number of cells (or cell+heading states) processed for the last
decision. It stands in for CPU time on the real mouse, where a planner has to
answer before the mouse reaches the middle of the cell.
"""
from __future__ import annotations
from collections import deque
from math import log
import heapq
from typing import List, Optional

from mazes.race.belief_map import ORDER, STEP, BeliefMap, Cell, direction_to
from mazes.robot.controller import CompetitionController as Motion, KnownMap

INF = 10 ** 9


def turn_seconds(quarter_turns: int) -> float:
    """Time the shared motion controller needs to turn on the spot."""
    if quarter_turns == 0:
        return 0.0
    angle = quarter_turns * 1.5707963
    knee = Motion.MAX_OMEGA / Motion.TURN_GAIN    # below this the turn slows down
    return (angle - knee) / Motion.MAX_OMEGA + log(knee / Motion.HEADING_TOL) / Motion.TURN_GAIN


def quarter_turns(a: str, b: str) -> int:
    n = (ORDER.index(b) - ORDER.index(a)) % 4
    return min(n, 4 - n)


def open_neighbours(kmap: KnownMap, cell: Cell, heading: str) -> List[Cell]:
    """Neighbours not blocked by an identified wall, straight ahead first."""
    return sorted(kmap.neighbors_open(*cell),
                  key=lambda n: quarter_turns(heading, direction_to(cell, n)))


class Planner:
    key = label = summary = ""

    def __init__(self, goals: List[Cell]):
        self.goals = goals
        self.work = 0

    def next_cell(self, kmap: BeliefMap, cell: Cell, heading: str) -> Optional[Cell]:
        """Neighbour to drive to, or None to give up."""
        raise NotImplementedError


class FloodFill(Planner):
    key, label = "flood", "Flood fill"
    summary = "Recomputes every cell's distance to the goal, then steps downhill."

    def next_cell(self, kmap, cell, heading):
        self.dist = self._flood(kmap)
        return self._downhill(kmap, cell, heading)

    def _flood(self, kmap):
        dist = {g: 0 for g in self.goals}
        queue = deque(self.goals)
        self.work = 0
        while queue:
            cur = queue.popleft()
            self.work += 1
            for n in kmap.neighbors_open(*cur):
                if n not in dist:
                    dist[n] = dist[cur] + 1
                    queue.append(n)
        return dist

    def _downhill(self, kmap, cell, heading):
        options = open_neighbours(kmap, cell, heading)
        best = min(options, key=lambda n: self.dist.get(n, INF), default=None)
        return best if best is not None and self.dist.get(best, INF) < INF else None


class ModifiedFloodFill(FloodFill):
    key, label = "modflood", "Modified flood fill"
    summary = "Same distances as flood fill, but only repairs cells affected by new walls."

    def __init__(self, goals):
        super().__init__(goals)
        self.dist = None
        self._seen = 0

    def next_cell(self, kmap, cell, heading):
        if self.dist is None:
            self.dist = self._flood(kmap)
        else:
            self._repair(kmap, kmap.changed[self._seen:])
        self._seen = len(kmap.changed)
        return self._downhill(kmap, cell, heading)

    def _repair(self, kmap, cells):
        """A cell must be 1 + its lowest neighbour. Fix it, then recheck around it."""
        self.work = 0
        limit = kmap.width * kmap.height      # no real distance is this long
        queue = deque(dict.fromkeys(cells))
        queued = set(queue)
        while queue:
            cur = queue.popleft()
            queued.discard(cur)
            self.work += 1
            if cur in self.goals:
                continue
            neighbours = kmap.neighbors_open(*cur)
            want = 1 + min((self.dist.get(n, INF) for n in neighbours), default=INF)
            if want >= limit:
                want = INF                    # walled off
            if want != self.dist.get(cur, INF):
                self.dist[cur] = want
                for n in neighbours:
                    if n not in queued:
                        queue.append(n)
                        queued.add(n)


class DijkstraTime(Planner):
    key, label = "dijkstra", "Dijkstra (time)"
    summary = "Minimises seconds instead of cells: a turn costs time, a straight does not."

    def __init__(self, goals, speed: float = Motion.EXPLORE_SPEED):
        super().__init__(goals)
        self.cell_seconds = 1 / speed
        self.turn_cost = [turn_seconds(n) for n in range(3)]

    def next_cell(self, kmap, cell, heading):
        path, _ = self.route(kmap, cell, heading)
        return path[1] if len(path) > 1 else None

    def route(self, kmap: KnownMap, cell: Cell, heading: str):
        """Fastest route over (cell, heading) states: (cells, seconds)."""
        start = (cell, heading)
        cost, came = {start: 0.0}, {start: None}
        heap = [(0.0, 0, start)]
        done, pushed = set(), 0
        self.work = 0
        while heap:
            c, _, state = heapq.heappop(heap)
            if state in done:
                continue
            done.add(state)
            self.work += 1
            cur, facing = state
            if cur in self.goals:
                path = []
                while state is not None:
                    path.append(state[0])
                    state = came[state]
                return path[::-1], c
            for n in open_neighbours(kmap, cur, facing):
                d = direction_to(cur, n)
                nc = c + self.turn_cost[quarter_turns(facing, d)] + self.cell_seconds
                if nc < cost.get((n, d), INF) - 1e-9:
                    cost[(n, d)], came[(n, d)] = nc, state
                    pushed += 1
                    heapq.heappush(heap, (nc, pushed, (n, d)))
        return [], INF


class AStar(Planner):
    key, label = "astar", "A*"
    summary = "Shortest path in cells, searching towards the goal first."

    def next_cell(self, kmap, cell, heading):
        def h(c):
            return min(abs(c[0] - g[0]) + abs(c[1] - g[1]) for g in self.goals)
        cost, came = {cell: 0}, {cell: None}
        heap = [(h(cell), h(cell), 0, cell)]
        done, pushed = set(), 0
        self.work = 0
        while heap:
            _, _, _, cur = heapq.heappop(heap)
            if cur in done:
                continue
            done.add(cur)
            self.work += 1
            if cur in self.goals:
                while came[cur] not in (cell, None):
                    cur = came[cur]
                return cur
            for n in open_neighbours(kmap, cur, heading):
                if cost[cur] + 1 < cost.get(n, INF):
                    cost[n], came[n] = cost[cur] + 1, cur
                    pushed += 1
                    heapq.heappush(heap, (cost[n] + h(n), h(n), pushed, n))
        return None


class DepthFirst(Planner):
    key, label = "dfs", "Depth-first search"
    summary = "Always tries a new cell, nearest the goal first; backs out of dead ends."

    def __init__(self, goals):
        super().__init__(goals)
        self.visited, self.trail = set(), []

    def next_cell(self, kmap, cell, heading):
        self.work = 1
        self.visited.add(cell)
        fresh = [n for n in open_neighbours(kmap, cell, heading) if n not in self.visited]
        if fresh:
            self.trail.append(cell)
            return min(fresh, key=lambda n: min(
                abs(n[0] - g[0]) + abs(n[1] - g[1]) for g in self.goals))
        return self.trail.pop() if self.trail else None


class WallFollower(Planner):
    key, label = "wall", "Left-wall follower"
    summary = "Keeps its left side to the wall. No map, no plan."

    def __init__(self, goals):
        super().__init__(goals)
        self.seen = set()

    def next_cell(self, kmap, cell, heading):
        self.work = 1
        i = ORDER.index(heading)
        options = kmap.neighbors_open(*cell)
        for turn in (-1, 0, 1, 2):            # left, straight, right, back
            d = ORDER[(i + turn) % 4]
            n = (cell[0] + STEP[d][0], cell[1] + STEP[d][1])
            if n in options:
                # Same cell, same exit as before: it will circle forever.
                if (cell, d) in self.seen:
                    return None
                self.seen.add((cell, d))
                return n
        return None


PLANNERS = {p.key: p for p in
            (FloodFill, ModifiedFloodFill, DijkstraTime, AStar, DepthFirst, WallFollower)}
