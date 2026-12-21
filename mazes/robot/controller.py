"""
Competition-style controller for the MicroMouse.

Phases:
  1. EXPLORE (runs 1-5): Flood fill on discovered walls to reach goal,
     return to start, repeat. Each run refines the known map.
  2. SPEED RUN (run 6): A* on final known map for optimal path.

The mouse only "knows" walls it has sensed. Internal map starts empty
(no walls assumed) and is populated as IR/ToF readings confirm walls.
"""
from __future__ import annotations
from collections import deque
from dataclasses import dataclass, field
from math import pi, atan2, cos, sin, hypot
from typing import List, Optional, Set, Tuple
import heapq

from mazes.parsers.ascii_parser import MazeStructure, MazeCell
from mazes.robot.mouse import MicroMouse, SensorReading


# ---------- Internal map (what the robot "knows") ----------

class KnownMap:
    """
    Robot's internal belief of the maze.
    Starts with NO walls known; walls are added as they're sensed.
    Border walls are pre-populated (robot knows it's bounded).
    """
    def __init__(self, width: int, height: int):
        self.width = width
        self.height = height
        # Two bool grids: walls on the North and West edges of each cell.
        # South/East are derived from the neighbour's wall.
        self.north = [[False] * width for _ in range(height)]
        self.west  = [[False] * width for _ in range(height)]
        # Outer border
        for x in range(width):
            self.north[0][x] = True
            self._set_south(x, height - 1, True)
        for y in range(height):
            self.west[y][0] = True
            self._set_east(width - 1, y, True)

    def _set_south(self, x: int, y: int, v: bool) -> None:
        if y + 1 < self.height:
            self.north[y + 1][x] = v
        # else: outer border — no storage needed (implied)

    def _set_east(self, x: int, y: int, v: bool) -> None:
        if x + 1 < self.width:
            self.west[y][x + 1] = v

    def wall_north(self, x: int, y: int) -> bool:
        return self.north[y][x] if 0 <= y < self.height else True

    def wall_south(self, x: int, y: int) -> bool:
        return self.north[y + 1][x] if y + 1 < self.height else True

    def wall_west(self, x: int, y: int) -> bool:
        return self.west[y][x] if 0 <= x < self.width else True

    def wall_east(self, x: int, y: int) -> bool:
        return self.west[y][x + 1] if x + 1 < self.width else True

    def set_wall(self, x: int, y: int, direction: str, present: bool) -> None:
        """direction in {'N','S','E','W'}. Sets wall on both sides."""
        if direction == 'N': self.north[y][x] = present
        elif direction == 'S': self._set_south(x, y, present)
        elif direction == 'W': self.west[y][x] = present
        elif direction == 'E': self._set_east(x, y, present)

    def neighbors_open(self, x: int, y: int) -> List[Tuple[int, int]]:
        """Neighboring cells reachable from (x,y) given known walls."""
        out = []
        if not self.wall_north(x, y) and y > 0: out.append((x, y - 1))
        if not self.wall_south(x, y) and y + 1 < self.height: out.append((x, y + 1))
        if not self.wall_west(x, y) and x > 0: out.append((x - 1, y))
        if not self.wall_east(x, y) and x + 1 < self.width: out.append((x + 1, y))
        return out


# ---------- Flood fill ----------

def flood_fill(kmap: KnownMap, goals: List[Tuple[int, int]]) -> List[List[int]]:
    """
    BFS distance field from goals outward through known-open neighbors.
    Returns width×height grid of step counts (INF if unreachable).
    """
    INF = 10 ** 9
    dist = [[INF] * kmap.width for _ in range(kmap.height)]
    q: deque = deque()
    for gx, gy in goals:
        dist[gy][gx] = 0
        q.append((gx, gy))
    while q:
        x, y = q.popleft()
        for nx, ny in kmap.neighbors_open(x, y):
            if dist[ny][nx] > dist[y][x] + 1:
                dist[ny][nx] = dist[y][x] + 1
                q.append((nx, ny))
    return dist


def astar(kmap: KnownMap, start: Tuple[int, int], goals: List[Tuple[int, int]]) -> List[Tuple[int, int]]:
    """A* on known map. Returns path including start and goal."""
    def h(p):
        return min(abs(p[0] - g[0]) + abs(p[1] - g[1]) for g in goals)
    frontier: List[Tuple[int, int, Tuple[int, int]]] = [(h(start), 0, start)]
    came: dict = {start: None}
    cost: dict = {start: 0}
    while frontier:
        _, g, cur = heapq.heappop(frontier)
        if cur in goals:
            path = []
            while cur is not None:
                path.append(cur)
                cur = came[cur]
            return list(reversed(path))
        for nxt in kmap.neighbors_open(*cur):
            ng = g + 1
            if nxt not in cost or ng < cost[nxt]:
                cost[nxt] = ng
                heapq.heappush(frontier, (ng + h(nxt), ng, nxt))
                came[nxt] = cur
    return []


# ---------- Run metrics ----------

@dataclass
class RunMetrics:
    run: int
    phase: str          # "explore" | "speed"
    steps: int = 0
    collisions: int = 0
    cells_discovered: int = 0
    duration_s: float = 0.0
    reached_goal: bool = False


# ---------- The controller ----------

class CompetitionController:
    """
    Smooth kinematic cell-to-cell navigation using flood fill (exploration)
    then A* (speed run).

    The controller maintains a target cell; issues (v, omega) commands to
    rotate toward it, then drive to it. When within arrival radius, picks
    the next target from the planned path.
    """

    # Motion tunables
    CRUISE_SPEED = 0.9           # cells/sec when going straight
    EXPLORE_SPEED = 0.7          # slightly slower during exploration
    TURN_GAIN = 4.0              # P-gain for heading error → omega
    MAX_OMEGA = 3.5              # rad/sec cap
    ARRIVAL_RADIUS = 0.06        # cells — "reached" the target
    HEADING_TOL = 0.05           # rad — turn in place until this close
    LATERAL_GAIN = 2.0           # rad per cell of sideways offset
    MAX_LATERAL_STEER = 0.08     # rad — keeps heading near cardinal

    # Wall sensing. A reading is used only when the mouse is within
    # SENSE_RADIUS of the cell centre and within SENSE_HEADING_TOL of a
    # cardinal heading. A wall is present if the ray stops within
    # WALL_MARGIN of the edge of the current cell.
    SENSE_RADIUS = 0.2           # cells
    SENSE_HEADING_TOL = 0.1      # rad
    WALL_MARGIN = 0.1            # cells

    # Competition config
    MAX_EXPLORE_RUNS = 5

    def __init__(self, mouse: MicroMouse):
        self.mouse = mouse
        self.maze = mouse.maze
        self.start_cell = mouse.maze.start_pos or (0, mouse.maze.height - 1)
        self.goals = list(mouse.maze.goal_positions) or [
            (mouse.maze.width // 2, mouse.maze.height // 2)
        ]
        self.kmap = KnownMap(self.maze.width, self.maze.height)

        self.run_number = 1
        self.phase = "explore"       # "explore" | "speed" | "done"
        self.going_home = False      # within a run, heading back to start
        self.metrics: List[RunMetrics] = []
        self._current_metric = RunMetrics(run=1, phase="explore")

        self.plan: List[Tuple[int, int]] = []
        self.plan_idx = 0
        self._replan_needed = True
        self._visited_cells: Set[Tuple[int, int]] = set()
        self._last_collision_count = 0
        self._leg: Optional[Tuple[Tuple[int, int], float, float]] = None

    # ---- Main tick ----

    def update(self, reading: SensorReading, dt: float) -> None:
        # Update metrics
        self._current_metric.duration_s += dt
        if self.mouse.collision_count > self._last_collision_count:
            self._current_metric.collisions += 1
            self._last_collision_count = self.mouse.collision_count

        if self.phase == "done":
            self.mouse.set_velocity(0.0, 0.0)
            return

        # 1. Sense walls around current cell and update known map
        cur_cell = self._current_cell()
        self._visited_cells.add(cur_cell)
        self._update_map_from_sensors(cur_cell, reading)

        # 2. A newly sensed wall blocks the way to the next cell: replan now
        #    from where we are. (Previously the replan flag was only read after
        #    arriving at the target, which a blocked target never allows, so
        #    the mouse stopped forever.)
        target = self._current_target()
        if self._replan_needed and target is not None and not self._at_cell(target):
            self._replan(cur_cell)
            target = self._current_target()

        # 3. Check arrival at target
        if target is None or self._at_cell(target):
            if self._check_run_transitions(cur_cell):
                return
            self._advance_or_replan(cur_cell)
            target = self._current_target()
            if target is None:
                self.mouse.set_velocity(0.0, 0.0)
                return

        # 4. Drive toward target with smooth kinematic control
        self._drive_to(target)

    # ---- Mapping ----

    def _update_map_from_sensors(self, cell: Tuple[int, int], r: SensorReading) -> None:
        """
        Update the known map from the three distance sensors.

        Readings are only trusted when the mouse is near the cell centre AND
        its heading is close to a cardinal direction. While turning in place
        the rays point diagonally and hit walls of neighbouring cells, which
        used to make walls flicker on and off in the map and send the planner
        back and forth between two cells.

        Instead of a fixed threshold, each ray is compared with the distance
        from the mouse to the edge of its own cell in that direction, so being
        a little off-centre doesn't turn a real wall into "open".
        """
        x, y, theta = self.mouse.state.x, self.mouse.state.y, self.mouse.state.theta
        cx, cy = cell[0] + 0.5, cell[1] + 0.5
        if hypot(cx - x, cy - y) > self.SENSE_RADIUS:
            return  # too far off-centre, reading is unreliable

        heading = reading_dir(theta)
        heading_err = abs(_wrap(theta - _DIR_ANGLE[heading]))
        if heading_err > self.SENSE_HEADING_TOL:
            return  # mid-turn: rays are diagonal

        checks = [
            (heading,                     r.dist_front),
            (reading_dir(theta - pi / 2), r.dist_left),
            (reading_dir(theta + pi / 2), r.dist_right),
        ]
        for direction, distance in checks:
            edge = _edge_distance(cell, x, y, direction) / cos(heading_err)
            has_wall = distance < edge + self.WALL_MARGIN
            self.kmap.set_wall(cell[0], cell[1], direction, has_wall)

    # ---- Run lifecycle ----

    def _check_run_transitions(self, cur_cell: Tuple[int, int]) -> bool:
        """Handle arrival at goal or start. Returns True if velocity already set."""
        if self.phase == "explore":
            if not self.going_home and cur_cell in self.goals:
                self._current_metric.reached_goal = True
                self.going_home = True
                self._replan_needed = True
                return False
            if self.going_home and cur_cell == self.start_cell:
                self._finalize_run()
                return self._start_next_run()
        elif self.phase == "speed":
            if cur_cell in self.goals:
                self._current_metric.reached_goal = True
                self._finalize_run()
                self.phase = "done"
                self.mouse.set_velocity(0.0, 0.0)
                return True
        return False

    def _finalize_run(self) -> None:
        self._current_metric.steps = len(self.mouse.path)
        self._current_metric.cells_discovered = len(self._visited_cells)
        self.metrics.append(self._current_metric)
        print(f"[Run {self._current_metric.run} / {self._current_metric.phase}] "
              f"goal={self._current_metric.reached_goal} "
              f"dur={self._current_metric.duration_s:.1f}s "
              f"collisions={self._current_metric.collisions} "
              f"cells={self._current_metric.cells_discovered}")

    def _start_next_run(self) -> bool:
        if self.run_number >= self.MAX_EXPLORE_RUNS:
            self.phase = "speed"
            self.run_number += 1
            self._current_metric = RunMetrics(run=self.run_number, phase="speed")
        else:
            self.run_number += 1
            self._current_metric = RunMetrics(run=self.run_number, phase="explore")
        self.going_home = False
        self._replan_needed = True
        # Teleport back to start (resets pose for next run)
        self._reset_pose_to_start()
        self.mouse.set_velocity(0.0, 0.0)
        return True

    def _reset_pose_to_start(self) -> None:
        sx, sy = self.start_cell
        self.mouse.state.x = sx + 0.5
        self.mouse.state.y = sy + 0.5
        self.mouse.state.theta = -pi / 2
        self.mouse.state.v = 0.0
        self.mouse.state.omega = 0.0

    # ---- Planning ----

    def _advance_or_replan(self, cur_cell: Tuple[int, int]) -> None:
        # Advance pointer if we just reached plan[plan_idx]
        if self.plan and self.plan_idx < len(self.plan) and self.plan[self.plan_idx] == cur_cell:
            self.plan_idx += 1
        # While exploring, the map changes as we go, so re-run flood fill at
        # every cell (cheap on a 16x16 grid). Otherwise only when needed.
        if self._replan_needed or self.phase == "explore" or self.plan_idx >= len(self.plan):
            self._replan(cur_cell)

    def _replan(self, cur_cell: Tuple[int, int]) -> None:
        target_cells = [self.start_cell] if self.going_home else self.goals
        if self.phase == "speed":
            self.plan = astar(self.kmap, cur_cell, target_cells)
        else:
            # Flood fill: pick neighbor with lowest distance-to-goal
            dist = flood_fill(self.kmap, target_cells)
            self.plan = self._gradient_descent_path(cur_cell, dist)
        # Skip the current cell, unless we are off its centre (replanning
        # mid-move): then go back to the centre first so we turn in place
        # instead of cutting diagonally towards a wall.
        if len(self.plan) > 1 and self._at_cell(cur_cell):
            self.plan_idx = 1
        else:
            self.plan_idx = 0
        self._replan_needed = False

    def _gradient_descent_path(self, start: Tuple[int, int], dist: List[List[int]]) -> List[Tuple[int, int]]:
        path = [start]
        cur = start
        seen = {start}
        for _ in range(self.maze.width * self.maze.height):
            x, y = cur
            best = None
            best_d = dist[y][x]
            for nx, ny in self.kmap.neighbors_open(x, y):
                if (nx, ny) in seen:
                    continue
                if dist[ny][nx] < best_d:
                    best_d = dist[ny][nx]
                    best = (nx, ny)
            if best is None:
                break
            path.append(best)
            seen.add(best)
            cur = best
            if best_d == 0:
                break
        return path

    # ---- Motion control ----

    def _current_target(self) -> Optional[Tuple[int, int]]:
        if not self.plan or self.plan_idx >= len(self.plan):
            return None
        return self.plan[self.plan_idx]

    def _drive_to(self, target: Tuple[int, int]) -> None:
        cur = self._current_cell()

        # Safety: is the target actually reachable from current cell per known map?
        if target not in self.kmap.neighbors_open(*cur) and target != cur:
            # Wall discovered between here and target — stop and replan
            self._replan_needed = True
            self.mouse.set_velocity(0.0, 0.0)
            return

        s = self.mouse.state
        tx, ty = target[0] + 0.5, target[1] + 0.5
        cruise = self.CRUISE_SPEED if self.phase == "speed" else self.EXPLORE_SPEED

        if target == cur:
            # Short hop back to the centre of the cell we're in.
            self._leg = None
            desired = atan2(ty - s.y, tx - s.x)
            err = _wrap(desired - s.theta)
            v = 0.0 if abs(err) > self.HEADING_TOL else 0.5 * cruise * cos(err)
            omega = max(-self.MAX_OMEGA, min(self.MAX_OMEGA, self.TURN_GAIN * err))
            self.mouse.set_velocity(v, omega)
            return

        # Neighbour cell: drive along the grid line through the centres, so the
        # heading stays square to the walls and the sensors read cleanly.
        # Turn in place to the cardinal heading first, then drive straight,
        # steering gently back onto the line if we're off to one side.
        axis = atan2(ty - (cur[1] + 0.5), tx - (cur[0] + 0.5))
        ux, uy = cos(axis), sin(axis)
        self._leg = (target, ux, uy)
        lateral = ux * (s.y - ty) - uy * (s.x - tx)   # + = right of the line
        correction = max(-self.MAX_LATERAL_STEER,
                         min(self.MAX_LATERAL_STEER, self.LATERAL_GAIN * lateral))
        desired = axis - correction

        if abs(_wrap(axis - s.theta)) > self.HEADING_TOL:
            v = 0.0
            err = _wrap(axis - s.theta)
        else:
            v = cruise
            err = _wrap(desired - s.theta)
        omega = max(-self.MAX_OMEGA, min(self.MAX_OMEGA, self.TURN_GAIN * err))
        self.mouse.set_velocity(v, omega)

    def _current_cell(self) -> Tuple[int, int]:
        return int(self.mouse.state.x), int(self.mouse.state.y)

    def _at_cell(self, cell: Tuple[int, int]) -> bool:
        cx = cell[0] + 0.5
        cy = cell[1] + 0.5
        x, y = self.mouse.state.x, self.mouse.state.y
        if hypot(cx - x, cy - y) < self.ARRIVAL_RADIUS:
            return True
        # Driving a straight leg into this cell: count it as reached once we
        # are at (or just past) the centre line, even if slightly off to the side.
        if self._leg is not None and self._leg[0] == cell and self._current_cell() == cell:
            _, ux, uy = self._leg
            return (cx - x) * ux + (cy - y) * uy <= 0.0
        return False

    # ---- Status (for UI) ----

    @property
    def status(self) -> dict:
        return {
            "phase": self.phase,
            "run": self.run_number,
            "going_home": self.going_home,
            "plan_length": len(self.plan),
            "plan_idx": self.plan_idx,
            "cells_known": len(self._visited_cells),
            "metrics": [m.__dict__ for m in self.metrics],
        }


# ---------- helpers ----------

def _wrap(a: float) -> float:
    return (a + pi) % (2 * pi) - pi


_DIR_ANGLE = {'E': 0.0, 'S': pi / 2, 'W': pi, 'N': -pi / 2}


def _edge_distance(cell: Tuple[int, int], x: float, y: float, direction: str) -> float:
    """Distance from (x, y) to the edge of `cell` on the given side."""
    if direction == 'N': return y - cell[1]
    if direction == 'S': return cell[1] + 1 - y
    if direction == 'W': return x - cell[0]
    return cell[0] + 1 - x


def reading_dir(theta: float) -> str:
    """Snap a heading to cardinal direction {'N','E','S','W'}."""
    t = _wrap(theta)
    # N = -pi/2, E = 0, S = pi/2, W = pi
    if abs(t - 0) < pi / 4: return 'E'
    if abs(t - pi / 2) < pi / 4: return 'S'
    if abs(t + pi / 2) < pi / 4: return 'N'
    return 'W'