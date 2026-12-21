"""
Controller that drives the simulated mouse with any planner.

Phases: search (start to goal, walls unknown) -> return (goal to start, still
mapping) -> speed (fastest route using only edges identified as open).

Motion control is inherited from CompetitionController, so every method drives
the same way. Pose is the simulator's true pose: wheel slip and drift are not
modelled here.
"""
from __future__ import annotations
from math import cos, hypot, sin
from typing import List, Optional

from mazes.race.belief_map import (OPEN, ORDER, STEP, UNKNOWN, WALL,
                                   BeliefMap, Cell, direction_to)
from mazes.race.planners import DijkstraTime, Planner
from mazes.robot.controller import (_DIR_ANGLE, CompetitionController,
                                    _edge_distance, _wrap, reading_dir)
from mazes.robot.mouse import MicroMouse, SensorReading


class Explorer(CompetitionController):
    MATCH = 0.3        # a reading this close to an edge is a hit on that edge
    MAX_DRIFT = 0.35   # sideways error beyond which a beam may be in the next lane
    MAX_WAIT = 0.5     # seconds to stand still for undecided walls

    def __init__(self, mouse: MicroMouse, planner_class, sensor_range: float):
        super().__init__(mouse)
        self.kmap = BeliefMap(self.maze.width, self.maze.height)
        self.planner_class = planner_class
        self.planner: Planner = planner_class(self.goals)
        self.sensor_range = sensor_range
        self.phase = "search"
        self.target: Optional[Cell] = None
        self.route: List[Cell] = []
        self.t = 0.0
        self._waited = 0.0
        self._recentre = False
        self._moving = False

        # Everything below is logging for the plots.
        self.times = {}                                    # phase -> end time
        self.spent = {"drive": 0.0, "turn": 0.0, "sense": 0.0}   # search phase
        self.samples = {"used": 0, "new": 0, "rejected": 0}      # search phase
        self.keyframes = []       # [t, x, y, theta] for replay
        self.wall_events = []     # [t, x, y, direction, state]
        self.decisions = []       # [t, x, y, work], search phase
        self._keyframe()

    # ---- main tick ----

    def update(self, reading: SensorReading, dt: float) -> None:
        self.t += dt
        if self.phase in ("done", "failed"):
            return self.mouse.set_velocity(0.0, 0.0)
        cell = self._current_cell()
        if reading.fresh:
            self._sense(cell, reading)

        # A wall turned up between us and the target: go back to the centre.
        if self.target not in (None, cell) and \
                self.kmap.state(cell, direction_to(cell, self.target)) == WALL:
            self.target, self._recentre = cell, True

        waiting = False
        if self.target is None or self._at_cell(self.target):
            if self.target is not None and not self._recentre:
                self._arrived(cell)
                if self.phase in ("done", "failed"):
                    return self.mouse.set_velocity(0.0, 0.0)
            self.target, self._recentre = None, False
            waiting = self._undecided(cell) and self._waited < self.MAX_WAIT
            if waiting:
                self._waited += dt
                self.mouse.set_velocity(0.0, 0.0)
            else:
                self._waited = 0.0
                self._choose_next(cell)
        if self.target is not None:
            waiting = self._go(cell)
        self._log_motion(dt, waiting)

    def _go(self, cell: Cell) -> bool:
        """Drive to the target. Returns True if held back by an undecided wall."""
        self._drive_to(self.target)
        s = self.mouse.state
        if self.target != cell and s.v > 0 and \
                self.kmap.state(cell, direction_to(cell, self.target)) == UNKNOWN:
            self.mouse.set_velocity(0.0, s.omega)
            return True
        return False

    # ---- sensing ----

    def _sense(self, cell: Cell, r: SensorReading) -> None:
        """Turn three distances into votes on the edges each beam crossed."""
        s = self.mouse.state
        heading = reading_dir(s.theta)
        skew = abs(_wrap(s.theta - _DIR_ANGLE[heading]))
        usable = (skew <= self.SENSE_HEADING_TOL and
                  hypot(cell[0] + .5 - s.x, cell[1] + .5 - s.y) <= self.SENSE_RADIUS)
        search = self.phase == "search"
        if not usable:                      # mid-turn or between cells
            self.samples["rejected"] += search
            return
        self.samples["used"] += search

        i, changed = ORDER.index(heading), 0
        for d, dist in ((heading, r.dist_front), (ORDER[i - 1], r.dist_left),
                        (ORDER[(i + 1) % 4], r.dist_right)):
            edge = _edge_distance(cell, s.x, s.y, d) / cos(skew)
            offset = abs(s.y - cell[1] - .5 if d in "EW" else s.x - cell[0] - .5)
            c = cell
            # Walk outwards: every edge the beam passed is open, the one it
            # stopped at is a wall.
            while (edge <= self.sensor_range and not self.kmap.is_border(c, d)
                   and offset + sin(skew) * edge <= self.MAX_DRIFT):
                if dist < edge - self.MATCH:
                    break                   # stopped mid-cell: bad sample
                wall = dist <= edge + self.MATCH
                changed += self._record(self.kmap.vote(c, d, wall), c, d)
                # Look past an edge only once it is confirmed open. Otherwise
                # each missed wall also votes "open" on everything behind it.
                if wall or self.kmap.state(c, d) != OPEN:
                    break
                c = (c[0] + STEP[d][0], c[1] + STEP[d][1])
                edge += 1 / cos(skew)
        self.samples["new"] += search and changed > 0

    def _record(self, changed: bool, c: Cell, d: str) -> bool:
        if changed:
            self.wall_events.append([round(self.t, 2), *c, d, self.kmap.state(c, d)])
        return changed

    def _undecided(self, cell: Cell) -> bool:
        i = ORDER.index(reading_dir(self.mouse.state.theta))
        return any(self.kmap.state(cell, ORDER[(i + k) % 4]) == UNKNOWN for k in (-1, 0, 1))

    # ---- decisions ----

    def _arrived(self, cell: Cell) -> None:
        self._keyframe()
        if self.phase == "search" and cell in self.goals:
            self._end_phase("return")
            # Methods without a map to plan on go home the known way.
            self.planner = (self.planner_class if self.planner_class.key
                            not in ("dfs", "wall") else KnownWay)([self.start_cell])
        elif self.phase == "return" and cell == self.start_cell:
            self._end_phase("speed")
            self._reset_pose_to_start()
            self._leg = None
            self._keyframe()
        elif self.phase == "speed" and cell in self.goals:
            self._end_phase("done")

    def _end_phase(self, nxt: str) -> None:
        self.times[self.phase] = round(self.t, 2)
        self.phase = nxt

    def _choose_next(self, cell: Cell) -> None:
        heading = reading_dir(self.mouse.state.theta)
        if self.phase == "speed":
            route, _ = DijkstraTime(self.goals, self.CRUISE_SPEED).route(
                self.kmap.confirmed(), cell, heading)
            self.target = route[1] if len(route) > 1 else None
        else:
            self.target = self.planner.next_cell(self.kmap, cell, heading)
            if self.phase == "search":
                self.decisions.append([round(self.t, 2), *cell, self.planner.work])
        if self.target is None:
            self.phase = "failed"           # gave up: no end time is recorded
            self.mouse.set_velocity(0.0, 0.0)

    def after_step(self, before: Cell) -> None:
        """Called after the physics step: note the edge we just drove through."""
        now = self._current_cell()
        if now != before:
            d = direction_to(before, now)
            self._record(self.kmap.mark_passed(before, d), before, d)

    # ---- logging ----

    def _log_motion(self, dt: float, waiting: bool) -> None:
        moving = self.mouse.state.v != 0
        if self.phase == "search":
            self.spent["sense" if waiting else "drive" if moving else "turn"] += dt
        if moving != self._moving:
            self._keyframe()
        self._moving = moving

    def _keyframe(self) -> None:
        s = self.mouse.state
        self.keyframes.append([round(self.t, 2), round(s.x, 2), round(s.y, 2),
                               round(s.theta, 2)])


class KnownWay(DijkstraTime):
    """Return trip for methods that don't plan: fastest route over confirmed edges."""
    key = "known"

    def next_cell(self, kmap, cell, heading):
        path, _ = self.route(kmap.confirmed(), cell, heading)
        return path[1] if len(path) > 1 else None
