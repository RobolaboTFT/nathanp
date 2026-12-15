"""Runs a moving formation (core/formation.py) on the robots: picks the robots, checks the path,
sends the targets at every tick, stops everything if a robot stays lost.

No Tkinter and no MQTT client here: the orchestrator (main.py) gives the positions, the time, and a
send(robot_id, param, payload) function. Commands sent:
  Nemo{i}/state       = POSITION at the start, STOP at the end (stop() or a robot lost too long)
  Nemo{i}/desired_pos = "x,y" at every tick (firmware: does not reset the controllers on small moves)
"""
import dataclasses
import logging
import math
from typing import Callable, Dict, List, Optional, Sequence, Tuple

from core.formation import (FormationController, FormationParams, FormationStatus, Phase, Point,
                            check_path, make_template)
from core.robot import ControlState

logger = logging.getLogger("formation")

POSITION_STALE_S = 1.0   # a position older than this counts as "not detected"
LOST_STOP_S = 3.0        # a robot not detected for this long during a run stops the whole formation


class FormationRunner:
    def __init__(self, send: Callable[[int, str, object], None],
                 pool: Tuple[float, float, float, float],
                 walls: Sequence[Tuple[float, float, float, float]] = (),
                 margin: float = 30.0, params: Optional[FormationParams] = None):
        self.send = send
        self.pool, self.walls, self.margin = pool, list(walls), margin
        self.params = params or FormationParams()
        self.ctrl: Optional[FormationController] = None
        self.robot_ids: List[int] = []
        self.shape = ""
        self.spacing = 0.0
        self.status: Optional[FormationStatus] = None
        self.stop_reason = ""
        self._last_tick: Optional[float] = None
        self._lost_since: Dict[int, float] = {}
        self.lenient = self.params.lenient

    def set_lenient(self, lenient: bool):
        """Lenient assembly (see FormationParams.lenient), for the next runs and the one in progress."""
        self.lenient = bool(lenient)
        if self.ctrl is not None:
            self.ctrl.lenient = self.lenient
        logger.info(f"Formation: {'lenient' if self.lenient else 'strict'} assembly")

    @property
    def running(self) -> bool:
        return self.ctrl is not None

    def start(self, shape: str, spacing: float, end: Point, positions: Dict[int, Point],
              start: Optional[Point] = None, orientation_deg: Optional[float] = None,
              v_max: Optional[float] = None) -> List[str]:
        """Starts a run with the robots of `positions` (the detected ones). Returns the problems
        ([] = started). start: the centroid of the robots if None. orientation_deg: forward of the
        shape, the travel direction if None. v_max: top speed of the center for this run (px/s)."""
        if self.running:
            self.stop("restarted")
        if not positions:
            return ["no robot detected"]
        ids = sorted(positions)
        if start is None:
            start = (sum(positions[r][0] for r in ids) / len(ids), sum(positions[r][1] for r in ids) / len(ids))
        if orientation_deg is None:
            dx, dy = end[0] - start[0], end[1] - start[1]
            # video y points down: counterclockwise angle on the video
            orientation_deg = math.degrees(math.atan2(-dy, dx)) if math.hypot(dx, dy) > 1e-9 else 0.0
        try:
            template = make_template(shape, len(ids), spacing)
        except ValueError as e:
            return [str(e)]
        problems = check_path(template, start, end, orientation_deg, self.pool, self.walls, self.margin)
        if problems:
            return problems
        params = dataclasses.replace(self.params, lenient=self.lenient)
        if v_max is not None:
            params = dataclasses.replace(params, v_max=float(v_max))
        if params.v_max <= 0:
            return ["the speed must be positive"]
        self.ctrl = FormationController(template, start, end, orientation_deg,
                                        {r: positions[r] for r in ids}, params)
        self.robot_ids, self.shape, self.spacing = ids, shape, spacing
        self.status, self.stop_reason = None, ""
        self._last_tick, self._lost_since = None, {}
        for r in ids:
            self.send(r, "state", float(ControlState.POSITION.value))
        logger.info(f"Formation {shape} x{len(ids)} (spacing {spacing:.0f}) from "
                    f"({start[0]:.0f}, {start[1]:.0f}) to ({end[0]:.0f}, {end[1]:.0f}), "
                    f"facing {orientation_deg + 0.0:.0f}°, places {self.ctrl.assignment}")
        return []

    def tick(self, positions: Dict[int, Optional[Point]], now: float) -> Optional[FormationStatus]:
        """One control step. positions: robot_id -> (x, y), or None if not detected recently."""
        if not self.running:
            return None
        dt = 0.0 if self._last_tick is None else max(0.0, now - self._last_tick)
        self._last_tick = now
        for r in self.robot_ids:
            if positions.get(r) is None:
                self._lost_since.setdefault(r, now)
            else:
                self._lost_since.pop(r, None)
        lost_too_long = [r for r, t in self._lost_since.items() if now - t >= LOST_STOP_S]
        if lost_too_long:
            self.stop("lost " + ", ".join(f"Nemo{r}" for r in sorted(lost_too_long)))
            return self.status
        before = self.ctrl.phase
        self.status = self.ctrl.step({r: positions.get(r) for r in self.robot_ids}, dt)
        if self.status.phase != before:
            logger.info(f"Formation: {before.value} -> {self.status.phase.value}")
        for r, (x, y) in self.status.targets.items():
            self.send(r, "desired_pos", f"{x:.1f},{y:.1f}")
        return self.status

    def stop(self, reason: str = "stopped", keep: Sequence[int] = ()):
        """Ends the run and stops the robots of the formation, except those of `keep` (put in
        another mode from the interface: their new mode is left alone)."""
        if not self.running:
            return
        for r in self.robot_ids:
            if r not in keep:
                self.send(r, "state", float(ControlState.STOP.value))
        self.ctrl, self.stop_reason = None, reason
        logger.info(f"Formation ended: {reason}")

    def view(self) -> dict:
        """What the interface shows: the run in progress (phase, targets...) or how the last one ended."""
        if not self.running:
            return {"running": False, "stop_reason": self.stop_reason}
        st, c = self.status, self.ctrl
        view = {"running": True, "shape": self.shape, "robots": list(self.robot_ids),
                "start": c.start, "end": c.end, "orientation": c.orientation_deg,
                "offsets": dict(c.offsets)}
        if st is not None:
            view.update(lenient=c.lenient, phase=st.phase.value, center=st.center, speed=st.speed, progress=st.progress,
                        error=st.error, missing=list(st.missing), targets=dict(st.targets))
        else:
            view.update(lenient=c.lenient, phase=c.phase.value, center=c.center(), speed=0.0, progress=0.0,
                        error=math.inf, missing=[], targets={})
        return view

    def log_entry(self) -> Optional[dict]:
        """For the trial log (JSON): phase, center, shape error per robot, places. The robot positions are
        already in the log, so the distances between robots can be computed from it."""
        if not self.running or self.status is None:
            return None if not self.stop_reason else {"ended": self.stop_reason}
        st = self.status
        return {
            "shape": self.shape, "spacing": self.spacing, "phase": st.phase.value, "lenient": self.ctrl.lenient,
            "center": [round(st.center[0], 1), round(st.center[1], 1)],
            "speed": round(st.speed, 2), "progress": round(st.progress, 3),
            "error": None if math.isinf(st.error) else round(st.error, 1),
            "errors": {str(r): round(e, 1) for r, e in st.errors.items()},
            "missing": st.missing,
            "assignment": {str(r): j for r, j in self.ctrl.assignment.items()},
        }
