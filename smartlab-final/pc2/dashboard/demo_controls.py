"""In-memory AMR controls for the dummy dashboard only."""
from math import atan2, degrees, dist
from threading import Lock

from demo_data import ROUTE, demo_snapshot, route_for_cycle, CYCLE

RETURN_SPEED = 10
ARRIVAL_HOLD = 8


class DemoControls:
    def __init__(self, stages, now):
        self.stages = stages
        self.started = now
        self.cycle_offset = 0
        self.paused_at = None
        self.return_route = None
        self.return_started = None
        self.return_duration = 0
        self.lock = Lock()

    def snapshot(self, now):
        with self.lock:
            return self._snapshot(now)

    def command(self, action, now):
        with self.lock:
            run, _, amr = self._snapshot(now)
            if action == "stop" and amr["controls"] == "moving":
                self.paused_at = now
            elif action == "resume" and amr["controls"] == "stopped":
                delay = now - self.paused_at
                if self.return_route is None:
                    self.started += delay
                else:
                    self.return_started += delay
                    self.started += delay
                self.paused_at = None
            elif action == "call" and amr["controls"] == "stopped":
                if self.return_route is not None:
                    self.return_started += now - self.paused_at
                else:
                    route = route_for_cycle(run["id"] - 1)
                    point = tuple(amr["robot"]["point"])
                    if amr["path"]:
                        index = route.index(amr["path"][1])
                        waypoints = tuple(reversed(route[:index]))
                    else:
                        waypoints = tuple(reversed(route[:-1])) if point == route[-1] else (route[0],)
                    self.return_route = (point,) + waypoints
                    self.return_duration = sum(
                        dist(a, b) for a, b in zip(self.return_route, self.return_route[1:])
                    ) / RETURN_SPEED
                    self.started += now - self.paused_at
                    self.return_started = now
                self.paused_at = None
            else:
                return None
            return self._snapshot(now)

    def _snapshot(self, now):
        if (
            self.return_route is not None and self.paused_at is None
            and now - self.return_started >= self.return_duration + ARRIVAL_HOLD
        ):
            self.cycle_offset += int(max(0, self.return_started - self.started) // CYCLE) + 1
            self.started = self.return_started + self.return_duration + ARRIVAL_HOLD
            self.return_route = None
            self.return_started = None
        sample_time = self.paused_at if self.paused_at is not None else now
        run_time = sample_time if self.return_route is None else self.return_started
        run, history, amr = demo_snapshot(self.stages, run_time - self.started, self.cycle_offset)
        if self.return_route is not None:
            self._return_pose(amr, sample_time)
        controls = "idle" if amr.get("returned") else "moving"
        if self.paused_at is not None:
            amr["status"] = "시연 · AMR 정지 확인"
            controls = "stopped"
        amr["controls"] = controls
        return run, history, amr

    def _return_pose(self, amr, now):
        travel = (now - self.return_started) * RETURN_SPEED
        for index, (start, end) in enumerate(zip(self.return_route, self.return_route[1:])):
            length = dist(start, end)
            if travel < length:
                point = [a + (b - a) * travel / length for a, b in zip(start, end)]
                heading = degrees(atan2(end[1] - start[1], end[0] - start[0]))
                amr.update(
                    status="시연 · 채혈·분류실로 복귀 중",
                    robot={"point": point, "heading": heading},
                    path=[point, *self.return_route[index + 1:]], destination="채혈·분류실",
                )
                return
            travel -= length
        amr.update(
            status="시연 · 채혈·분류실 복귀 완료", path=[], destination="채혈·분류실",
            robot={"point": ROUTE[0], "heading": 180}, returned=True,
        )
