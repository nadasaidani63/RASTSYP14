"""Serve the real command-post dashboard on top of the standalone simulation.

    python3 tools/standalone.py            # then open http://127.0.0.1:8081

The command post here is the project's own ``CommandPostState``, ``DemoController``
and FastAPI app; only the inside of the arena and the gateway are simulated.
"""
from __future__ import annotations

import argparse
import threading
import time
import uuid
from pathlib import Path

from living_map_command_post.demo import DemoController, select_target
from living_map_command_post.scenario import validate_positions
from living_map_command_post.state import CommandPostState
from living_map_command_post.watchdog import LOST, RobotWatchdog
from living_map_command_post.web import create_app, serve

from .world import SPEEDS, Simulation, repo_root

TICK_S = 0.1
# Same retry pattern as the ROS command post: 8 s x 5.
MISSION_RETRY_S, MISSION_ATTEMPTS = 8.0, 5
WATCHDOG_TIMEOUT_S = 15.0   # gateway watchdog


class _Proxy:
    """Forward attribute access to whatever object ``getter`` currently returns."""

    def __init__(self, getter) -> None:
        object.__setattr__(self, "_getter", getter)

    def __getattr__(self, name):
        return getattr(self._getter(), name)


class Runtime:
    """One simulation plus the command post that watches it through the link."""

    def __init__(self, root: Path | None = None, speed: str = "normal", time_scale: float = 1.0,
                 events: list[dict] | None = None, mode: str = "guided") -> None:
        self.root = Path(root or repo_root())
        self.time_scale = max(0.1, float(time_scale))
        self.state = CommandPostState()
        self.events = events
        self.sim: Simulation | None = None
        self.demo: DemoController | None = None
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self.reset(mode, speed, events)

    # -- lifecycle ----------------------------------------------------------
    def reset(self, mode: str = "guided", speed: str = "normal", events: list[dict] | None = None) -> None:
        sim = Simulation(self.root, events=events, speed=speed, guided=mode == "guided")
        sim.downlink = self._on_snapshot
        # Fleet and mission priorities come from config/fleet.yaml, as in the ROS node.
        import yaml
        fleet_file = self.root / "config/fleet.yaml"
        fleet_config = (yaml.safe_load(fleet_file.read_text()) or {}) if fleet_file.is_file() else {}
        self.watchdog = RobotWatchdog(WATCHDOG_TIMEOUT_S, clock=lambda: sim.t)
        for robot_id in ("writer", "executor", "firebot"):
            self.watchdog.register(robot_id)
        self.pending_missions: dict[str, dict] = {}
        self.sent_mission_ids: set[str] = set()
        fresh = CommandPostState()
        with self.state._lock:   # the web app holds this object: reset its content in place
            self.state._snapshot = fresh._snapshot
            self.state.received_at = None
        # The controller's timeouts count simulated seconds, so they hold at any time scale.
        demo = DemoController(self.state, self._uplink, mode, clock=lambda: sim.t, speed=speed, min_gas_hazards=sum(
            1 for e in sim.events if e.type == "GAS_HAZARD"), fleet=fleet_config.get("fleet"),
            mission_types=fleet_config.get("mission_types"))
        if mode == "guided":
            demo.note("Guided: the Writer drives the arena video route along the roads between the rooms")
        else:
            demo.note("Autonomous: the Writer explores the arena by frontiers")
        demo.note("STANDALONE SIMULATION: no ROS, Gazebo or Nav2. Robots follow grid paths with ideal localisation; "
                  "the radio mesh, beacons, gateway and satellite link run the project's own models.")
        self.sim, self.demo = sim, demo
        self.events = events

    def _uplink(self, payload: dict) -> None:
        sim = self.sim
        with sim.lock:
            sim.uplink(payload)

    def _on_snapshot(self, payload: dict) -> None:
        """Command-post intake, mirroring CommandPost.on_snapshot in node.py."""
        if self.state.replace(payload):
            for robot_id, robot in payload.get("robots", {}).items():
                if robot.get("comms") == "LIVE":
                    self.watchdog.report(robot_id)
        self._apply_watchdog()

    def _apply_watchdog(self) -> None:
        with self.state._lock:
            robots = self.state._snapshot.get("robots", {})
            for robot_id, health in self.watchdog.check().items():
                if robot_id in robots and health == LOST:
                    robots[robot_id]["comms"] = "COMMUNICATION_LOST"

    def direct_stop(self) -> float:
        """E-STOP fast path: zero velocity to every robot now; returns the time taken in ms."""
        start = time.perf_counter()
        with self.sim.lock:
            self.sim.direct_hold = True
        return (time.perf_counter() - start) * 1000.0

    def step(self, dt: float = TICK_S) -> None:
        sim, demo = self.sim, self.demo
        with sim.lock:
            sim.direct_hold = bool(demo.estop)   # the stream stops when the operator releases
            sim.step(dt)
        self._apply_watchdog()
        demo.tick()
        if demo.estop:
            self.pending_missions.clear()
        for request_id, pending in list(self.pending_missions.items()):
            if sim.t < pending["next_try"]:
                continue
            if pending["attempts"] >= MISSION_ATTEMPTS:
                self.pending_missions.pop(request_id, None)
                continue
            pending["attempts"] += 1
            pending["next_try"] = sim.t + MISSION_RETRY_S
            self._uplink(pending["payload"])

    def start(self) -> None:
        def loop():
            next_at = time.monotonic()
            while not self._stop.is_set():
                self.step(TICK_S)
                next_at += TICK_S / self.time_scale
                delay = next_at - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
                else:
                    next_at = time.monotonic()  # fell behind: do not try to catch up in a burst
        self._thread = threading.Thread(target=loop, daemon=True, name="living_map_standalone")
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()

    # -- web callbacks -------------------------------------------------------
    def request_mission(self, payload: dict) -> bool:
        payload = dict(payload)
        payload.setdefault("request_id", uuid.uuid4().hex)
        if payload["request_id"] in self.sent_mission_ids:
            return True
        if not payload.get("target_beacon_id"):
            target = select_target(self.state.snapshot(), int(payload.get("target_type", 1)),
                                   int(payload.get("mission_id", 1)))
            if target is None:
                raise ValueError("No live memory of the requested type to target")
            payload["target_beacon_id"] = int(target["beacon_id"])
        payload.pop("target_type", None)
        self._uplink(payload)
        self.sent_mission_ids.add(payload["request_id"])
        self.pending_missions[payload["request_id"]] = {"payload": payload, "attempts": 1,
                                                        "next_try": self.sim.t + MISSION_RETRY_S}
        self.state.mark_mission_sent(int(payload.get("mission_id", 1)))
        return True

    def restart(self, mode: str, speed: str = "normal", events: list[dict] | None = None) -> bool:
        if speed not in SPEEDS:
            raise ValueError("Unknown speed")
        if events is not None:
            validate_positions(events, self.sim.layout())
        with self.sim.lock:
            self.reset(mode, speed, events if events is not None else self.events)
        return True

    def scenario(self) -> dict:
        with self.sim.lock:
            return self.sim.layout()

    def set_link(self, up: bool, restore_after_s: float | None = None) -> bool:
        with self.sim.lock:
            self.sim.set_link(up, restore_after_s)
        self.demo.note("Harness: satellite link restored" if up else
                       f"Harness: satellite link cut{f' for {restore_after_s:.0f} s' if restore_after_s else ''}")
        return True

    def app(self, ui_mode: str | None = None):
        return create_app(self.state, self.request_mission, _Proxy(lambda: self.demo), self.restart,
                          self.scenario, self.set_link, direct_stop=self.direct_stop, ui_mode=ui_mode)


def main(argv=None) -> None:
    parser = argparse.ArgumentParser(description="LivingMap standalone simulation (no ROS 2 required)")
    parser.add_argument("--host", default=None)
    parser.add_argument("--port", type=int, default=None)
    parser.add_argument("--speed", choices=sorted(SPEEDS), default="normal", help="robot speed")
    parser.add_argument("--ui-mode", choices=["demo", "operations"], default=None,
                        help="operations hides and refuses simulation controls (default: $LIVING_MAP_UI_MODE or demo)")
    parser.add_argument("--time-scale", type=float, default=1.0,
                        help="run the whole simulation this many times faster than real time")
    parser.add_argument("--navigation", choices=["guided", "autonomous"], default="guided",
                        help="guided: the Writer drives the arena video route (default); autonomous: frontier exploration")
    args = parser.parse_args(argv)
    runtime = Runtime(speed=args.speed, time_scale=args.time_scale, mode=args.navigation)
    runtime.start()
    from living_map_command_post.web import bind_address
    host, port = args.host or bind_address()[0], args.port or bind_address()[1]
    print(f"LivingMap standalone simulation: open http://{host}:{port}  (harness: /harness)", flush=True)
    serve(runtime.app(args.ui_mode), host, port, log_level="warning")


if __name__ == "__main__":
    main()
