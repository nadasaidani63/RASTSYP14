from __future__ import annotations

import asyncio
import json
import os
import uuid
from pathlib import Path
from typing import List, Literal

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field

from .demo import DemoError


class MissionRequest(BaseModel):
    """WHO goes and WHAT the objective is. The robot decides HOW."""

    mission_id: int = Field(default=1, ge=1, le=65535)
    request_id: str | None = Field(default=None, min_length=1, max_length=64)
    robot_id: str = Field(default="executor", min_length=1, max_length=32)
    # A specific memory to reach; when omitted the command post picks the most
    # urgent live memory of ``target_type``.
    target_beacon_id: int | None = Field(default=None, ge=1, le=65535)
    target_type: int = Field(default=1, ge=1, le=4)
    objective: str = Field(default="Reach the victim using inherited memories.", min_length=1, max_length=256)


class DemoRequest(BaseModel):
    action: Literal["full_demo", "start", "pause", "fail_writer", "stuck_writer", "destroy_beacon",
                    "dispatch", "cancel_auto", "return_home"]
    outcome: Literal["destroyed", "stuck", "return"] | None = None
    beacon_id: int | None = Field(default=None, ge=1, le=65535)


class EventPosition(BaseModel):
    id: Literal["V01", "V02", "F01"]
    x: float = Field(allow_inf_nan=False)
    y: float = Field(allow_inf_nan=False)


class LinkRequest(BaseModel):
    up: bool
    restore_after_s: float | None = Field(default=None, gt=0, le=600)


class RestartRequest(BaseModel):
    mode: Literal["autonomous", "guided"] = "guided"
    speed: Literal["normal", "fast", "very_fast"] = "normal"
    events: List[EventPosition] | None = None


class EStopRequest(BaseModel):
    """Engage (default) or release the latched emergency stop."""
    engaged: bool = True
    reason: str = Field(default="Operator emergency stop", max_length=256)


# The operator page of the real prototype carries no simulation controls.
# "demo" (default) keeps the simulation demo controls; "operations" hides them in
# the browser and refuses them here, so the switch is not only cosmetic.
UI_MODES = ("demo", "operations")
SIMULATION_ACTIONS = {"full_demo", "cancel_auto", "fail_writer", "stuck_writer", "destroy_beacon"}


def site_from_env() -> str:
    """Which arena frame the dashboard draws: "sim" (the arena at 8:1) or "real" (the 3 m arena)."""
    site = os.environ.get("LIVING_MAP_SITE", "sim").strip().lower()
    return site if site in ("sim", "real") else "sim"


def ui_mode_from_env() -> str:
    mode = os.environ.get("LIVING_MAP_UI_MODE", "demo").strip().lower()
    return mode if mode in UI_MODES else "demo"


def _dashboard_dir() -> Path | None:
    try:
        from ament_index_python.packages import get_package_share_directory
        path = Path(get_package_share_directory("living_map_dashboard")) / "web"
        if path.exists():
            return path
    except Exception:
        pass
    source = Path(__file__).resolve().parents[2] / "living_map_dashboard" / "web"
    return source if source.exists() else None


def create_app(state, send_mission, demo=None, restart=None, scenario=None, set_link=None,
               direct_stop=None, ui_mode: str | None = None) -> FastAPI:
    """``direct_stop()`` sends zero velocity straight to every robot and returns the time
    it took in milliseconds (E-STOP fast path); ``demo.emergency_stop`` is the latched path."""
    app = FastAPI(title="LivingMap Command Post")
    web = _dashboard_dir()
    mode = ui_mode if ui_mode in UI_MODES else ui_mode_from_env()
    operations = mode == "operations"

    def simulation_only(what: str) -> None:
        if operations:
            raise HTTPException(403, f"{what} is a simulation control, disabled in operations mode")

    @app.get("/api/config")
    def config():
        return {"ui_mode": mode, "site": site_from_env()}
    if web:
        app.mount("/static", StaticFiles(directory=str(web)), name="static")

    @app.get("/")
    def root():
        if web:
            return FileResponse(str(web / "index.html"))
        return JSONResponse({"service": "LivingMap Command Post", "dashboard": "assets not found"}, status_code=503)

    @app.get("/harness")
    def harness():
        """Simulation harness view: scenario setup, fault injection and link control."""
        if operations:
            return JSONResponse({"detail": "The simulation harness is disabled in operations mode"}, status_code=404)
        if web:
            return FileResponse(str(web / "index.html"))
        return JSONResponse({"service": "LivingMap simulation harness", "dashboard": "assets not found"},
                            status_code=503)

    @app.post("/api/harness/link")
    def harness_link(payload: LinkRequest):
        simulation_only("Satellite link control")
        if set_link is None:
            raise HTTPException(503, "Link control unavailable")
        if not set_link(payload.up, payload.restore_after_s):
            raise HTTPException(409, "Link control service is not ready")
        return {"accepted": True, "message": "Link restored" if payload.up else (
            f"Satellite link cut for {payload.restore_after_s:.0f} s" if payload.restore_after_s
            else "Satellite link cut until restored")}

    def snapshot():
        data = state.snapshot()
        if demo is not None:
            data["demo_control"] = demo.snapshot()
        return data

    @app.get("/api/state")
    def api_state():
        return snapshot()

    @app.post("/api/estop", status_code=202)
    def emergency_stop(payload: EStopRequest = EStopRequest()):
        """Latch or release the emergency stop.

        Two paths: when available, zero velocity goes straight to every robot's
        ``cmd_vel`` before this returns (50 ms target), and the latched stop goes through the gateway
        uplink, which broadcasts ``/robot_estop`` so robots cancel their goals and
        stay stopped. The answer is 202: which robots actually heard the latched
        stop arrives later in ``demo_control.estop``.
        """
        if demo is None:
            raise HTTPException(503, "Emergency stop unavailable: no command channel to the gateway")
        direct_ms = None
        if payload.engaged and direct_stop is not None:
            try:
                direct_ms = float(direct_stop())
            except Exception as exc:  # the latched path must still go out
                demo.note(f"WARNING: direct zero-velocity command failed: {exc}")
        try:
            request_id = demo.emergency_stop(payload.engaged, payload.reason)
        except DemoError as exc:
            raise HTTPException(409, str(exc)) from exc
        if direct_ms is not None:
            demo.note(f"Zero velocity sent directly to every robot's cmd_vel in {direct_ms:.1f} ms")
        if not payload.engaged:
            message = "E-STOP release sent. Robots that heard the stop stay put: re-brief them explicitly."
        elif direct_ms is not None:
            message = (f"Zero velocity sent directly to all robots ({direct_ms:.1f} ms); latched stop sent "
                       "through the gateway, waiting for confirmation of which robots heard it")
        else:
            message = "E-STOP sent through the gateway uplink; waiting for confirmation of which robots heard it"
        return {"accepted": True, "engaged": payload.engaged, "request_id": request_id,
                "direct_stop_ms": None if direct_ms is None else round(direct_ms, 2), "message": message}

    @app.post("/api/demo")
    def demo_action(payload: DemoRequest):
        if demo is None:
            raise HTTPException(503, "Demo controller unavailable")
        if payload.action in SIMULATION_ACTIONS:
            simulation_only(payload.action.replace("_", " ").capitalize())
        try:
            demo.request(payload.action, outcome=payload.outcome, beacon_id=payload.beacon_id)
        except DemoError as exc:
            raise HTTPException(409, str(exc)) from exc
        return {"accepted": True, "action": payload.action}

    @app.post("/api/demo/restart")
    def restart_demo(payload: RestartRequest):
        simulation_only("Simulation restart")
        if restart is None:
            raise HTTPException(409, "Demo restart unavailable")
        try:
            if payload.events is None:
                accepted = restart(payload.mode, payload.speed)
            else:
                accepted = restart(payload.mode, payload.speed, [e.model_dump() for e in payload.events])
        except ValueError as exc:
            raise HTTPException(422, str(exc)) from exc
        if not accepted:
            raise HTTPException(409, "Demo restart is unavailable or already pending")
        return {"accepted": True, "message": "Restarting the simulation. The dashboard will reconnect automatically."}

    @app.get("/api/scenario")
    def get_scenario():
        if scenario is None:
            raise HTTPException(503, "Scenario configuration unavailable")
        return scenario()


    @app.post("/api/mission")
    async def mission(payload: MissionRequest):
        data = payload.model_dump() if hasattr(payload, "model_dump") else payload.dict()
        data["request_id"] = payload.request_id or uuid.uuid4().hex
        if demo is not None and getattr(demo, "estop", False):
            raise HTTPException(409, "Emergency stop is engaged. Release it before briefing a robot.")
        try:
            accepted = bool(send_mission(data))
        except ValueError as exc:
            raise HTTPException(409, str(exc)) from exc
        return {"accepted": accepted, "mission_id": payload.mission_id}

    @app.websocket("/ws")
    async def ws(sock: WebSocket):
        await sock.accept()
        try:
            while True:
                await sock.send_text(json.dumps(snapshot()))
                await asyncio.sleep(0.5)
        except (WebSocketDisconnect, RuntimeError, ConnectionError):
            pass  # browser closed or reconnected

    return app


def bind_address() -> tuple[str, int]:
    return (os.environ.get("LIVING_MAP_COMMAND_POST_HOST", "127.0.0.1"),
            int(os.environ.get("LIVING_MAP_COMMAND_POST_PORT", "8081")))


def serve(app, host: str | None = None, port: int | None = None, log_level: str = "warning") -> None:
    """Blocking: run the app with uvicorn. Used by the node and by the standalone entry point."""
    import uvicorn
    default_host, default_port = bind_address()
    uvicorn.run(app, host=host or default_host, port=port or default_port, log_level=log_level)


def main(argv=None) -> None:
    """Standalone dashboard: no ROS 2 needed. Commands are printed instead of sent to a gateway."""
    import argparse
    import threading
    import time
    from .demo import DemoController
    from .state import CommandPostState

    parser = argparse.ArgumentParser(description="LivingMap dashboard without ROS 2")
    parser.add_argument("--host")
    parser.add_argument("--port", type=int)
    parser.add_argument("--snapshot", type=Path, help="JSON file with a gateway snapshot to display")
    args = parser.parse_args(argv)

    state = CommandPostState()
    if args.snapshot:
        state.replace(json.loads(args.snapshot.read_text()))

    def send(payload):
        print("[uplink]", json.dumps(payload, separators=(",", ":")), flush=True)

    demo = DemoController(state, send)

    def tick_loop():  # in the node, a ROS timer does this
        while True:
            demo.tick()
            time.sleep(0.2)

    threading.Thread(target=tick_loop, daemon=True, name="demo_tick").start()
    app = create_app(state, lambda payload: send(payload) or True, demo)
    host, port = args.host, args.port
    print(f"Dashboard on http://{host or bind_address()[0]}:{port or bind_address()[1]}")
    serve(app, host, port, log_level="info")


if __name__ == "__main__":
    main()
