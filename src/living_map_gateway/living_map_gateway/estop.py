"""Emergency stop, latched path: a radio broadcast from the gateway on ``/robot_estop``.

One shared topic every robot subscribes to.
The command post also sends zero velocity directly on each robot's ``cmd_vel``
(the fast path for the 50 ms target); this module is the second,
latched path that makes robots cancel their navigation goals and stay stopped.

The command post reaches the gateway over the long-distance link; the gateway
broadcasts on the inside radio. Only robots the mesh can currently route to will
hear it, and the acknowledgement says exactly which ones.
"""
from __future__ import annotations

import json

TOPIC = "/robot_estop"


def estop_delivery(engaged: bool, robot_routes: dict, robots: dict) -> dict:
    """Decide who hears an E-STOP (or release) broadcast.

    ``robot_routes`` is the mesh topology's per-robot route table and
    ``robots`` the gateway's latest telemetry per robot. A destroyed robot
    (state FAILED) cannot act on anything, so it is reported separately.
    """
    reachable, unreachable, lost = [], [], []
    for robot_id in sorted(set(robot_routes) | set(robots)):
        if (robots.get(robot_id) or {}).get("state") == "FAILED":
            lost.append(robot_id)
        elif (robot_routes.get(robot_id) or {}).get("connected"):
            reachable.append(robot_id)
        else:
            unreachable.append(robot_id)
    verb = "E-STOP broadcast" if engaged else "E-STOP release broadcast"
    if reachable:
        message = f"{verb} heard by {', '.join(reachable)}"
    else:
        message = f"{verb} sent, but no robot is in radio reach"
    if unreachable:
        message += f"; OUT OF REACH: {', '.join(unreachable)}"
    if lost:
        message += f"; lost: {', '.join(lost)}"
    return {"engaged": bool(engaged), "reachable": reachable, "unreachable": unreachable,
            "lost": lost, "message": message, "success": bool(reachable)}


def broadcast_payload(engaged: bool, robots: list[str], request_id: str) -> str:
    """The message carried on ``/robot_estop``. Robots obey only if they are listed."""
    return json.dumps({"engaged": bool(engaged), "robots": list(robots), "request_id": request_id},
                      separators=(",", ":"))


def applies_to(payload: str, robot_id: str) -> bool | None:
    """Return the engaged flag if this broadcast reaches ``robot_id``, else None."""
    try:
        data = json.loads(payload)
    except (TypeError, ValueError):
        return None
    if not isinstance(data, dict) or robot_id not in (data.get("robots") or []):
        return None
    return bool(data.get("engaged"))
