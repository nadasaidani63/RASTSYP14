"""A ROS-free LivingMap mission: Writer, beacon field, radio mesh, gateway and Executors.

This is not a physics simulation and does not replace Gazebo/Nav2 validation.
Robots move along grid paths at a fixed speed with ideal localisation. What it
does run is LivingMap's own information path, with the project's real code:

* the Writer explores by frontier selection (``living_map_writer.frontier``)
  over a map it builds from LiDAR-like ray casts, drains its battery model and
  drops beacons with the real placement policy and 33-byte protocol;
* beacons persist independently and advertise through the wall-aware radio
  mesh (``living_map_radio``); the gateway only knows what the mesh delivered;
* the gateway translates frames with the same code as the ROS node, keeps the
  Writer's last uploaded map, validates briefs (robot at the entrance, in
  direct range) and forwards snapshots over the long-distance link model with
  outage store-and-forward;
* Executors plan only on the inherited map and memories, keep every unresolved
  hazard out of their planning grid, act, write ``RESOLVED`` back into the
  beacon and return to the entrance.

Everything outside the radio/link boundary (the command post) only ever sees
gateway snapshots delivered by the link model.
"""
from __future__ import annotations

from dataclasses import dataclass, field, replace
import json
import math
from pathlib import Path
import random
import threading
import time
from typing import Callable

import yaml

from living_map_beacons.aging import freshness, ttl_for
from living_map_beacons.placement import PlacementPolicy, ring_openings
from living_map_beacons.protocol import (FLAG_ENTRANCE, FLAG_RESOLVED, FLAG_STANDOFF, BeaconPacket, apply_resolve,
                                         decode, encode, guidance, place_flags, resolve_update, roles,
                                         target_position)
from living_map_executor.policy import keepout_radius
from living_map_gateway.dedup import DedupCache
from living_map_gateway.estop import estop_delivery
from living_map_gateway.forward import LatestSnapshotForwarder
from living_map_gateway.map_codec import coarse_runs
from living_map_gateway.memory import DEFAULT_ANCHOR, EVENT_NAMES, gps, memory_from_packet
from living_map_gateway.state import GatewayState
from living_map_link_sim.model import LinkModel
from living_map_radio.mesh import GATEWAY, RadioMesh
from living_map_radio.model import RFModel
from living_map_radio.walls import load_walls
from living_map_writer.battery import Battery
from living_map_writer.frontier import choose_frontier

from . import grid as G

EVENT_TYPES = {"VICTIM": 1, "GAS_HAZARD": 2, "BLOCKED_PATH": 3, "FIRE": 4}
SPEEDS = {"normal": 0.55, "fast": 0.8, "very_fast": 1.1}
SILENT_AFTER_S = 4.0
DYING_GASP_S = 3.0
ADVERTISE_S = 3.0
TELEMETRY_S = 1.0
SNAPSHOT_S = 1.0
TOPOLOGY_S = 2.0
MAP_UPLOAD_S = 3.0
# The demonstration arena at 8:1 (tools/arena_world.py), Writer map frame: floor box plus margin.
BOUNDS = (-2.4, -22.4, 22.4, 2.4)
ENTRANCE_X = -1.2          # the Writer explores in front of this line (arena entrance_y)
CLEARANCE = 0.4            # robot body clearance used for planning
VICTIM_STOP = (0.9, 1.7)   # acceptable stop distance band from a victim
FIRE_STOP = (2.2, 2.8)     # the fire robot stays outside the flames
ASSIST_S, EXTINGUISH_S = 3.0, 5.0
WRITE_BACK_TIMEOUT_S = 20.0
HOME_TOLERANCE = 0.6


def repo_root() -> Path:
    return Path(__file__).resolve().parents[3]


@dataclass
class Event:
    id: str
    type: str
    x: float
    y: float
    detection_radius: float
    severity: int
    confidence: float
    seen: bool = False
    extinguished: bool = False

    @property
    def code(self) -> int:
        return EVENT_TYPES[self.type]


@dataclass
class Robot:
    robot_id: str
    pose: tuple[float, float]
    home: tuple[float, float]
    state: str
    detail: str = ""
    battery: Battery = field(default_factory=Battery)
    radio_alive: bool = True
    path: list[tuple[float, float]] = field(default_factory=list)
    history: list[list[float]] = field(default_factory=list)
    heading: float = 0.0
    at_entrance: bool = True
    return_failed: bool = False
    estopped: bool = False
    last_seen: float | None = None

    def record(self) -> None:
        x, y = self.pose
        if not self.history or math.dist(self.history[-1], self.pose) > 0.1:
            self.history = (self.history + [[round(x, 2), round(y, 2)]])[-200:]


class Simulation:
    """One mission run. Not thread-safe by itself: callers hold ``lock``."""

    def __init__(self, root: Path | None = None, events: list[dict] | None = None, speed: str = "normal",
                 seed: int = 42, clock_start: float | None = None, link_config: dict | None = None,
                 guided: bool = False) -> None:
        self.root = Path(root or repo_root())
        # Guided: the Writer drives the arena video route (config/arena/routes.yaml) along the
        # roads between the rooms, instead of frontier exploration of every room.
        self.guided = bool(guided)
        routes_file = self.root / "config/arena/routes.yaml"
        routes = yaml.safe_load(routes_file.read_text()) if routes_file.is_file() else {}
        self.route = [tuple(float(v) for v in p) for p in routes.get("sim", [])]
        self.route_return_from = int(routes.get("return_from", len(self.route)))
        self.lock = threading.RLock()
        self.t = 0.0
        self.epoch = time.time() if clock_start is None else clock_start
        self.speed_name = speed if speed in SPEEDS else "normal"
        self.speed = SPEEDS[self.speed_name]
        self.rng = random.Random(seed)
        config = yaml.safe_load((self.root / "config/events.yaml").read_text())["events"]
        overrides = {e["id"]: e for e in (events or [])}
        self.events = []
        for e in config:
            o = overrides.get(e["id"], {})
            self.events.append(Event(e["id"], e["type"], float(o.get("x", e["x"])), float(o.get("y", e["y"])),
                                     float(e["detection_radius"]), int(e["severity"]),
                                     float(e.get("confidence", 0.95))))
        anchor_file = self.root / "config/gps_anchor.yaml"
        self.anchor = yaml.safe_load(anchor_file.read_text()) if anchor_file.is_file() else dict(DEFAULT_ANCHOR)
        gateway = (float(self.anchor.get("map_x", 4.4)), float(self.anchor.get("map_y", -5.2)))
        walls = load_walls(self.root / "src/living_map_sim/worlds/arena.sdf")
        self.walls = walls
        self.truth = G.ground_truth(walls, BOUNDS)
        self.known = G.Grid(self.truth.width, self.truth.height, self.truth.resolution, self.truth.origin)
        rf = yaml.safe_load((self.root / "config/rf.yaml").read_text()) or {}
        self.mesh = RadioMesh(RFModel(int(rf.get("seed", seed)), float(rf.get("nominal_range_m", 12.0)),
                                      float(rf.get("max_range_m", 22.0)), walls=walls,
                                      wall_loss_db=float(rf.get("wall_loss_db", 8.0))),
                              gateway, float(rf.get("min_link_probability", 0.3)), int(rf.get("link_retries", 3)),
                              int(rf.get("max_hops", 16)))
        link = link_config or yaml.safe_load((self.root / "config/link.yaml").read_text()) or {}
        self.link = LinkModel(int(link.get("seed", 73)), float(link.get("latency_ms", 600)),
                              float(link.get("jitter_ms", 80)), float(link.get("packet_loss", 0.02)),
                              float(link.get("bandwidth_bytes_per_sec", 32768)))
        self.forwarder = LatestSnapshotForwarder(link_up=True)
        self.link_restore_at: float | None = None

        # Robots. Map frame = Writer spawn; the rescue robots wait in the home room
        # (same places as the Gazebo world, tools/arena_world.py).
        self.robots = {
            "writer": Robot("writer", (0.0, 0.0), (0.0, 0.0), "PAUSED", "Ready to explore", at_entrance=False),
            "executor": Robot("executor", (0.0, -2.4), (0.0, -2.4), "READY", "awaiting brief"),
            "firebot": Robot("firebot", (0.4, -6.4), (0.4, -6.4), "READY", "awaiting brief"),
        }
        self.writer = WriterBrain(self)
        self.executors = {rid: ExecutorBrain(self, rid) for rid in ("executor", "firebot")}

        # Beacon field (persistent, independent of the Writer).
        self.beacons: dict[int, BeaconPacket] = {}
        self.beacon_seq = 0
        self.next_beacon_id = 1
        self.last_beacon_id = 0
        self.placement = PlacementPolicy()

        # Gateway (Outside Network Area).
        self.gw = GatewayState(clock=self.now)
        self.gw.update_network(long_distance_link="ONLINE", mode="standalone simulation (no ROS)")
        self.raw_frames: dict[int, tuple[int, bytes]] = {}
        self.dedup = DedupCache()   # the gateway's own fixed-size LRU
        self.gw_map: G.Grid | None = None
        self.gw_map_at: float | None = None
        self.sent_map_version = None
        self.sent_map_at = -1e9
        self.control_acks: dict[str, dict] = {}
        self.estop_engaged = False
        # E-STOP fast path: zero velocity streamed on every robot's cmd_vel by the command post.
        # Modelled as the entrance Wi-Fi reaching every robot; it holds
        # motion but does not cancel goals: only robots that hear /robot_estop drop their mission.
        self.direct_hold = False
        self.topology: dict = {}

        self.timers = {"advertise": 0.0, "telemetry": 0.0, "snapshot": 0.0, "topology": 0.0, "map": 0.0}
        self.downlink: Callable[[dict], None] | None = None   # set by the server: command post intake
        self.log: list[str] = []
        self._note("Standalone simulation ready")

    # -- clock --------------------------------------------------------------
    def now(self) -> float:
        return self.epoch + self.t

    def _note(self, message: str) -> None:
        self.log = (self.log + [f"[{self.t:7.1f}s] {message}"])[-400:]

    # -- main loop ------------------------------------------------------------
    def step(self, dt: float) -> None:
        self.t += dt
        if self.link_restore_at is not None and self.t >= self.link_restore_at:
            self.set_link(True)
        self.writer.step(dt)
        for brain in self.executors.values():
            brain.step(dt)
        for name, period in (("advertise", ADVERTISE_S), ("telemetry", TELEMETRY_S), ("topology", TOPOLOGY_S),
                             ("map", MAP_UPLOAD_S), ("snapshot", SNAPSHOT_S)):
            if self.t >= self.timers[name]:
                self.timers[name] = self.t + period
                getattr(self, f"_{name}")()
        for delivery in self.link.ready(self.t):
            if delivery.direction == "downlink":
                if self.downlink is not None:
                    self.downlink(json.loads(delivery.payload))
            else:
                self.on_uplink(json.loads(delivery.payload))

    # -- beacons ----------------------------------------------------------------
    def deploy(self, pose, flags=0, event: Event | None = None, reason="") -> int | None:
        deployed = len(self.beacons)
        if event is None and self.placement.remaining(deployed) <= 0:
            return None
        if event is not None and not self.placement.can_deploy_event(deployed):
            self._note(f"Dispenser empty: cannot record {event.id}")
            return None
        beacon_id = self.next_beacon_id
        self.next_beacon_id += 1
        self.beacon_seq += 1
        openings = ring_openings(self.known.data, self.known.width, self.known.height, self.known.resolution,
                                 self.known.origin, pose)
        bearing, distance = guidance(pose, (event.x, event.y)) if event else (0.0, 0.0)
        packet = BeaconPacket(
            flags=flags | place_flags(openings) | (FLAG_STANDOFF if event else 0),
            beacon_id=beacon_id, sequence=self.beacon_seq, timestamp_sec=int(self.now()),
            x_m=pose[0], y_m=pose[1], bearing_rad=bearing, range_m=distance,
            event_type=event.code if event else 0, severity=event.severity if event else 0,
            confidence=event.confidence if event else 1.0, previous_beacon_id=self.last_beacon_id,
            ttl_sec=ttl_for(event.code if event else 0))
        self.beacons[beacon_id] = decode(encode(packet))  # stored exactly as it goes on air
        if self.last_beacon_id in self.beacons:
            self.beacon_seq += 1
            prev = self.beacons[self.last_beacon_id]
            self.beacons[self.last_beacon_id] = decode(encode(replace(prev, next_beacon_id=beacon_id,
                                                                      sequence=self.beacon_seq, crc32=0)))
        self.last_beacon_id = beacon_id
        self.mesh.update_beacon(beacon_id, pose)
        what = f"{event.type} {event.id} {distance:.1f} m away" if event else reason
        self._note(f"Writer dropped B{beacon_id:03d} [{'/'.join(roles(packet.flags)) or 'NAV'}]: {what}")
        self._advertise_one(beacon_id)
        return beacon_id

    def beacon_write(self, request: BeaconPacket, robot_pose) -> bool:
        """A robot asks the beacon to mark its memory resolved; needs a radio link to it."""
        stored = self.beacons.get(request.beacon_id)
        if stored is None or request.beacon_id in self.mesh.dead:
            return False
        if self.mesh.model.link(robot_pose, (stored.x_m, stored.y_m)).probability < self.mesh.min_link_probability:
            return False
        if stored.flags & FLAG_RESOLVED:
            return True
        self.beacon_seq += 1
        updated = apply_resolve(stored, request, self.beacon_seq)
        if updated is None:
            return False
        self.beacons[request.beacon_id] = decode(encode(updated))
        self._advertise_one(request.beacon_id)
        return True

    def heard_resolved(self, beacon_id: int, robot_pose) -> bool:
        """Does a robot at ``robot_pose`` hear this beacon advertise RESOLVED?"""
        stored = self.beacons.get(beacon_id)
        if stored is None or beacon_id in self.mesh.dead or not stored.flags & FLAG_RESOLVED:
            return False
        return self.mesh.model.link(robot_pose, (stored.x_m, stored.y_m)).probability >= self.mesh.min_link_probability

    def _advertise(self) -> None:
        for beacon_id in list(self.beacons):
            self._advertise_one(beacon_id)

    def _advertise_one(self, beacon_id: int) -> None:
        if beacon_id in self.mesh.dead:
            return
        result = self.mesh.flood(beacon_id)
        if not result.delivered:
            return
        last = next((a for a in reversed(result.attempts) if a[1] == GATEWAY and a[3]), None)
        if last is not None:
            self.gw.update_network(last_rssi_dbm=round(last[2].rssi_dbm, 1),
                                   last_delivery_probability=round(last[2].probability, 3),
                                   last_destination="gateway")
        self.gw.record_hops(beacon_id, result.gateway_hops)
        self.gateway_receive(encode(self.beacons[beacon_id]))

    # -- gateway: inbound -------------------------------------------------------
    def gateway_receive(self, frame: bytes) -> None:
        try:
            packet = decode(frame)
        except Exception:
            self.gw.record_packet_drop()
            return
        previous = self.raw_frames.get(packet.beacon_id)
        if previous is None or packet.sequence >= previous[0]:
            self.raw_frames[packet.beacon_id] = (packet.sequence, frame)
        if not self.dedup.accept((packet.mission_id, packet.beacon_id, packet.sequence)):
            return  # the same advertisement relayed again
        if previous is not None and packet.sequence < previous[0]:
            return  # an older copy relayed late must not roll a memory back
        self.gw.record_packet_received()
        self.gw.upsert_memory(packet.mission_id, packet.beacon_id, memory_from_packet(packet, self.anchor, self.now()))

    def _telemetry(self) -> None:
        routes = self.mesh.routes()
        for robot in self.robots.values():
            if not robot.radio_alive:
                continue
            delivered, hops = self.mesh.send_unicast(robot.pose, routes)
            if not delivered:
                continue
            robot.last_seen = self.now()
            self.gw.update_robot(robot.robot_id, {
                "state": robot.state, "x": round(robot.pose[0], 3), "y": round(robot.pose[1], 3),
                "frame": "map", "detail": robot.detail[:240], "last_seen": robot.last_seen, "comms": "LIVE",
                "at_entrance": robot.at_entrance, "return_failed": robot.return_failed,
                "battery": round(robot.battery.level, 1), "history": list(robot.history),
                "gps": gps(self.anchor, *robot.pose), "route": (self.topology.get("robots") or {}).get(robot.robot_id),
                "simulated": True,
            })
        self.gw.age_memories(1.0, lambda age, ttl, event_type: freshness(age, ttl, event_type=event_type).value)
        self.gw.mark_silent_robots(self.now(), SILENT_AFTER_S)

    def _topology(self) -> None:
        radios = {rid: r.pose for rid, r in self.robots.items() if r.radio_alive}
        self.topology = self.mesh.topology(radios)
        self.gw.update_mesh(self.topology)

    def _map(self) -> None:
        """The Writer uploads its map over the mesh when it has a route out."""
        writer = self.robots["writer"]
        if not writer.radio_alive or not self.writer.started:
            return
        route = (self.topology.get("robots") or {}).get("writer") or {}
        if not route.get("connected"):
            return
        self.gw_map = self.known.copy()
        self.gw_map_at = self.now()
        width, height, runs = coarse_runs(self.gw_map.data, self.gw_map.width, self.gw_map.height)
        self.gw.update_map({"width": width, "height": height, "resolution": self.gw_map.resolution * 4,
                            "origin_x": self.gw_map.origin[0], "origin_y": self.gw_map.origin[1],
                            "frame": "map", "runs": runs, "known_fraction": round(self.gw_map.known_fraction(), 3),
                            "received_at": self.gw_map_at})

    # -- gateway: outbound over the long-distance link ---------------------------
    def _snapshot(self) -> None:
        state = self.gw.snapshot()
        version = (state.get("map") or {}).get("received_at")
        if version is not None and version == self.sent_map_version and self.t - self.sent_map_at < 10.0:
            state.pop("map", None)
        else:
            self.sent_map_version, self.sent_map_at = version, self.t
        state["map_version"] = version
        decision = self.forwarder.offer(json.dumps(state, separators=(",", ":"), sort_keys=True))
        self.gw.update_network(queued_snapshots=self.forwarder.queued_snapshots)
        if decision is not None:
            self.link.submit("downlink", decision.payload, self.t)

    def set_link(self, up: bool, restore_after_s: float | None = None) -> bool:
        self.link.set_up(up, self.t)
        decision = self.forwarder.set_link(up)
        self.link_restore_at = None if up or not restore_after_s else self.t + float(restore_after_s)
        self.gw.update_network(long_distance_link="ONLINE" if up else "OUTAGE",
                               queued_snapshots=self.forwarder.queued_snapshots)
        if decision is not None:
            self.gw.update_network(stale_snapshots_discarded=decision.discarded_snapshots)
            self.link.submit("downlink", decision.payload, self.t)
        self._note("Satellite link restored" if up else "Satellite link cut")
        return True

    def uplink(self, payload: dict) -> None:
        """Command post -> gateway, through the long-distance link model."""
        self.link.submit("uplink", json.dumps(payload, separators=(",", ":")), self.t)

    # -- gateway: commands --------------------------------------------------------
    def acknowledge(self, request_id: str, success: bool, message: str) -> None:
        ack = {"request_id": request_id, "success": bool(success), "message": message}
        self.control_acks[request_id] = ack
        while len(self.control_acks) > 128:
            self.control_acks.pop(next(iter(self.control_acks)))
        self.gw.update_demo(ack=ack, recent_acks=list(self.control_acks.values())[-16:])
        self._note(f"Gateway ack {'OK' if success else 'REJECTED'}: {message}")

    def _reachable(self, robot_id: str) -> bool:
        return bool(((self.topology.get("robots") or {}).get(robot_id) or {}).get("connected"))

    def on_uplink(self, payload: dict) -> None:
        if not isinstance(payload, dict):
            return
        request_id = payload.get("request_id")
        if not isinstance(request_id, str) or not 1 <= len(request_id) <= 64:
            return
        if request_id in self.control_acks:
            self.gw.update_demo(ack=self.control_acks[request_id],
                                recent_acks=list(self.control_acks.values())[-16:])
            return
        if payload.get("kind") == "estop":
            self._on_estop(request_id, bool(payload.get("engaged", True)))
            return
        action = payload.get("action") if payload.get("kind") == "demo_control" else "dispatch"
        writer = self.robots["writer"]
        if self.estop_engaged and action in {"start", "return_home", "dispatch"}:
            self.acknowledge(request_id, False, "Emergency stop is engaged; release it first")
            return
        if action == "dispatch":
            error = self.request_mission(payload)
            self.acknowledge(request_id, error is None,
                             error or "Mission brief, memory seed and map delivered at the entrance")
        elif action in {"start", "pause"}:
            if not self._reachable("writer"):
                self.acknowledge(request_id, False, "Writer is out of radio reach; command cannot be delivered")
            else:
                ok, message = self.writer.set_enabled(action == "start")
                self.acknowledge(request_id, ok, message)
        elif action == "fail_writer":
            self.writer.destroy()
            self.acknowledge(request_id, True, "Writer destroyed (fault injection); persistent beacons remain")
        elif action == "stuck_writer":
            ok = writer.state not in {"FAILED"}
            if ok:
                self.writer.immobilise("immobilised (fault injection)")
            self.acknowledge(request_id, ok, "Writer immobilised (fault injection); it keeps reporting and relaying"
                             if ok else "Writer is destroyed.")
        elif action == "return_home":
            if not self._reachable("writer"):
                self.acknowledge(request_id, False, "Writer is out of radio reach; command cannot be delivered")
            else:
                self.writer.recall()
                self.acknowledge(request_id, True, "Return-home command sent to the Writer")
        elif action == "destroy_beacon":
            try:
                beacon_id = int(payload.get("beacon_id"))
            except (TypeError, ValueError):
                beacon_id = 0
            if beacon_id not in self.beacons:
                self.acknowledge(request_id, False, f"Unknown beacon {beacon_id}")
            else:
                self.mesh.kill(beacon_id)
                self.gw.mark_beacon_destroyed(beacon_id)
                self.acknowledge(request_id, True, f"B{beacon_id:03d} destroyed (fault injection); mesh re-routing")
        else:
            self.acknowledge(request_id, False, "Unsupported demo action")

    def _on_estop(self, request_id: str, engaged: bool) -> None:
        self.estop_engaged = engaged
        routes = (self.topology.get("robots") or {})
        states = {rid: {"state": r.state} for rid, r in self.robots.items()}
        delivery = estop_delivery(engaged, routes, states)
        for robot_id in delivery["reachable"]:
            if robot_id == "writer":
                self.writer.estop(engaged)
            else:
                self.executors[robot_id].estop(engaged)
        self.gw.update_demo(estop={k: delivery[k] for k in ("engaged", "reachable", "unreachable", "lost")}
                            | {"at": self.now()})
        self.acknowledge(request_id, delivery["success"], delivery["message"])

    def request_mission(self, payload: dict) -> str | None:
        """Validate WHO and WHAT exactly as the ROS gateway does, then brief at the entrance."""
        try:
            mission_id = int(payload.get("mission_id", 1))
            targets = [int(t) for t in (payload.get("target_beacon_ids") or [payload.get("target_beacon_id", 0)])]
        except (TypeError, ValueError):
            return "Invalid mission identifiers"
        robot_id = str(payload.get("robot_id", "executor"))
        if robot_id not in self.executors:
            return f"Unknown robot '{robot_id}'"
        if not targets or len(targets) > 16 or len(set(targets)) != len(targets):
            return "A mission needs 1 to 16 distinct targets"
        kinds = set()
        for target in targets:
            memory = self.gw.memory(mission_id, target)
            if memory is None:
                return f"No memory B{target:03d} in mission {mission_id}"
            if int(memory.get("event_type", 0)) not in EVENT_NAMES:
                return "Targets must be event memories, not navigation beacons"
            if memory.get("freshness") == "EXPIRED":
                return f"Memory B{target:03d} has expired"
            kinds.add(int(memory["event_type"]))
        if len(kinds) != 1:
            return "All targets of one mission must be the same kind of event"
        if self.robots[robot_id].state not in {"READY", "MISSION_FAILED"}:
            return f"{robot_id.capitalize()} is not ready for a new mission"
        route = (self.topology.get("robots") or {}).get(robot_id) or {}
        if not route.get("connected") or route.get("hops") != 1:
            return f"{robot_id.capitalize()} must be at the entrance, in direct range of the gateway, to be briefed"
        frames = {bid: decode(frame) for bid, (_seq, frame) in sorted(self.raw_frames.items())}
        label = " → ".join(f"{EVENT_NAMES[kinds.copy().pop()]} @ B{t:03d}" for t in targets)
        self.executors[robot_id].brief(targets, frames, self.gw_map.copy() if self.gw_map else None)
        map_age = None if self.gw_map_at is None else round(self.now() - self.gw_map_at, 1)
        self.gw.set_mission(robot_id, {"status": "BRIEFED", "robot_id": robot_id, "target_event": label,
                                       "target_beacon_id": targets[0], "target_beacon_ids": targets,
                                       "target_type": kinds.pop(), "mission_id": mission_id,
                                       "seeded_memories": len(frames), "map_included": self.gw_map is not None,
                                       "map_age_s": map_age, "objective": str(payload.get("objective", ""))[:256]})
        self._note(f"Briefed {robot_id}: {label}; {len(frames)} memories")
        return None

    # -- world ---------------------------------------------------------------------
    def hazards(self, memories: dict[int, BeaconPacket]) -> list[tuple[float, float, float]]:
        """Keep-out discs a robot derives from the memories it holds."""
        discs = []
        for packet in memories.values():
            if packet.event_type in (2, 3, 4) and not packet.flags & FLAG_RESOLVED:
                x, y = target_position(packet)
                discs.append((x, y, keepout_radius(packet.event_type)))
        return discs

    def extinguish(self, point) -> None:
        for event in self.events:
            if event.type == "FIRE" and not event.extinguished and math.dist((event.x, event.y), point) < 3.2:
                event.extinguished = True
                self._note(f"FIRE {event.id} extinguished")

    def layout(self) -> dict:
        return {"frame": "writer/odom", "simulated": True,
                "walls": [{"x": cx, "y": cy, "width": w, "height": h} for cx, cy, w, h in self.walls],
                "events": [{"id": e.id, "type": e.type, "x": e.x, "y": e.y} for e in self.events
                           if e.type != "BLOCKED_PATH"]}


def _move(robot: Robot, distance: float) -> bool:
    """Advance along ``robot.path``; True when the path is finished."""
    while distance > 1e-9 and robot.path:
        goal = robot.path[0]
        gap = math.dist(robot.pose, goal)
        if gap <= distance:
            robot.pose = goal
            robot.path.pop(0)
            distance -= gap
        else:
            f = distance / gap
            robot.heading = math.atan2(goal[1] - robot.pose[1], goal[0] - robot.pose[0])
            robot.pose = (robot.pose[0] + (goal[0] - robot.pose[0]) * f, robot.pose[1] + (goal[1] - robot.pose[1]) * f)
            distance = 0.0
        robot.record()
    return not robot.path


class WriterBrain:
    """Frontier exploration or the guided video route, event sensing, beacon drops, battery, faults."""

    def __init__(self, sim: Simulation) -> None:
        self.sim = sim
        self.robot = sim.robots["writer"]
        self.enabled = False
        self.started = False
        self.phase = "EXPLORING"   # EXPLORING, RETURNING, HOME
        self.reason = ""
        self.failed_at: float | None = None
        self.stuck = False
        self.visited: list[tuple[float, float]] = []
        self.blacklist: list[tuple[float, float]] = []
        self.goal: tuple[float, float] | None = None
        self.replan_at = 0.0
        self.reveal_at = 0.0
        self.recalled = False
        self.hazards: list[tuple[float, float, float]] = []
        self.route = list(sim.route) if sim.guided else []
        self.route_index = 0
        self.on_route = bool(self.route)

    # commands
    def set_enabled(self, on: bool) -> tuple[bool, str]:
        r = self.robot
        if r.state == "FAILED":
            return False, "Writer has failed; restart the demo to explore again."
        if self.stuck and on:
            return False, "Writer is immobilised; brief the Executor instead."
        if r.estopped and on:
            return False, "Emergency stop is engaged; release it before exploring."
        if self.phase == "HOME" and on:
            return False, "Writer has completed its sortie and is back at the entrance."
        self.enabled = on
        if on and not self.started:
            self.started = True
            self.sim.deploy(r.pose, FLAG_ENTRANCE, reason="entrance anchor")
        if not on:
            r.path = []
            self.goal = None
        return True, "Writer exploring" if on else "Writer paused"

    def destroy(self) -> None:
        r = self.robot
        if r.state != "FAILED":
            r.state, r.detail = "FAILED", "Lost: destroyed (fault injection); last transmission before radio loss"
            r.path, self.enabled, r.at_entrance = [], False, False
            self.failed_at = self.sim.t
            self.sim._note("Writer destroyed; radio sends a dying gasp, then goes silent")

    def immobilise(self, reason: str) -> None:
        self.stuck = True
        self.robot.path = []
        self.reason = reason

    def recall(self) -> None:
        if self.phase == "EXPLORING":
            self.recalled = True
            self._start_return("recalled by the operator")

    def estop(self, engaged: bool) -> None:
        self.robot.estopped = engaged
        if engaged:
            self.enabled = False
            self.robot.path = []
            self.goal = None

    def _start_return(self, why: str, follow_route: bool = False) -> None:
        # Battery, recall or a failed route: plan straight home on the known map instead.
        self.on_route = self.on_route and follow_route
        self.phase = "RETURNING"
        self.reason = why
        self.robot.path = []
        self.goal = None
        self.sim._note(f"Writer returning to the entrance: {why}")

    # loop
    def step(self, dt: float) -> None:
        sim, r = self.sim, self.robot
        if r.state == "FAILED":
            if self.failed_at is not None and sim.t - self.failed_at > DYING_GASP_S and r.radio_alive:
                r.radio_alive = False
            return
        if self.started and self.phase != "HOME":   # parked at home after the sortie: no drain
            r.battery.update(dt, r.pose)
            if r.battery.depleted:
                self.destroy()
                r.detail = "Lost: battery depleted; last transmission before radio loss"
                return
        moving = (self.enabled and not self.stuck and not r.estopped and not sim.direct_hold
                  and self.phase != "HOME")
        if moving:
            if sim.t >= self.reveal_at:
                self.reveal_at = sim.t + 0.5
                G.reveal(sim.known, sim.truth, r.pose)
            self._sense()
            self._place()
            if self.phase == "EXPLORING" and r.battery.must_return(r.pose, r.home):
                self._start_return("battery reserve reached")
            if not r.path and sim.t >= self.replan_at:
                self._choose_goal()
            if r.path and _move(r, self.sim.speed * dt):
                if self.goal is not None and self.phase == "EXPLORING":
                    self.visited.append(self.goal)
                if self.on_route and self.goal is not None:
                    self.route_index += 1
                    if self.phase == "EXPLORING" and self.route_index >= self.sim.route_return_from:
                        self._start_return("video route explored", follow_route=True)
                if self.phase == "RETURNING" and math.dist(r.pose, r.home) <= HOME_TOLERANCE:
                    self.phase = "HOME"
                    sim._note("Writer back at the entrance: sortie complete")
                    sim._map()
                self.goal = None
        self._status()

    def _sense(self) -> None:
        r = self.robot
        for event in self.sim.events:
            if event.seen or event.extinguished:
                continue
            if math.dist(r.pose, (event.x, event.y)) <= event.detection_radius:
                event.seen = True
                self.sim._note(f"Writer sensed {event.type} {event.id}")
                self.sim.deploy(r.pose, event=event)
                if event.code in (2, 3, 4):
                    self.hazards.append((event.x, event.y, keepout_radius(event.code)))
                    r.path = []  # replan around it

    def _place(self) -> None:
        sim, r = self.sim, self.robot
        if r.pose[0] < ENTRANCE_X or not sim.beacons:
            return
        alive = {bid: p for bid, p in sim.beacons.items() if bid not in sim.mesh.dead}
        positions = [(p.x_m, p.y_m) for p in alive.values()]
        openings = ring_openings(sim.known.data, sim.known.width, sim.known.height, sim.known.resolution,
                                 sim.known.origin, r.pose)
        decision = sim.placement.decide(r.pose, positions, len(sim.beacons), sim.mesh.uplink_quality(r.pose),
                                        openings, sim.t)
        if decision is not None:
            sim.deploy(r.pose, decision.flags, reason=decision.reason)

    def _blocked(self, unknown_blocks: bool) -> bytearray:
        return G.blocked_cells(self.sim.known, CLEARANCE, unknown_blocks, self.hazards)

    def _choose_goal(self) -> None:
        sim, r = self.sim, self.robot
        self.replan_at = sim.t + 1.0
        if self.on_route and self.phase in ("EXPLORING", "RETURNING"):
            if self.route_index < len(self.route):
                # The route is checked wall-free (tests/test_arena.py): drive it straight.
                self.goal = self.route[self.route_index]
                r.path = [self.goal]
                return
            self.on_route = False   # end of the route: finish with a planned path home
        if self.phase == "RETURNING":
            path = G.plan(sim.known, self._blocked(True), r.pose, r.home)
            if path is None:
                self.immobilise("could not drive back to the entrance")
                return
            r.path = path[1:] or [r.home]
            return
        if self.phase != "EXPLORING":
            return
        known = sim.known
        data = list(known.data)
        for x, y, radius in self.hazards:  # never explore into a recorded hazard
            cx, cy = known.cell((x, y))
            cr = math.ceil(radius / known.resolution)
            for yy in range(max(0, cy - cr), min(known.height, cy + cr + 1)):
                for xx in range(max(0, cx - cr), min(known.width, cx + cr + 1)):
                    if math.dist(known.centre((xx, yy)), (x, y)) <= radius:
                        data[yy * known.width + xx] = G.OCCUPIED
        choice = choose_frontier(data, known.width, known.height, known.resolution, known.origin[0],
                                 known.origin[1], r.pose[0], r.pose[1], min_cluster=5, blacklist=self.blacklist,
                                 clearance=CLEARANCE, visited=self.visited, min_x=ENTRANCE_X)
        if choice is None:
            self._start_return("no reachable frontier left - arena mapped")
            return
        _score, gx, gy, _cells = choice
        path = G.plan(known, self._blocked(True), r.pose, (gx, gy))
        if path is None or len(path) < 2:
            self.blacklist.append((gx, gy))
            return
        self.goal = (gx, gy)
        r.path = path[1:]

    def _status(self) -> None:
        r = self.robot
        if r.state == "FAILED":
            return
        if self.stuck:
            r.state, r.detail = "STUCK", f"Stuck: {self.reason}; still reporting and relaying"
        elif r.estopped:
            r.state, r.detail = "E_STOPPED", "Emergency stop engaged; motors at zero, exploration halted"
        elif self.phase == "HOME":
            r.state, r.detail = "HOME", "Back at the entrance: sortie complete, full map uploaded"
        elif self.phase == "RETURNING":
            r.state, r.detail = "RETURNING", f"{self.reason[0].upper()}{self.reason[1:]}; returning to the entrance"
        elif self.enabled:
            how = "Following the arena route" if self.on_route else "Exploring"
            r.state, r.detail = "ONLINE", f"{how}; {len(self.sim.beacons)} beacons dropped"
        else:
            r.state, r.detail = "PAUSED", "Ready to explore" if not self.started else "Paused"
        r.at_entrance = r.state == "HOME"


class ExecutorBrain:
    """A rescue robot: plans on the inherited map only, acts, writes back, returns."""

    def __init__(self, sim: Simulation, robot_id: str) -> None:
        self.sim = sim
        self.robot = sim.robots[robot_id]
        self.robot_id = robot_id
        self.robot.battery = Battery()
        self.memories: dict[int, BeaconPacket] = {}
        self.map: G.Grid | None = None
        self.targets: list[int] = []
        self.index = 0
        self.phase = "IDLE"     # IDLE, NAVIGATING, ACTING, REPORTING, RETURNING, DONE, FAILED
        self.until = 0.0
        self.notes: list[str] = []
        self.homing = ""
        self.failure = ""
        self.reached = 0
        self.min_hazard_clearance: dict[int, float] = {}

    def brief(self, targets: list[int], frames: dict[int, BeaconPacket], inherited: G.Grid | None) -> None:
        self.memories = dict(frames)
        self.map = inherited
        if self.map is not None:
            # Its own LiDAR scan where it waits: a guided Writer never looks into every bay.
            G.reveal(self.map, self.sim.truth, self.robot.pose)
        self.targets = list(targets)
        self.index = 0
        self.notes, self.homing, self.failure, self.reached = [], "", "", 0
        self.robot.at_entrance = True
        self.robot.return_failed = False
        self._next_target()

    def estop(self, engaged: bool) -> None:
        r = self.robot
        r.estopped = engaged
        if not engaged:
            return
        r.path = []
        if self.phase in {"NAVIGATING", "ACTING", "REPORTING"}:
            self.phase, self.failure = "FAILED", "halted by emergency stop"
        elif self.phase == "RETURNING":
            self.phase, self.homing = "DONE", "return to the entrance halted by emergency stop"

    # planning
    def _blocked(self, target_id: int | None = None) -> bytearray | None:
        if self.map is None:
            return None
        discs = [d for bid, d in self._hazard_items() if bid != target_id]
        return G.blocked_cells(self.map, CLEARANCE, True, discs)

    def _hazard_items(self):
        for bid, packet in self.memories.items():
            if packet.event_type in (2, 3, 4) and not packet.flags & FLAG_RESOLVED:
                x, y = target_position(packet)
                yield bid, (x, y, keepout_radius(packet.event_type))

    def _plan_to_target(self, packet: BeaconPacket) -> list | None:
        blocked = self._blocked()
        if blocked is None:
            return None
        tx, ty = target_position(packet)
        lo, hi = FIRE_STOP if packet.event_type == 4 else VICTIM_STOP
        cost, parent, begin = G.distances(self.map, blocked, self.robot.pose)
        best = None
        for cell, c in cost.items():
            d = math.dist(self.map.centre(cell), (tx, ty))
            if lo <= d <= hi and (best is None or c < best[0]):
                best = (c, cell)
        if best is None:
            return None
        return G.trace(self.map, parent, best[1])

    def _next_target(self) -> None:
        r = self.robot
        while self.index < len(self.targets):
            bid = self.targets[self.index]
            packet = self.memories.get(bid)
            if packet is None:
                self.notes.append(f"B{bid:03d} not reached (no memory)")
                self.index += 1
                continue
            path = self._plan_to_target(packet)
            if path is None:
                self.notes.append(f"B{bid:03d} not reached (no safe route on the inherited map)")
                self.index += 1
                continue
            r.path = path[1:]
            r.at_entrance = False
            self.phase = "NAVIGATING"
            return
        if self.reached == 0:
            self.phase, self.failure = "FAILED", "no target could be reached"
            return
        self._go_home()

    def _go_home(self) -> None:
        r = self.robot
        blocked = self._blocked()
        path = G.plan(self.map, blocked, r.pose, r.home) if blocked is not None else None
        if path is None:
            self.phase, self.homing = "DONE", "could not get back to the entrance"
            r.return_failed = True
            return
        r.path = path[1:] or [r.home]
        self.phase, self.homing = "RETURNING", "returning to the entrance to clear the corridors"

    def step(self, dt: float) -> None:
        sim, r = self.sim, self.robot
        moving = bool(r.path) and not r.estopped and not sim.direct_hold
        r.battery.update(dt, r.pose)
        if moving:
            _move(r, sim.speed * dt)
            self._track_clearance()
        if r.estopped:
            pass
        elif self.phase == "NAVIGATING" and not r.path:
            packet = self.memories[self.targets[self.index]]
            self.phase = "ACTING"
            self.until = sim.t + (EXTINGUISH_S if packet.event_type == 4 else ASSIST_S)
        elif self.phase == "ACTING" and sim.t >= self.until:
            packet = self.memories[self.targets[self.index]]
            if packet.event_type == 4:
                sim.extinguish(target_position(packet))
            self.request = resolve_update(packet, int(sim.now()))
            sim.beacon_write(self.request, r.pose)
            self.phase, self.until = "REPORTING", sim.t + WRITE_BACK_TIMEOUT_S
            self.next_write = sim.t + 1.0
        elif self.phase == "REPORTING":
            bid = self.targets[self.index]
            if sim.heard_resolved(bid, r.pose):
                self.memories[bid] = sim.beacons[bid]
                self.notes.append(f"B{bid:03d} now advertises RESOLVED")
                self.reached += 1
                self.index += 1
                self._next_target()
            elif sim.t >= self.until:
                self.notes.append(f"target handled; B{bid:03d} did not confirm the update in time")
                self.reached += 1
                self.index += 1
                self._next_target()
            elif sim.t >= self.next_write:
                self.next_write = sim.t + 1.0
                sim.beacon_write(self.request, r.pose)
        elif self.phase == "RETURNING" and (not r.path or math.dist(r.pose, r.home) <= HOME_TOLERANCE):
            r.path = []
            if math.dist(r.pose, r.home) <= HOME_TOLERANCE:
                self.phase, self.homing, r.at_entrance = "DONE", "back at the entrance", True
            else:
                self.phase, self.homing, r.return_failed = "DONE", "could not get back to the entrance", True
        self._status()

    def _track_clearance(self) -> None:
        """Ground-truth audit: the closest this robot came to each real hazard."""
        for event in self.sim.events:
            if event.code in (2, 3, 4) and not event.extinguished:
                d = math.dist(self.robot.pose, (event.x, event.y))
                key = self.sim.events.index(event)
                self.min_hazard_clearance[key] = min(self.min_hazard_clearance.get(key, math.inf), d)

    def _status(self) -> None:
        r = self.robot
        parts = [f"{len(self.memories)} inherited memories"] if self.memories else []
        if self.phase in {"NAVIGATING", "ACTING", "REPORTING"} and self.index < len(self.targets):
            order = f" ({self.index + 1}/{len(self.targets)})" if len(self.targets) > 1 else ""
            packet = self.memories.get(self.targets[self.index])
            kind = EVENT_NAMES.get(packet.event_type, "EVENT") if packet else "EVENT"
            parts.append(f"target{order} {kind} B{self.targets[self.index]:03d}")
        if self.phase == "REPORTING":
            parts.append("writing RESOLVED into the beacon")
        parts.extend(self.notes)
        if self.homing:
            parts.append(self.homing)
        hazards = sum(1 for _ in self._hazard_items())
        if hazards and self.phase != "IDLE":
            parts.append(f"{hazards} hazard{'s' if hazards != 1 else ''} kept out")
        if self.failure:
            parts.append(self.failure)
        if r.estopped:
            parts.insert(0, "EMERGENCY STOP engaged")
        if not self.targets:
            parts.append("awaiting brief")
        r.detail = "; ".join(parts)
        if r.estopped:
            r.state = "E_STOPPED"
        else:
            r.state = {"IDLE": "READY", "NAVIGATING": "NAVIGATING", "REPORTING": "REPORTING",
                       "RETURNING": "MISSION_COMPLETE", "DONE": "MISSION_COMPLETE",
                       "FAILED": "MISSION_FAILED"}.get(self.phase, "NAVIGATING")
            if self.phase == "ACTING":
                packet = self.memories[self.targets[self.index]]
                r.state = "EXTINGUISHING" if packet.event_type == 4 else "ASSISTING"
