from living_map_command_post.fleet import FleetOrchestrator, Phase
from living_map_command_post.mock_robot import MockRobot
from living_map_command_post.watchdog import RobotWatchdog, LIVE, LOST, UNKNOWN


class Clock:
    def __init__(self): self.t = 0.0
    def __call__(self): return self.t


def mem(bid, etype, sev=3, conf=0.9, resolved=False):
    return {"beacon_id": bid, "event_type": etype, "severity": sev, "confidence": conf,
            "freshness": "FRESH", "age_s": 1.0, "roles": ["STANDOFF"] + (["RESOLVED"] if resolved else [])}


class World:
    """Fleet + mock robots + watchdog wired like the command post would."""
    def __init__(self, memories, **robot_kw):
        self.clock = Clock()
        self.mem = {m["beacon_id"]: m for m in memories}
        self.wd = RobotWatchdog(15, self.clock)
        self.robots = {"firebot": MockRobot("firebot", self.resolve, **robot_kw.get("firebot", {})),
                       "executor": MockRobot("executor", self.resolve, **robot_kw.get("executor", {}))}
        self.fleet = FleetOrchestrator(clock=self.clock)
        self.log = []

    def resolve(self, bid):
        self.mem[bid]["roles"].append("RESOLVED")

    def tick(self, dt=1.0):
        self.clock.t += dt
        views = {}
        for rid, r in self.robots.items():
            r.step()
            tel = r.telemetry()
            if tel is not None:
                self.wd.report(rid)
            views[rid] = dict(tel or {}, comms=self.wd.status(rid))
        self.apply(self.fleet.update(list(self.mem.values()), views))

    def apply(self, actions):
        for a in actions:
            self.log.append(a)
            if a[0] == "dispatch":
                assert self.robots[a[1]].brief(a[2])
            elif a[0] == "stop":
                self.robots[a[1]].stop()

    def run(self, n=60):
        for _ in range(n):
            self.tick()
            if self.fleet.phase in (Phase.COMPLETE, Phase.FAILED):
                break


def scene():
    return [mem(1, 4, 5), mem(2, 1, 3), mem(3, 1, 4), mem(4, 2, 4), mem(5, 3, 2)]


def test_watchdog_lost_and_recovery():
    c = Clock(); w = RobotWatchdog(15, c)
    w.register("a"); assert w.status("a") == UNKNOWN
    w.report("a"); assert w.status("a") == LIVE
    c.t = 15; assert w.status("a") == LIVE
    c.t = 15.5; assert w.status("a") == LOST
    w.report("a"); assert w.status("a") == LIVE
    assert [e[2] for e in w.events] == [LIVE, LOST, LIVE]


def test_full_staged_mission_fire_before_victims_priority_order():
    w = World(scene())
    w.apply(w.fleet.start(list(w.mem.values())))
    w.run()
    assert w.fleet.phase == Phase.COMPLETE
    assert w.log == [("dispatch", "firebot", [1]), ("dispatch", "executor", [3, 2])]  # severity 4 before 3
    r = w.fleet.snapshot()["results"]
    assert r == {"fire_resolved": True, "victims_resolved": True,
                 "fire_robot_returned": True, "rescue_robot_returned": True}
    # gas / blocked path are constraints, never dispatched or resolved
    assert "RESOLVED" not in w.mem[4]["roles"] and "RESOLVED" not in w.mem[5]["roles"]


def test_rescue_not_dispatched_before_firebot_confirms_return():
    w = World(scene(), firebot={"return_steps": 8})
    w.apply(w.fleet.start(list(w.mem.values())))
    for _ in range(8):
        w.tick()
    assert w.fleet.phase == Phase.FIRE_RETURN
    assert all(a[1] != "executor" for a in w.log)


def test_resolved_events_not_redispatched():
    scene = [mem(1, 4, resolved=True), mem(2, 1, resolved=True)]
    w = World(scene)
    assert w.fleet.start(list(w.mem.values())) == []
    assert w.fleet.phase == Phase.COMPLETE


def test_firebot_fails_to_resolve_fire():
    w = World(scene(), firebot={"fail_on": 1})
    w.apply(w.fleet.start(list(w.mem.values())))
    w.run()
    assert w.fleet.phase == Phase.FAILED
    assert w.fleet.results["fire_resolved"] is False
    assert all(a[1] != "executor" for a in w.log)


def test_firebot_fails_to_return_blocks_rescue():
    w = World(scene(), firebot={"return_fails": True})
    w.apply(w.fleet.start(list(w.mem.values())))
    w.run()
    assert w.fleet.phase == Phase.FAILED
    assert w.fleet.results["fire_robot_returned"] is False
    assert w.fleet.results["fire_resolved"] is True  # objective result kept separate from return
    assert all(a[1] != "executor" for a in w.log)


def test_rescuebot_partial_mission_and_failed_return_reported_separately():
    w = World(scene(), executor={"unreachable": (2,), "return_fails": True})
    w.apply(w.fleet.start(list(w.mem.values())))
    w.run()
    assert w.fleet.phase == Phase.COMPLETE
    r = w.fleet.results
    assert r["victims_resolved"] is False and r["rescue_robot_returned"] is False


def test_comm_loss_pauses_and_never_completes_objectives():
    w = World(scene())
    w.apply(w.fleet.start(list(w.mem.values())))
    w.tick()  # one valid report first
    w.robots["firebot"].muted = True
    for _ in range(40):
        w.tick()
    assert w.fleet.phase == Phase.FIRE and w.fleet.paused_reason == "firebot COMMUNICATION_LOST"
    assert w.fleet.results["fire_resolved"] is None
    w.robots["firebot"].muted = False
    w.run()
    assert w.fleet.phase == Phase.COMPLETE and w.fleet.paused_reason is None


def test_emergency_stop_halts_and_does_not_auto_resume():
    w = World(scene())
    w.apply(w.fleet.start(list(w.mem.values())))
    w.tick()
    w.apply(w.fleet.halt())
    assert w.robots["firebot"].state == "E_STOPPED"
    for _ in range(30):
        w.tick()
    assert w.fleet.phase == Phase.HALTED
    assert all(a[0] != "dispatch" or a[1] == "firebot" for a in w.log)
    assert w.fleet.start(list(w.mem.values())) == []  # start is refused while halted


def test_incomplete_brief_rejected_by_mock_robot():
    assert MockRobot("x", lambda b: None).brief([]) is False
