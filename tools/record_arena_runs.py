#!/usr/bin/env python3
"""Record the three Writer outcomes on the demonstration arena (standalone simulator).

    python3 tools/record_arena_runs.py

Runs the full automatic demo once per Writer outcome (destroyed, stuck, return) with the
project's real command post, gateway, beacon protocol and radio mesh against the standalone
simulator (grid robot motion, no ROS/Gazebo), and writes to docs/results/:
  arena_<outcome>.log          one line every 2 simulated seconds
  arena_<outcome>_state.json   final gateway snapshot (robots back at the entrance)
  ../diagrams/results.svg      time to objectives complete, per outcome
  ../diagrams/mission_maps.svg the return run on the arena: map, routes, events
"""
from __future__ import annotations

import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
for package in ("living_map_beacons", "living_map_radio", "living_map_gateway", "living_map_executor",
                "living_map_writer", "living_map_link_sim", "living_map_command_post", "living_map_standalone"):
    sys.path.insert(0, str(ROOT / "src" / package))

import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

from living_map_standalone.server import Runtime  # noqa: E402

OUT = ROOT / "docs" / "results"
NAMES = {1: "VICTIM", 2: "GAS", 3: "BLOCKED", 4: "FIRE"}


def line(rt) -> str:
    s = rt.state.snapshot()
    r = s.get("robots", {})

    def rob(k):
        x = r.get(k, {})
        return f"{x.get('state', '?')} ({x.get('x', 0):.1f},{x.get('y', 0):.1f})"
    w = r.get("writer", {})
    mem = s.get("memories", [])
    events = sorted({f"{NAMES.get(m.get('event_type'), '?')}{'*' if 'RESOLVED' in (m.get('roles') or []) else ''}"
                     for m in mem if m.get("event_type")})
    phase = s.get("demo_control", {}).get("phase", "?")
    return (f"{rt.sim.t:6.0f}s {phase} | W {rob('writer')} bat={w.get('battery', 0):.0f} | "
            f"E {rob('executor')} | F {rob('firebot')} | mem={len(mem)} events={events}")


def run(outcome: str) -> dict:
    rt = Runtime(speed="very_fast")
    while not rt.state.snapshot().get("robots", {}).get("writer") and rt.sim.t < 30:
        rt.step()
    rt.demo.request("full_demo", outcome=outcome)
    start, lines, complete_at, next_log = rt.sim.t, [], None, rt.sim.t
    while rt.sim.t - start < 1500:
        rt.step()
        if rt.sim.t >= next_log:
            lines.append(line(rt))
            next_log += 2.0
        if complete_at is None and rt.demo.phase == "COMPLETE":
            complete_at = rt.sim.t - start
            lines.append(f"{rt.sim.t:6.0f}s OBJECTIVES COMPLETE: {rt.demo.message}")
        if complete_at is not None and rt.demo.verified_fleet.phase.value == "COMPLETE":
            lines.append(line(rt))
            lines.append(f"{rt.sim.t:6.0f}s FLEET BACK AT THE ENTRANCE")
            break
    snapshot = rt.state.snapshot()
    (OUT / f"arena_{outcome}.log").write_text("\n".join(lines) + "\n", encoding="utf-8")
    (OUT / f"arena_{outcome}_state.json").write_text(json.dumps(snapshot, indent=1), encoding="utf-8")
    resolved = [m for m in snapshot["memories"] if m.get("event_type") in (1, 4) and "RESOLVED" in (m.get("roles") or [])]
    return {"outcome": outcome, "complete_s": complete_at, "end_s": rt.sim.t - start, "snapshot": snapshot,
            "resolved": len(resolved), "phase": rt.demo.phase}


def chart(results: list[dict]) -> None:
    fig, ax = plt.subplots(figsize=(7, 3.2))
    labels = {"destroyed": "Writer destroyed", "stuck": "Writer stuck", "return": "Writer returns"}
    ys = [labels[r["outcome"]] for r in results]
    ax.barh(ys, [r["complete_s"] for r in results], color="#38bdf8", label="objectives complete")
    ax.barh(ys, [r["end_s"] - r["complete_s"] for r in results], left=[r["complete_s"] for r in results],
            color="#cbd5e1", label="robots driving back")
    for y, r in zip(ys, results):
        ax.text(r["complete_s"] / 2, y, f"{r['complete_s']:.0f} s", va="center", ha="center", fontsize=9)
    ax.set_xlabel("simulated seconds from the start of the demo")
    ax.set_title("Demonstration arena (standalone simulator, arena at 8:1): one run per outcome", fontsize=10)
    ax.legend(fontsize=8, loc="lower right")
    fig.tight_layout()
    fig.savefig(ROOT / "docs/diagrams/results.svg")


def mission_map(result: dict) -> None:
    site = json.loads((ROOT / "src/living_map_dashboard/web/site.json").read_text())["sim"]
    snap = result["snapshot"]
    d = lambda x, y: (-y, x)   # north up, as on the dashboard and in the arena video
    fig, ax = plt.subplots(figsize=(7, 7))
    for x1, y1, x2, y2 in site["walls"]:
        (u1, v1), (u2, v2) = d(x1, y1), d(x2, y2)
        ax.plot([u1, u2], [v1, v2], color="#475569", lw=3)
    colors = {"writer": "#0ea5e9", "executor": "#f59e0b", "firebot": "#ef4444"}
    for rid, r in snap["robots"].items():
        h = r.get("history") or []
        if h:
            us, vs = zip(*[d(p[0], p[1]) for p in h])
            ax.plot(us, vs, color=colors.get(rid, "k"), lw=1.6, alpha=0.85, label=f"{rid} (retained route)")
    for m in snap["memories"]:
        et = m.get("event_type")
        u, v = d(m.get("target_x", m["x"]), m.get("target_y", m["y"]))
        if et:
            c = {1: "#16a34a", 3: "#a16207", 4: "#dc2626"}.get(et, "#9333ea")
            ax.plot(u, v, "o", ms=10, color=c)
            ax.annotate(NAMES.get(et, "?") + (" (resolved)" if "RESOLVED" in (m.get("roles") or []) else ""),
                        (u, v), xytext=(6, 6), textcoords="offset points", fontsize=8, color=c)
        else:
            bu, bv = d(m["x"], m["y"])
            ax.plot(bu, bv, "D", ms=4, color="#eab308")
    gu, gv = d(*site["gateway"])
    ax.plot(gu, gv, "s", ms=8, color="#8b5cf6", label="gateway")
    ax.set_aspect("equal")
    ax.set_title("Writer returns: memories and retained routes on the arena (8:1)", fontsize=10)
    ax.legend(fontsize=8, loc="upper right")
    ax.set_xticks([]); ax.set_yticks([])
    fig.tight_layout()
    fig.savefig(ROOT / "docs/diagrams/mission_maps.svg")


def main() -> int:
    OUT.mkdir(parents=True, exist_ok=True)
    results = [run(o) for o in ("destroyed", "stuck", "return")]
    for r in results:
        print(f"{r['outcome']:9s} phase={r['phase']} objectives={r['complete_s']:.0f}s fleet home={r['end_s']:.0f}s "
              f"resolved={r['resolved']}")
    chart(results)
    mission_map(results[-1])
    (OUT / "summary.json").write_text(json.dumps(
        [{k: v for k, v in r.items() if k != "snapshot"} for r in results], indent=1), encoding="utf-8")
    return 0 if all(r["phase"] == "COMPLETE" for r in results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
