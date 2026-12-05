#!/usr/bin/env python3
"""Draw the demonstration arena from config/arena/arena.yaml (docs/figures/arena.png).

    python3 tools/arena_map.py [--out docs/figures/arena.png]

Arena coordinates (metres, origin bottom-left) on the axes; the robots' map axes are drawn
at the Writer's start pose. Re-run after editing arena.yaml.
"""
from __future__ import annotations

import argparse
import importlib.util
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Circle, FancyArrow, Rectangle  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("arena_layout", ROOT / "src/living_map_bringup/launch/arena_layout.py")
AL = importlib.util.module_from_spec(spec)
spec.loader.exec_module(AL)

WALL = {"home_room": "#6b7280", "building": "#d9640f", "fire_room": "#6b7280", "victim_room": "#6b7280",
        "entry_corridor": "#6b7280", "end_corridor": "#6b7280", "slab_passage": "#6b7280"}
EVENT = {"VICTIM": ("#16a34a", "Victim"), "FIRE": ("#dc2626", "Fire"),
         "BLOCKED_PATH": ("#a16207", "Blocked path"), "GAS_HAZARD": ("#9333ea", "Gas")}


def draw(arena: dict, out: Path) -> None:
    w, h = arena["size_m"]
    fig, ax = plt.subplots(figsize=(8.2, 8.2), dpi=130)
    ax.add_patch(Rectangle((0, 0), w, h, facecolor="#f3f4f6", edgecolor="#9ca3af", lw=1, ls="--"))
    for group, (x1, y1, x2, y2) in AL.segments(arena):
        ax.plot([x1, x2], [y1, y2], color=WALL.get(group, "#6b7280"), lw=5, solid_capstyle="butt")
    for name, (x0, y0, x1, y1) in AL.obstacles(arena):
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, facecolor="#78716c", edgecolor="#44403c", hatch="//"))
        ax.text((x0 + x1) / 2, (y0 + y1) / 2, name.replace("_", " "), ha="center", va="center", fontsize=8,
                color="white", weight="bold")
    for name, (x0, y0, x1, y1) in AL.walkways(arena):
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, facecolor="#d6d3d1", edgecolor="#78716c", hatch=".."))
        ax.text((x0 + x1) / 2, (y0 + y1) / 2 + 0.07, name.replace("_", " "), ha="center", va="center", fontsize=7,
                color="#44403c")
    # Closed-off middle of the arena: no robot goes there.
    ax.text(1.65, 1.25, "closed off", ha="center", va="center", fontsize=9, color="#9ca3af", style="italic")
    route = [(arena["writer_start"]["x"], arena["writer_start"]["y"])] + [tuple(p) for p in arena["video_route"]["points"]]
    ret = int(arena["video_route"]["return_from"])
    ax.plot([p[0] for p in route[:ret + 1]], [p[1] for p in route[:ret + 1]], color="#2563eb", lw=1.4, ls="-",
            alpha=0.7, label="Writer route")
    seen = set()
    for e in arena["events"]:
        color, label = EVENT[e["type"]]
        ax.add_patch(Circle((e["x"], e["y"]), e["detection_radius_m"], facecolor=color, alpha=0.12, edgecolor=color,
                            ls=":"))
        ax.plot(e["x"], e["y"], "o", ms=11, color=color, label=None if label in seen else label)
        seen.add(label)
        below = e["type"] == "BLOCKED_PATH"
        ax.annotate(e["id"], (e["x"], e["y"]), xytext=(7, -16 if below else 7), textcoords="offset points", fontsize=10, weight="bold",
                    color=color)
    for key, color, label in (("writer_start", "#2563eb", "Writer"), ("executor_start", "#0891b2", "Executor")):
        p = arena[key]
        heading = AL.heading_rad(p)
        ax.add_patch(Rectangle((p["x"] - 0.085, p["y"] - 0.105), 0.17, 0.21, facecolor=color, alpha=0.85))
        ax.add_patch(FancyArrow(p["x"], p["y"], 0.22 * math.cos(heading), 0.22 * math.sin(heading), width=0.015,
                                color="black"))
        ax.text(p["x"], p["y"] - 0.17, label, ha="center", va="top", fontsize=8, weight="bold", color=color)
    b = arena["beacon_stock"]
    ax.plot(b["x"], b["y"], "s", ms=10, color="#f59e0b", label="Beacon stock (5)")
    ax.axhline(arena["entrance_y"], color="#2563eb", lw=1, ls="--")
    ax.text(w - 0.02, arena["entrance_y"] + 0.02, "entrance line", ha="right", va="bottom", fontsize=7,
            color="#2563eb")
    ax.set_xlim(-0.1, w + 0.1)
    ax.set_ylim(-0.1, h + 0.1)
    ax.set_aspect("equal")
    ax.set_xticks([i * 0.5 for i in range(int(w / 0.5) + 1)])
    ax.set_yticks([i * 0.5 for i in range(int(h / 0.5) + 1)])
    ax.grid(color="#d1d5db", lw=0.5)
    ax.set_xlabel("arena x (m), east")
    ax.set_ylabel("arena y (m), north")
    ax.set_title(f"LivingMap demonstration arena ({w:g} m x {h:g} m)")
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.08), ncol=6, fontsize=8, frameon=False)
    fig.tight_layout()
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--arena", default=str(ROOT / "config/arena/arena.yaml"))
    parser.add_argument("--out", default=str(ROOT / "docs/figures/arena.png"))
    args = parser.parse_args()
    draw(AL.load(args.arena), Path(args.out))
    print(f"wrote {args.out}")


if __name__ == "__main__":
    main()
