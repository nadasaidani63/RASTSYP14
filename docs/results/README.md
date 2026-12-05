# Recorded runs on the demonstration arena

These files record the full automatic demonstration on the arena (`config/arena/arena.yaml`), once
per Writer outcome. They were made on 5 December 2026 with `python3 tools/record_arena_runs.py`:
the project's real command post, gateway translation, beacon protocol and radio mesh, against the
**standalone simulator** (grid robot motion with ideal localisation, no ROS, Gazebo or Nav2). The Writer drives
the arena video route (guided, the default); `--navigation autonomous` explores by frontiers instead. The
arena is simulated at 8:1 (24 m × 24 m) because the simulated robots are mine-sized.

| Evidence | Writer outcome | Objectives complete | Fleet back at the entrance | Events resolved |
|---|---|---:|---:|---:|
| [Log](arena_destroyed.log) · [snapshot](arena_destroyed_state.json) | Destroyed | 169 s | 188 s | fire + 2 victims |
| [Log](arena_stuck.log) · [snapshot](arena_stuck_state.json) | Stuck (radio stays on) | 169 s | 188 s | fire + 2 victims |
| [Log](arena_return.log) · [snapshot](arena_return_state.json) | Returns home | 179 s | 198 s | fire + 2 victims |

Times are simulated seconds from the start of the demonstration, one run each, not averages. In
every run the Writer recorded both victims (V01 in the building, V02 in the bottom-right room), the
fire (F01) and the collapsed slab (P01); the FireBot put the fire out, the RescueBot assisted both
victims in priority order, every handled event was written back as RESOLVED, and all robots
finished back at the entrance. [`summary.json`](summary.json) holds the same figures.

Gazebo runs (physics, SLAM, Nav2) are made on a ROS 2 Jazzy machine with
`./scripts/run_demo.sh` ([simulation guide](../SIMULATION_GUIDE.md)); the real robots run on the
3 m arena ([arena page](../ARENA.md)).

## Figures

- [results chart](../diagrams/results.svg): the three runs above.
- [mission figure](../diagrams/mission_maps.svg): the return run, north up like the arena video:
  walls, beacons (◆), resolved events and each robot's retained route. The retained route is the
  end of each robot's history, not its complete path.
