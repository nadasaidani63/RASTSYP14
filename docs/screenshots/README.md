# Command post screenshots

All three images are the real dashboard (`src/living_map_dashboard`) on the demonstration arena,
captured from the standalone simulator (`./scripts/run_standalone.sh`) on 5 December 2026 after a
full automatic run (Writer drives the video route and returns home): the fire robot put the fire out, the RescueBot assisted
both victims in priority order, and every handled event was marked resolved. The map is drawn
north-up, like the arena video and [the arena drawing](../figures/arena.png).

| Image | View |
|---|---|
| ![Command post](command_post.png) | **Command post** (`http://localhost:8081`): read-only live map, the three robots with telemetry and battery, the mission (who, what, how) and the living memories, each with its guidance ("1.9 m SSW to victim · corridor"), roles and freshness. |
| ![Simulation harness](simulation_harness.png) | **Simulation harness** (`http://localhost:8081/harness`): the same live view plus everything outside the system itself: event placement for the next run, fault injection (destroy or immobilise the Writer, destroy a beacon, cut the satellite link) and restart settings. |

What the map shows: the Writer's SLAM map, beacons by role (◆ junction, ■ entrance), dashed
guidance from each event beacon to its event, resolved events ticked ("OUT", "ASSISTED"), keep-out
zones of unresolved hazards, radio routes to the gateway (teal lines) and every robot's trail.

| Image | View |
|---|---|
| ![E-STOP in the standalone simulation](standalone_estop.png) | **Standalone simulation** with the E-STOP engaged: the banner reports which robots heard the radio broadcast, robots show `E-STOP`, motion commands are disabled. Header badge "Standalone sim". |
