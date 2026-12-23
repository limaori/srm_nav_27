# ul_wzxt dongshao normal validation

- Active model: dongshao normal.
- Localization: ZLIO front end and Z-Localization back end, continuous prior and loop enabled.
- Prior: `ul_wzxt_dongshao_lio`, Scan Context height 0.207221 m, matching the normal model.
- Speed limit: 4 m/s.
- Route: 34 waypoints, maximum displacement from `missions/ul_wzxt_waypoints.yaml` is 0.291002 m.
- Best recorded complete mission: 18.500133 s, 0 controller recovery entries, no cancelled/reissued mission, no intermediate stop in recorded truth velocity, measured maximum speed 3.9492 m/s. Record `20261223-134730-42f0` in the local debug recordings archive.
- Status: this best run is above the requested 17 s limit. Later parameter trials did not improve it. Preserve the best 18.5 s configuration as the active scene configuration.
- Moving-obstacle sensing, velocity tracking, prediction, and avoidance have not been implemented or verified.

The route and launch configuration are committed with the map bundle. Full telemetry and the mission log remain in the local `.nav_debug` archive.

The recorder's grid samples hit its 12 MB cap, so the raw recording is marked truncated for costmap grids. Mission timestamps, truth velocity, controller velocity, and recovery diagnostics needed for the timing and continuity checks are present.
