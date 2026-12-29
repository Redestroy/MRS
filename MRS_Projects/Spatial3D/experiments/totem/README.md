# Totem missions: example inputs (spec 19)

| File | What |
|---|---|
| `header.mrs` | mission header (geo reference 56.9496, 24.1052, alt0 10 m) |
| `world_worked.geojson` | the research note's worked example: T1, T2 (power poles), T3 (mast, `last_verified` 2025-06-01, so it is flagged stale) |
| `mission_worked.plan` | QGroundControl plan: takeoff, (0, 0) → (200, 0) at 20 m, 3 s hold at the end |
| `sensors/camera_down.json` | downward camera, 80 m, type only |
| `sensors/camera_short.json` | 45 m, 5 s coast: refused on this mission (range rule) |
| `sensors/radio_df.json` | radio direction finder with ids, 300 m |

Generate and fly (from the build folder):

```
tools/mrs_totem/mrs_totem all mission_worked.plan world_worked.geojson --header header.mrs \
    --sensor sensors/camera_down.json --out-dir out --name worked --today 2026-12-28
tools/mrs_totem/mrs_totem_sim out/worked.mrsl out/worked.curve.json out/worked.totems.json \
    --header header.mrs --map out/worked.totems.csv --gps-drift 0.08,0.08
tools/mrs_totem/mrs_totem_sim out/worked.mrsl out/worked.curve.json out/worked.totems.json \
    --header header.mrs --gps-outage 22,1000 --barometer --track out/outage.csv
```

`--drone-sensor sensors/camera_short.json` on `all` shows a refusal (exit code 3, `out/worked.refusal.json`).
