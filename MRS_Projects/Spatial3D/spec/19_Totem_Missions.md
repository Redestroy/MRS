# 19 Totem-referenced missions

Version 0.1, 2026-12-28 (JB, thread "Generate MRS tasks from totem-referenced missions").

## 1. Scope

A GNSS mission (a QGroundControl plan, a GeoJSON line or a shapefile) is re-referenced to **totems**: mapped landmarks that a drone's own sensor can find. Each part of the path is stored as an offset from one totem, so the drone flies the path relative to what it sees and keeps to it when GNSS is biased, drifting or lost. This is the package delivery idea (spec 18) with the reference moved: the position views refer to the nearest totem's distance and direction instead of a landing position.

The research notes JB supplied ("Totem-relative navigation for the MRS task system", "Landmark-relative drone navigation with a swappable sensor") are guidelines. Where they and this spec differ, the MRS spec wins, and the difference is listed for JB's review (§10).

Parts:

| Part | Where | Section |
|---|---|---|
| `mrs_totem`, the generator CLI | `MRSlib/libmrs/tools/mrs_totem/` | §2–5 |
| `V_LMK` view, `TotemProcessor`, the robot-side overlay | `core` (worldview) | §6 |
| QuadSim totem sensor, barometer, GNSS faults | `sim` | §8 |
| Webots totem camera, GNSS faults, totem worlds | `platforms/webots` | §8.4 |
| `mrs_totem_sim`, the flight harness | `tools/mrs_totem/` | §8.3 |

JB approved D1 (view and processor), D2 (robot-side overlay file), D5 (simulated sensor, QuadSim first) and D6 (GNSS fault scenarios) on 2026-12-28. D3 (track following) and D4 (per-task fallback) are not built (§11).

## 2. The generator

`mrs_totem` only reads and writes files. Each step of the research workflow writes its own file, so it can be checked and re-run alone:

| Command | In | Out |
|---|---|---|
| `overlay <world.geojson> --header H.mrs` | GeoJSON points, one per totem | `totems.json`: the normalized overlay (§3) |
| `mission <plan\|geojson\|shp> --header H.mrs` | the GNSS mission | `mission.json`: waypoints in ENU with speed and actions (§4) |
| `curve <mission> <totems> --sensor S.json` | mission, overlay, the **assumed** sensor profile | `curve.json`: the totem curve (§5) |
| `task <curve> <totems> --sensor S.json` | curve, overlay, the **drone's** sensor profile | `.mrsl` with one task (§7), or a refusal (exit 3) |
| `all <mission> <world> --header H --sensor S --out-dir D [--drone-sensor S2]` | all of the above | `N.totems.json`, `N.mission.json`, `N.curve.json`, `N.mrsl`, `N.used_totems.json`, `N.totems.csv` (robot-side overlay, §6.3), `N.refusal.json` when rules fail |
| `back <curve> <totems>` | a curve | the path rebuilt from the curve (round-trip check) |

Exit codes: 0 done, 1 input error, 2 bad arguments, 3 the task was refused. `--force` writes the task despite rule failures and records them in the timeline's comment. Example inputs are in `MRS_Projects/Spatial3D/experiments/totem/`.

The mission header (`H_M`, spec 06 §6) gives the geo reference. Everything is converted to the mission's ENU frame (spec 00 §3).

## 3. Overlay

Input: GeoJSON `Point` features. Properties: `id` (required), `type` (required), `height_datum` (`ref`, `amsl`, `ellipsoid`; default `ref`), `position_sigma` (m, default 1; or `sigma_h`, `sigma_v`), `reference_point`, `shape_model`, `detectable_by` (sensor name to `{range_m, elevation_min_deg, elevation_max_deg}`), `last_verified` (YYYY-MM-DD).

* Heights become metres above `alt0` (C1). `amsl` subtracts `alt0`. `ellipsoid` needs `--geoid-offset N`, since MRS has no geoid model, and is refused without it.
* Ids are made safe for field paths (C7): lower case, other characters become `_`, a leading digit gets a `t` in front, and duplicates get `_2`, `_3`. The output keeps `source_id`.
* `last_verified` older than `--max-age-days` (365) before `--today` marks the totem `stale`. `curve --drop-stale` leaves stale totems out. Otherwise the tool only warns.
* `nearest_same_type` is the distance to the nearest totem of the same type, for the ambiguity rule.

## 4. Mission

* QGroundControl `.plan`: `NAV_WAYPOINT` (16), `LOITER_TIME` (19, its hold), `LOITER_UNLIM` (17), `TAKEOFF` (22), `RTL` (20), `LAND` (21), `DO_CHANGE_SPEED` (178), `DO_DIGICAM_CONTROL` (203), `IMAGE_START_CAPTURE` (2000), and the waypoints of survey `ComplexItem`s. Frames 0/5 are AMSL. 3 and 6 are relative to home. 10 and 11 (terrain) are read as relative, with a warning. Speed comes from `hoverSpeed`, then `cruiseSpeed`.
* GeoJSON `LineString` with properties `speed`, `altitude`, `height_datum`, `land`.
* Shapefile `.shp` (Point, PointZ, PolyLine, PolyLineZ, MultiPoint) with an optional `.dbf` (`seq`/`order`, `alt`/`altitude`/`height`, `speed`, `hold`). A `.prj` with a projected CRS is refused: only geographic coordinates are read.
* Consecutive duplicate positions are dropped. A mission needs at least 2 waypoints.

## 5. The totem curve

The path is cut into segments. Each segment is flown relative to one totem, and a curve point stores `r = P(s) − T`. Inside a segment, one totem stays the reference.

1. **Nearest totem.** On each straight leg A→B the switch between totems T1 and T2 is the Voronoi breakpoint `u = (½(|T2|² − |T1|²) − A·(T2 − T1)) / ((B − A)·(T2 − T1))`, computed horizontally.
2. **Rules.** A totem may anchor a stretch only where it passes all of these. Stretches that fail are excluded for that totem, and the assignment is redone (at most `max_iterations`):
   * *type*: the sensor profile recognizes the totem's type;
   * *range*: 3D distance ≤ the profile's range for that type (the totem's `detectable_by` overrides it);
   * *view*: elevation inside the profile's limits, and azimuth inside its FOV relative to travel;
   * *ambiguity*: a totem whose nearest same-type neighbour is closer than 2 × gate is refused when the sensor cannot report ids. Gate = `gate_k × sqrt(σ_map² + σ_sensor² + σ_nav²)`;
   * *min_length*: a segment shorter than the switch distance (speed × (latency + confirm time)) is merged into a neighbour;
   * *overlap*: when the next totem cannot be confirmed before the switch, the segment's speed is lowered (down to `min_speed`), and refused below it.
3. **Gaps.** Where no totem passes, the stretch is a gap, flown as plain ENU legs on the robot's own position. A gap longer than the profile's `max_coast_s × speed` after the first segment is a rule failure (`coast`).
4. **Look-ahead.** Each segment records when to start looking for the next totem (`look_ahead_s`) and its largest distance (`far_distance`).

The worked example of the research note (T1 (10, 20), T2 (90, −30), T3 (180, 25), path (0, 0) → (200, 0)) gives breakpoints at 53.125 m and 133.472 m. That is a unit test.

## 6. On the robot

### 6.1 View `V_LMK`

`V_LMK stamp type totem az el range sigma_az sigma_el sigma_r fused`

| Slot | Meaning |
|---|---|
| `id type` | the landmark class, for example `power_pole` |
| `id totem` | the totem id when the sensor can tell, `_` when not |
| `num az` | azimuth, rad, clockwise from north (the heading convention, spec 00 §3) |
| `num el` | elevation, rad, up positive |
| `num range` | m |
| `num sigma_az`, `sigma_el`, `sigma_r` | standard deviations; −1 = not measured |
| `num fused` | 1 when the sensor already brought the observation to "now" |

Version 1 needs direction and range. An observation without range (bearing-only) is counted in `totem.unsupported` and ignored.

### 6.2 `TotemProcessor`

* **Association.** An observation is matched against the overlay by id when it has one, else by type and predicted position:
  * a totem already tracked: the innovation against its own prediction, gate `gate_k × sqrt(2σ_m² + σ_t²)`, with `σ_t = sigma_track + sigma_track_rate × (time since its last observation)`;
  * a new totem while another is tracked (the **baseline check**): `(m_j − m_i) − (T_j − T_i)`, which does not depend on GNSS. Its size is written as `totem.<id>.residual`;
  * a new totem with nothing tracked (**acquire**): it must agree with `pose.enu` (GNSS) within `gate_k × sqrt(σ_map² + σ_m² + σ_gnss²)`.

  Two candidates inside their gates without an id (a lookalike) reject the observation (`totem.rejected`).
* **Fields.** `totem.<id>.rel.enu` (vec3, the drone relative to the totem, the research note's `q`), `totem.<id>.range`, `totem.<id>.residual`, and the counters `totem.matched`, `totem.rejected`, `totem.unsupported`. The `rel` fields are brought forward with the velocity (§6.4) every tick. They are stamped with the last observation, so `max_age` of `totem` = `coast_s` (5 s) is the coast limit (C9). A leg whose totem goes stale fails with `MISSING_FIELD`.
* **Position source.** The processor offers `pose.enu` as source `totem`, ranked after `gnss` and `local`. When GNSS is lost the robot keeps flying on totems. It also offers `vel.enu` as source `totem`, but only while its own pose is the one in use.

### 6.3 Robot-side overlay (D2)

The robot loads the totems it may meet from a CSV file, `id,type,x,y,z,sigma_h` in the mission's ENU, with `#` comments. `mrs_totem all` writes it as `N.totems.csv` with the totems the task uses, and `ParseTotemCsv` reads it into `TotemConfig::map`. The task itself refers to totems only by id (C6).

### 6.4 Totem navigation filter

When the robot's position comes from totems, the velocity must not come from `KinematicsEstimator` (which differentiates `pose.enu`). That would close a loop, pose → velocity → propagation → pose, which runs away on the first noisy fix (found in the outage test: 35 m/s after one fix). So the processor keeps its own filter:

* the fixes `T + q` of one sensor frame are averaged into one update of an alpha-beta filter (α 0.4, β 0.1);
* between fixes, while the totem pose is in use, the attitude gives the horizontal acceleration less drag, `a = g·tan(tilt) − k·v` (the multicopter law the FCU commands with; `nav_tilt`). The drag `k` is learned while GNSS is in use, from the tilt, `acc.enu` and `vel.enu` (low-pass, `drag_tau_s` 3 s). Without it the tilt that only holds cruise speed reads as acceleration, and at a 5 Hz fix rate the velocity estimate ran 1.5 m/s ahead in Webots until the Mavic flipped;
* height and climb rate come from a barometer when the robot has one (`alt.amsl` source `baro`), because the elevation angle is the noisiest axis of a fix;
* while GNSS (or an autopilot's velocity) is there, its velocity is used, and the filter only follows the fixes, so the switch to totems is smooth.

`KinematicsEstimator` now starts over when the `pose.enu` source changes, because the jump between two sources is not motion. When GNSS stops, the last fix stays in use until it is `max_age` (0.5 s) old, so the switch to totems comes 0.5 s late, with a jump of the GNSS error at that moment.

## 7. The task

One `T_S` per mission (C4). Its legs are bound by `R_K`, so one robot flies it whole (spec 12 §2.1). Only existing codes are used:

```
T_1: T_S op.1 1 0 C_1 C_2 T_1..n/
T_1: T_A ... C_P3 <start ENU> ...                  Acquire: an ordinary fly-to the start, on GNSS
T_k: T_B 0 1 0 C_1..3 R_1 T_1/                     one leg per curve piece, relative to totem t_i
  C_1: C_? airborne T      C_2: C_N
  C_3: C_L 1 { C_m totem.t_i.rel.enu.x eq ex tol, C_m totem.t_i.rel.enu.y eq ey tol, C_m pose.enu.z eq z tol }
  R_1: R_K <previous leg>
  T_1: T_P ... A_MAP any { A_FN A_PXY F_L(ex + pose.enu.x − totem.t_i.rel.enu.x), F_L(ey + pose.enu.y − totem.t_i.rel.enu.y) }
                     any { A_PZY z yaw }
```

The setpoint makes the totem-relative error zero in whatever frame `pose.enu` is in, so a GNSS bias or drift moves the robot's own position estimate and the setpoint together, and the path stays put. A hold (`LOITER_TIME`) becomes a leg that ends on `C_W`. Camera and land actions become `T_A` atomics bound by `R_K`. Gaps are ENU legs (`A_PXY` directly). `--frame gnss` writes the same mission as ENU legs everywhere, for comparison.

The tool reads the drone's sensor profile, checks the rules (§5) for it, and refuses the task with a report naming the segment and rule when they fail (C5). Sensor profiles (JSON): `name`, `sensor_type`, `types`, `range_m`, `azimuth_fov_deg`, `elevation_min_deg`, `elevation_max_deg`, `id_capable`, `rate_hz`, `latency_s`, `confirm_s`, `sigma_m`, `max_coast_s`.

## 8. Simulation

### 8.1 QuadSim totem sensor

Device `totem.sim` (`D_S`, port `totem`, address `"totem sensor"`). At `rate_hz` it reports every landmark of the simulated world within `range_m` and `elevation_min`/`elevation_max` as `V_LMK` lines, stamped at measurement and delivered `latency_s` later. Parameters: `range_m` (80), `noise_range_m`, `noise_dir` (rad, uniform noise), `report_id` (1: ids, 0: type only), `miss` (probability), `latency_s`. `Team` adds the device and port when `TeamConfig::totems` is set.

### 8.2 GNSS faults and barometer

`QuadParams` has `gps_bias` (m), `gps_drift` (m/s, grows from t = 0) and `gps_outages` (time windows with no fix). QuadSim also serves `"altimeter"` (true altitude AMSL) for a `baro.webots` device. The flight harness adds one with `FlightSpec::barometer`, since the stock Mavic has none (spec 04 §3.1), and without it a GNSS outage also loses the height.

### 8.3 Flight harness and runner

`Totems::Fly(FlightSpec)` flies one robot (the spec examples' Mavic, with the totem sensor) through a timeline, in a world whose totems may differ from the robot's overlay, and returns the metrics of the research note's verification table: done, time, largest and mean distance from the mission path, signed lateral offset per segment, baseline residual per totem, matched and rejected counts, failures and attempts.

`mrs_totem_sim <task.mrsl> <curve.json> <totems.json> --header H.mrs` runs it from files. Options: `--world` (the true totems), `--map` (the robot's CSV), `--range`, `--noise-range`, `--noise-dir`, `--rate`, `--latency`, `--ids`, `--gps-bias X,Y`, `--gps-drift VX,VY`, `--gps-outage T0,T1`, `--barometer`, `--blind T0,T1` (no observations), `--time-limit`, `--track FILE.csv`. It prints the metrics as JSON, and exits 0 when the task was done and 4 when it was not.

### 8.4 Webots

* **Totem camera.** A Webots `Camera` with a `Recognition` node, on a port with `mode totem`, is the totem sensor (`totem.webots`, the same `TotemSensor`): every recognized object whose `model` is `<type>` or `<type>:<id>` becomes a `V_LMK` line. The direction is turned into ENU with the inertial unit and the mount's `tilt` (rad about the body's y axis; 1.5708 looks straight down). The camera frame is x forward, y left, z up. Recognition is exact, so `noise_range_m` and `noise_dir` add uniform noise; `report_id 0` drops the id.
* **GNSS faults.** The `gps` port takes `bias_e`, `bias_n` (m), `drift_e`, `drift_n` (m/s) and `outage_start`, `outage_end` (s).
* **Robot files.** `mavic_totem_webots.mrsd` and `.mrsp` (spec examples): the Mavic with a barometer and the totem camera. `mrs_uav --totems overlay.csv` loads the robot-side overlay.
* **Worlds.** `platforms/webots/worlds/make_totem_world.py` writes a world from the overlay, the header, the timeline and the robot's CSV: the totems as Solids at their positions (optionally moved, or with lookalikes), the Mavic with an Altimeter and a downward recognition camera (64 × 64 px, field of view 2.7 rad), the issuer, and a port map with the scenario's GNSS faults. `mavic_totem_drift.wbt` and `mavic_totem_outage.wbt` are the worked example with drift and with an outage. They fly in Webots R2025a (§9).

## 9. Tests

`tests/totem/test_totem.cpp` holds the tool's unit tests: the worked example (breakpoints, offsets), the round trip, coverage after removing a totem, ambiguity, view, type, overlap, refusal, the task structure, QGC heights, GeoJSON datums, shapefiles and overlay ids and staleness.

`tests/totem/test_totem_flight.cpp` flies the worked example in QuadSim (200 m at 20 m height, sensor range 80 m, 2 Hz, 1° direction noise unless stated):

| Scenario | Result (2026-12-28) |
|---|---|
| Straight flight, correct map | done; largest distance from the path 0.57 m |
| GNSS drift 0.08 m/s per axis (5 m at the end), totem frame | 0.95 m |
| Same drift, `--frame gnss` | 3.5 m, growing with the drift |
| Map error: T2 is 2.24 m from its map position (0.3° noise) | residual 2.43 m; segment 2 is shifted 1.07 m on average (the legs aim at T2 + offset, so the shift grows along the leg, §10 C10) |
| A lookalike pole 4 m from T2, no ids | rejected (ambiguity), 0.33 m |
| Sensor blind 3 s | coasts, done |
| Sensor blind 35 s | the leg fails with `MISSING_FIELD` after the 5 s coast; the task goes back to the pool and is flown again once totems are visible (2 attempts) |
| Another sensor: ids, 5 Hz, 0.3 s latency, 100 m | 0.13 m |
| GNSS lost from 22 s, with barometer | done on totems; 0.57 m (the largest value is from the GNSS part); 56 s instead of 43 s; the along-track estimate runs up to 3 m ahead, since the filter does not model drag |
| GNSS lost from 22 s, no barometer | the FCU loses its state (no height source) and the robot lands |
| The Webots robot files (`mavic_totem_webots`: camera totem sensor at 5 Hz, 0.3° noise, barometer), GNSS lost from 22 s | done; 0.08 m |

Webots R2025a on JB's workstation (2026-12-28, commit b0f13a52, `make_totem_world.py` worlds, camera totem sensor at 5 Hz):

| World | Result |
|---|---|
| `mavic_totem_clean.wbt` (no GNSS faults) | done, 56.2 s; largest distance from the path 1.10 m |
| `mavic_totem_drift.wbt` (GNSS drifts 0.08 m/s per axis; the GNSS estimate is 12.6 m off at the end) | done, 56.5 s; 1.51 m |
| `mavic_totem_outage.wbt` (no GNSS from 22 s) | done, 56.2 s on totems and the barometer; estimate within 0.22 m of the truth (mean 0.08 m), velocity within 0.5 m/s |

Found and fixed on the way: the robot's done message was lost beyond the 200 m radio range (now 1000 m); the camera port slowed the shared inertial unit to 5 Hz (takeoff flips); recognition frames were paired with a later attitude; the filter read the cruise tilt as acceleration (drag, §6.4). Open: in Webots the GNSS estimate is about 1.9 m off in y at x ≈ 45 m with no fault set, so Webots' WGS84 conversion and the MRS one differ; the handover still slows the robot to about 2 m/s for a few seconds (the 0.5 s stale GNSS, §6.4).

## 10. Differences from the research notes (for JB's review)

| # | The notes | MRS (what is done) |
|---|---|---|
| C1 | GeoJSON heights above the ellipsoid | heights above `alt0` (spec 00, spec 11 §4.1); `ellipsoid` needs `--geoid-offset` |
| C2 | tangent plane with height kept apart | exact WGS-84 ENU horizontally, height above `alt0` (same result) |
| C3 | azimuth clockwise from north, degrees | radians; azimuth uses the heading convention (clockwise from north) |
| C4 | one task with segments inside | one `T_S` of `R_K`-bound legs; a switch is the next leg on the next executor tick |
| C5 | the task is packaged for one drone and refused otherwise | `task` checks one profile and refuses; the task names only fields, so any robot with a matching sensor can take it |
| C6 | the task carries its totems | no record kind exists; totems are a robot-side file (D2) |
| C7 | free-form ids | safe ids, with `source_id` kept |
| C8 | per-segment fallback (hold, return, land) | MRS default: the task fails, the robot holds at its layer (D4 not built) |
| C9 | coast = dead reckoning up to a limit | `max_age` of `totem` = coast limit |
| C10 | steer to the nearest curve point (cross-track) | legs aim at the leg end relative to the totem; a map error shifts a leg gradually, not as a 2 m step (D3 not built) |
| C11 | speed is part of each leg | used for the overlap rule only; the setpoints carry no speed (D3) |
| C12 | (not in the notes) GNSS-denied flight | the totem pose needs its own velocity filter (§6.4) and a barometer for height |

## 11. Not built (to propose)

* D3: registry functions for cross-track following with a speed (`totem_track_x`, `_y`), which would also enforce C11 and give the research note's map-error result.
* D4: a per-task fallback on totem loss (hold, return, land).
* Bearing-only observations (range −1).
