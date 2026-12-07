# Ocean-current adaptive subsystem

## What changed

- **Current measurements and units:** `ocean_current_monitor` now maps its
  configured simulated strength range linearly to `current_speed_max_mps`
  (default `0.3 m/s`) and publishes the result as `current_speed_mps` alongside
  the flow-toward compass direction. Strength remains available for
  diagnostics, but the adaptive consumers use speed in meters per second.
- **Flow-aware route selection:** `GetPath` now accepts an opt-in flag, current
  speed, and direction. Pipeline detection can order the detected centerline
  toward the endpoint more aligned with the flow. The extended behavior tree
  runs this setup before pipeline following and falls back to the default path
  if setup fails.
- **Adaptive pipeline following:** A new velocity policy projects current onto
  the pipeline segment, adjusts forward ground speed, corrects cross-track
  error, bounds setpoints, and slows near waypoints. The follower validates
  measurement freshness and speed limits; it falls back to position setpoints
  when current data is unavailable or invalid. The MAVROS position controller
  now also publishes local-frame velocity setpoints.
- **Integration and tests:** Mission configuration is passed to the follower,
  and all five mission profiles set `current_speed_max_mps: 0.3`. Focused tests
  cover the scaling, path ordering, velocity policy, and follower/controller
  behavior. The `suave_bt` README documents the behavior and conventions.

## Verification

- Built `suave_msgs`, `suave_monitor`, `suave`, `suave_bt`, `suave_bringup`, and
  `suave_missions` in the SUAVE container.
- The latest focused package run reported **269 tests, 1 error, 1 failure, and
  35 skipped**; the error/failure were the `suave_bt` `cpplint` test exceeding
  its 120-second timeout. Running `ament_cpplint` separately completed with
  **no problems found**. The `suave_monitor` (14), `suave` (99),
  `suave_missions` (4), `suave_bringup` (4), and BT action-client (24) tests
  passed.
- A live `/diagnostics` check confirmed that simulated strength `1.0` publishes
  `current_speed_mps: 0.3` and direction `0.0°`. All five mission profiles
  were checked for the configured `0.3 m/s` maximum.

## Limitations

- The strength-to-speed mapping is a configurable synthetic scenario, not an
  empirical calibration or a real sensor measurement.
- The current model and vehicle hydrodynamic coefficients are simulation
  parameters, not empirically calibrated measurements. Matched end-to-end
  campaign results and energy or battery savings have not been established.
  See the Gazebo integration section below for the current physics behavior.

## Gazebo current-force integration

- **Existing physics reused:** The pinned `bluerov2_ignition` model already
  loads Gazebo Harmonic's `gz::sim::systems::Hydrodynamics` system on
  `base_link`. That system subscribes to the Gazebo Transport topic
  `/ocean_current`, subtracts water velocity from vehicle velocity, and applies
  its configured hydrodynamic damping wrench. No custom force plugin or
  upstream model edit was needed.
- **Shared current source:** `ocean_current_monitor` now publishes a
  world-frame `geometry_msgs/Vector3` on the ROS topic `/ocean_current` at
  `current_vector_publishing_period` (default `0.1 s`), in addition to
  diagnostics. `simulation.launch.py` bridges it ROS-to-Gazebo as
  `gz.msgs.Vector3d` on the Hydrodynamics system's topic. The vector and
  diagnostics are computed from the same speed and flow-toward bearing:
  north/+Y, east/+X.
- **Repeatable profiles:** `current_profile_mode` selects `sinusoidal` or
  `constant`. All five mission configs now choose a fixed `0.15 m/s` eastward
  current; set `current_constant_speed_mps` and
  `current_constant_direction_deg` for another fixed case. The node's default
  profile remains sinusoidal when no mission config overrides it. The selected
  fixed speed must not exceed `current_speed_max_mps`.
- **Baseline versus adaptive:** The new `current_adaptation_enabled` launch
  argument defaults to `true`. Set it to `false` with
  `bt_executable:=suave_bt_extended` to disable current-aware route and speed
  adaptation while leaving Gazebo's current force enabled. Run both cases with
  the same current profile, vehicle start, mission config, and random seed.
- **Runtime verification:** A headless `simulation.launch.py` smoke test
  confirmed that a `0.15 m/s` eastward ROS vector appeared on Gazebo Transport
  `/ocean_current` with `x: 0.15`, and the AUV's world-frame x position moved
  from `-16.9056 m` to `-16.5282 m` over an 8-second sample
  (`+0.3774 m`). With the monitor publishing zero current, x changed only
  `+0.00014 m` over 8 seconds. `mission.launch.py --show-args` also confirmed
  the `current_adaptation_enabled` argument defaults to `true`. This verifies
  that the simulated current reaches the existing hydrodynamics model and
  produces measurable drift, not that adaptation improves a controlled
  mission.
- **Still to verify:** Matched adaptive-versus-baseline campaign outcomes,
  search/follow performance, and energy or battery savings have not been
  established. Gazebo uses the existing model coefficients, which are not
  empirically calibrated.
- **Matched campaign attempt (2026-11-28):** Prepared a 10-run-per-arm
  comparison using one runner campaign, seed `100`, the same generated
  per-run mission configs, and the same start positions. The only treatment
  difference was `current_adaptation_enabled:=false` versus `true`, with the
  extended BT and fixed current held constant. The run configuration and logs
  are in `711_Results/suave_results/ocean_current_compare_20261128/`.
  The first runner attempt could not start because the container lacked
  `xvfb-run`; after installing it in the temporary container, missions timed
  out before completion. MAVROS reported `connected: false`, repeated
  command-ack timeouts, and the BT repeatedly reported its arming service
  unavailable. Local-output and direct-TCP SITL smoke-test variants also
  failed to establish a connected MAVROS state. No successful `.done` markers
  or mission-result CSV rows were produced, so there is no valid matched
  dataset or statistical comparison to report. Resolve the SITL/MAVROS startup
  connection before retrying the campaign.
- **Battery-measurement limit:** `BatteryMonitor` currently decreases battery
  linearly with elapsed time, independent of thruster load or current. It
  cannot demonstrate propulsion-energy savings; the campaign can only assess
  mission metrics such as search time and distance inspected until a
  load-responsive battery model and recorded battery measurements are added.

## 2026-11-29 verification campaign

- Fixed the pipeline follower lifecycle activation so it no longer performs
  path-service waits or legacy traversal startup inside the lifecycle callback.
  Activation now creates an executor task that loads the path outside the
  callback. The focused follower suite passed **37/37** tests.
- Fixed `mission_metrics.call_service()` so service futures are not awaited by
  re-entering `spin_until_future_complete()` from inside a subscription
  callback. It now waits on a completion event. The `suave_metrics` suite
  passed **13/13** tests.
- A live baseline smoke run was completed successfully. It found the pipeline
  in **42 s** and inspected **27.61 m**. The follower log showed
  `on_activate()`, `Follow pipeline started`, and repeated inspection activity;
  the `mission_metrics/done` run completed without the previous metrics crash.
- A fresh campaign used five baseline runs and five adaptive runs with seed
  `100`, direct TCP SITL, fixed eastward current, and the only arm difference
  `current_adaptation_enabled`.
- The campaign yielded successful completion markers for **baseline runs 0,
  1, 2, and 4** and **adaptive runs 0 and 1**. Baseline run 3, adaptive runs
  2, 3, and 4, and no additional retries timed out or failed before
  `mission_metrics/done`.
- Authoritative run-index sorting was attempted with the repository sorter.
  It recovered adaptive runs successfully as run indices `0..1`. It rejected
  the baseline result as incomplete because recovered indices were `[0, 1, 2,
  4]`, not a permutation of `0..3` for the four result rows. No row was
  deleted or imputed, and no `run_idx` pairing was invented.
- Therefore, this campaign does **not** establish five matched
  baseline/adaptive trials, a statistically valid improvement claim, search
  savings, or battery/energy savings. The raw campaign data and logs remain
  under `711_Results/suave_results/ocean_current_compare_20261128/mode_transition_fix_5runs/`.
- The implementation remains limited by uncalibrated Gazebo hydrodynamic
  coefficients, elapsed-time battery drain, and the campaign's incomplete
  mission completions. Additional successful retries are needed before a
  paired Wilcoxon result or adaptive-versus-baseline effectiveness claim can
  be reported.

### 2026-11-29 follow-pipeline reliability fix

- At the time, the follower gave current-aware velocity control a bounded
  `pipeline_current_control_timeout` (default `12 s`) before falling back to
  the existing position-setpoint path. This was intended to prevent one
  unreachable waypoint from holding traversal indefinitely. The per-waypoint
  timeout was later removed; see the change below.
- Inspection progress now includes the initial local position-to-first-waypoint
  segment, in addition to distances between subsequent waypoints.
- A live adaptive smoke completed successfully after rebuilding `suave`.
  It found the pipeline in `42 s` and reported
  `distance inspected = 7.635941 m`, compared with the prior adaptive
  campaign rows that both reported `0.0 m`.
- The 2026-11-29 smoke log confirmed `Follow pipeline started` and repeated
  `Current-aware waypoint control timed out; falling back to position
  setpoints` messages, demonstrating that the then-existing timeout fallback
  was exercised rather than merely remaining in velocity control.
- Focused follower tests passed `38/38`; combined `suave` and
  `suave_metrics` package tests passed `114/114` (35 skipped).

### Adaptive trial startup failure investigation

- The first monitored adaptive trial did not produce metrics. Its behavior-tree
  log showed the initial `fd_spiral_low` mode transition timing out while
  `f_generate_search_path_node` was still active in `fd_spiral_medium`.
  The tree then entered the battery-recharge branch even though the failure
  was a mode transition, not a low-battery condition. That branch delayed
  search startup by about 102 seconds. Since the mission's 300-second timer
  starts with pipeline search, the runner's 350-second run deadline expired
  before `mission_metrics/done`; the follower never started.
- Added an inverted `battery_level < 0.25` guard before the extended BT's
  recharge sequence. A transient failure in the search/follow sequence can
  now be retried without being misinterpreted as a low-battery request;
  actual low battery still selects recharge.
- Rebuilt `suave_bt` and ran its package tests: **9/9 passed**.
- A single adaptive regression run then completed successfully: pipeline found
  in **43 s**, **7.9366 m** inspected, and `run_0_0.done` recorded. The log
  confirmed current-aware traversal was configured for **0.15 m/s eastward**
  and that the follower started. The existing bounded position-setpoint
  fallback was exercised after current-aware waypoint-control timeouts.
- This confirms the startup/recharge misrouting fix for one adaptive run; it
  is not a five-pair comparison and does not establish a performance advantage.

### Monitored five-pair comparison after the recharge-guard fix

- Ran five one-run baseline/adaptive pairs using seeds `100` through `104`,
  fixed `0.15 m/s` eastward current, and the same `suave_bt_extended` manager.
  Each baseline/adaptive mission-config SHA-256 matched within its pair; all
  ten runners completed successfully and all ten rows reported
  `pipeline found = True` with positive inspected distance. Results and logs
  are under `711_Results/suave_results/ocean_current_compare_20261128/fixed_version_5pairs/`.
- Per-pair metrics:

  | Seed | Search time baseline/adaptive (s) | Distance inspected baseline/adaptive (m) |
  |---:|---:|---:|
  | 100 | 51 / 39 | 26.699 / 8.261 |
  | 101 | 57 / 51 | 23.136 / 6.825 |
  | 102 | 108 / 59 | 11.126 / 6.852 |
  | 103 | 59 / 44 | 22.713 / 7.502 |
  | 104 | 62 / 51 | 22.045 / 7.084 |

- Adaptive search was faster in each pair (median `51 s` versus `59 s`), but
  adaptive inspected distance was also lower in every pair (median `7.084 m`
  versus `22.713 m`; median paired difference, adaptive minus baseline,
  `-15.210 m`). This is a clear inspection-performance regression, not
  evidence of an efficiency improvement.
- Each adaptive follower log recorded **6–7** current-aware waypoint-control
  timeouts followed by position-setpoint fallback. This is the leading
  behavior to investigate before another campaign; positive distance alone
  did not mean the adaptive follower matched baseline inspection progress.
- All five generated mission-config files had the same SHA-256, so the seeds
  did not produce five distinct perturbation configurations. Treat this as a
  descriptive repeated-scenario comparison, not a generalizable five-scenario
  result. Battery/energy savings remain unmeasured because battery drain is
  elapsed-time-based.
- Stop-criterion note: the first pair already showed a large distance gap
  (`26.699 m` baseline versus `8.261 m` adaptive). I continued the batch
  because both runs found the pipeline and had positive distance; that was
  insufficient scrutiny of the paired outcome. No further simulations should
  be launched until the repeated adaptive-control timeouts and reduced
  inspection progress are addressed.

### Controlled single-pair comparison

- Ran one baseline and one adaptive trial sequentially in the same runner
  campaign, using the same generated mission configuration, seed `100`,
  initial pose, fixed eastward current (`0.15 m/s`, `90°`), and
  `suave_bt_extended`. The only treatment difference was
  `current_adaptation_enabled:=false` versus `true`. A thruster failure was
  scheduled at 10,000 seconds (outside the 300-second mission) so it would
  not introduce another active disturbance.
- Both trials completed with `run_0_0.done` and `run_1_0.done`; both found the
  pipeline. The repository sorter recovered run index `0` for each condition
  using experiment indices `0` and `1` and their completion markers.
- Results:

  | Condition | Search time (s) | Distance inspected (m) | Pipeline found |
  |---|---:|---:|---|
  | Baseline | 60 | 22.616 | True |
  | Current adaptive | 58 | 5.385 | True |

- In this pair, adaptive inspected **17.231 m less** (about **76% lower**) and
  found the pipeline 2 seconds sooner. The adaptive follower log records four
  current-aware waypoint-control timeouts followed by position-setpoint
  fallback. This is consistent with the earlier suspected cause, but one
  matched pair is only a pilot result and cannot establish a general effect
  or statistical significance.
- Raw and sorted CSVs, logs, completion markers, and the runner configuration
  are in `711_Results/suave_results/ocean_current_compare_20261204/`. The
  earlier interrupted baseline attempt in that folder has no completion
  marker and is not included in this comparison.

### Removing the current-aware waypoint timeout

- Removed `pipeline_current_control_timeout` and its 12-second per-waypoint
  fallback. Current-aware velocity control now continues until the waypoint
  is reached or the existing mission/action stop policy requests a stop.
- Stale current measurements still trigger the existing position-setpoint
  fallback. This change does not remove mission deadlines, action cancellation,
  or lifecycle-deactivation handling.
- The follower test now verifies velocity control continues beyond 12 seconds
  until the waypoint is reached. The comparison above predates this change;
  no post-change simulation result is established here.
