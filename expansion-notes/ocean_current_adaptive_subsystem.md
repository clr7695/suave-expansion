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
- Focused tests reported **293 tests, 0 errors, 0 failures, 35 skipped**.
- A live `/diagnostics` check confirmed that simulated strength `1.0` publishes
  `current_speed_mps: 0.3` and direction `0.0°`. All five mission profiles
  were checked for the configured `0.3 m/s` maximum.

## Limitations

- The strength-to-speed mapping is a configurable synthetic scenario, not an
  empirical calibration or a real sensor measurement.
- The monitor publishes diagnostics but does **not** apply current forces in
  Gazebo. End-to-end SITL/Gazebo behavior, energy savings, and battery gains
  have not been verified. A real current source should publish its measured
  `current_speed_mps` and follow the documented flow-toward bearing convention.
