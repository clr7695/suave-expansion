# suave_bt

`suave_bt` is the BehaviorTree.CPP managing subsystem for SUAVE. It selects
system modes from diagnostics and coordinates pipeline search, inspection,
thruster recovery, and battery recharge. The standard and extended trees are
defined in `bts/suave.xml` and `bts/suave_extended.xml`.

The extended tree samples ocean-current diagnostics before pipeline
inspection. When current strength is positive, it chooses the pipeline endpoint
whose direction is more aligned with the flow for the first traversal. The
route stays on the detected pipeline centerline. `current_direction` is a
flow-toward compass bearing in degrees (0° north, clockwise); the simulation
maps north to world +Y and east to world +X. This behavior is exclusive to the
extended behavior tree.

The extended tree also enables per-waypoint velocity adaptation in the
pipeline follower. It consumes current diagnostics continuously, slows ground
progress against a head current, uses favorable flow as forward progress, and
corrects cross-track error. Speed setpoints are bounded and tapered near each
waypoint.

The simulation monitor generates normalized `current_strength` values between
`current_strength_min` and `current_strength_max`. It maps that range linearly
to `0` through `current_speed_max_mps` and publishes the converted
`current_speed_mps` in `/diagnostics`. It also publishes the corresponding
world-frame velocity vector in m/s on `/ocean_current`. The simulation launch
bridges that ROS topic to Gazebo Transport, where the BlueROV2 model's existing
Gazebo Hydrodynamics system consumes it and calculates drag from vehicle
velocity relative to the water. North is world +Y and east is world +X. The
default maximum is `0.3 m/s` in the mission configs, a modeled test scenario
rather than a sensor calibration.
The follower consumes only the physical-speed diagnostic, accepts values up
to `current_speed_limit_mps` (default `1.0 m/s`), and falls back to position
setpoints when measurements are missing, stale, or out of range. This monitor
and the Gazebo physics use the same generated current profile. The profiles support both `sinusoidal` and fixed `constant` flow. Mission
configs use a reproducible `0.15 m/s` eastward current by default. Change
`current_profile_mode` to `sinusoidal` for the varying profile, or configure
`current_constant_speed_mps` and `current_constant_direction_deg` for another
fixed current.

The extended BT's current-aware route and speed behavior can be disabled while
leaving the simulated current force active:

```bash
ros2 launch suave_bringup mission.launch.py adaptation_manager:=bt \
  bt_executable:=suave_bt_extended current_adaptation_enabled:=false
```

Set `current_adaptation_enabled:=true` for the adaptive run. Keep the same
mission config and current settings in both runs to compare them fairly.
For a real sensor, publish `current_speed_mps` directly in meters per second
and preserve the flow-toward compass convention.

## Running

Run the standard tree with the legacy lifecycle behavior:

```bash
ros2 launch suave_bringup mission.launch.py adaptation_manager:=bt
```

Run it using ROS 2 actions:

```bash
ros2 launch suave_bringup mission.launch.py \
  adaptation_manager:=bt use_action_server:=true
```

The extended mission supports the same argument:

```bash
ros2 launch suave_bringup mission.launch.py adaptation_manager:=bt \
  bt_executable:=suave_bt_extended mission_type:=suave_extended \
  use_action_server:=true
```

## `use_action_server`

`use_action_server` is a Boolean launch argument and ROS parameter that
defaults to `false`.

- `false`: activating a managed lifecycle node starts its behavior. The BT
  observes legacy completion topics.
- `true`: lifecycle activation only prepares the behavior. The BT sends goals
  to `spiral_search`, `follow_pipeline`, `recover_thrusters`, and
  `recharge_battery`, and uses their action results to determine BT status.

The launch file passes this value to both the managed lifecycle nodes and the
BT mission node. The mission node stores it on the BT blackboard so all action
nodes use the same mode. Do not configure the two sides independently.

For a `suave_runner` campaign, include the argument in the experiment command
in `suave_runner/config/runner/runner_config.yml`:

```json
{
  "experiment_launch": "ros2 launch suave_bringup mission.launch.py adaptation_manager:=bt use_action_server:=true",
  "num_runs": 10,
  "adaptation_manager": "bt",
  "mission_name": "suave"
}
```
