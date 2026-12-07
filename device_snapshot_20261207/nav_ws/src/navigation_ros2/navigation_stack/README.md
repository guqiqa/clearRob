# Navigation Stack

Module status: `V0.6`  
Updated: `2026-09-21`

This directory is the independent navigation module for the cleaning robot.
It is intentionally isolated from the legacy `path_planner` and chassis
control packages while the navigation contract is being stabilized.

## Current scope

- Pure geometry and trajectory template library with no ROS dependency.
- Straight-run and U-turn motion templates.
- Forward-reverse-forward three-point turn for space-limited turning.
- Explicit brake/settle phases and phase-specific reverse/transition limits.
- Smooth N-shift trajectory with automatically selected Bezier handle length.
- Trajectory validation for minimum turn radius, speed and angular velocity.
- Offline trajectory tracker and first-order simulated chassis.
- `ManeuverManager` for intent-to-template selection and profile overrides.
- ROS-free direct navigation MVP with occupancy grid, A* and conservative
  trajectory smoothing.
- ROS-free `MotionRequest` adapter for the future safety-supervisor handoff.
- Motion-command backend contract with `TrajectoryTracker` as the current
  default backend and an external speed-controller adapter shell reserved for
  chassis-team reuse.
- Unit tests that can run without a chassis, IMU, RTK, camera or radar.

## Planned submodules

```text
navigation_stack/
  navigation_stack/
    geometry.py              # Pose and trajectory primitives
    templates.py             # Motion template generation
    validator.py              # Safety and geometry checks
    tracker.py                # Pure tracker and simulated chassis
    obstacle_model.py         # 2D occupancy grid and collision checks
    grid_planner.py           # 8-neighbor A* planner
    path_smoother.py          # Curvature-aware path smoothing
    direct_navigator.py       # Direct navigation decision layer
    motion_backends.py        # Tracker and future speed-controller backends
    motion_request_adapter.py # Future MotionRequest data adapter
    localization_adapter.py  # Future unified localization input
    maneuver_manager.py      # Current pure-Python task/template boundary
  tests/
  interfaces/
```

The module must produce trajectory or `MotionRequest` data only. It must not
send CAN frames or bypass `safety_supervisor`.

Every template follows the same contract:

```text
TemplateLimits
  -> parameterized trajectory generation
  -> automatic speed/curvature calculation
  -> validate_template
  -> tracker
  -> MotionRequest (future integration)
```

Real-machine tuning should change the limits and operation profile, not
manually edit trajectory points or template geometry.

## Maneuver manager

The manager is the single pure-Python entry point for motion templates:

```text
ManeuverRequest
  -> intent/template selection
  -> operation profile + template override
  -> parameterized trajectory
  -> validate_template
  -> ManeuverPlan
```

Supported intents currently map as follows:

| Intent | Template | Required geometry |
|---|---|---|
| `RUN_DISTANCE` | `STRAIGHT_RUN` | `distance_m` or `target_pose` |
| `TURN_AROUND` | `U_TURN` | optional `radius_m` |
| `THREE_POINT_TURN` | `THREE_POINT_TURN` | optional `radius_m` |
| `SPACE_LIMITED_TURN` | `THREE_POINT_TURN` | optional `radius_m` |
| `SHIFT_TO_NEXT_ROW` | `N_SHIFT` | `lateral_offset_m` |
| `CHANGE_TO_NEXT_ROW` | `AUTO` | N-shift when lateral offset is known, otherwise U-turn |

The returned `ManeuverPlan` contains the trajectory, the exact template and
tracker limits, final pose and validation result. A future ROS2 Action server
should call this manager instead of reimplementing template selection.

Three-point turns are executed as controlled phases:

```text
FORWARD_TURN
  -> BRAKE_TO_REVERSE
  -> SETTLE_REVERSE
  -> REVERSE_TURN
  -> BRAKE_TO_FORWARD
  -> FORWARD_EXIT
```

The template automatically lengthens braking and restart intervals when
needed to satisfy `max_angular_acceleration`. The tracker does not skip phase
boundaries, uses separate reverse and transition cross-track limits, and
aborts if a transition exceeds its timeout.

## Action contract draft

`interfaces/ExecuteMotionTemplate.action` is the current local draft for the
future ROS2 action. It is intentionally not added to
`cleaning_robot_interfaces` yet. Before moving it there, the team must freeze
the message package dependency, action ownership, cancellation semantics and
the `MotionRequest -> safety_supervisor` handoff.

The action result reports planning/execution status only. It does not grant
the navigation node a direct chassis output path.

## Direct navigation

The first direct-navigation implementation stays ROS-free:

```text
OccupancyGrid
  -> grid_planner A*
  -> path_smoother
  -> DirectNavigator
  -> TrajectoryTracker
```

The occupancy grid supports `FREE`, `OCCUPIED` and `UNKNOWN`, world/grid
coordinate conversion, obstacle inflation, line collision checks and trajectory
collision checks. Unknown cells are blocked by default.

`DirectNavigator` returns one of:

```text
DIRECT_PATH
U_TURN
THREE_POINT_TURN
N_SHIFT
WAIT_FOR_CLEARANCE
ABORT
```

Dynamic obstacles are not bypassed in this MVP. A blocked dynamic-obstacle
state returns `WAIT_FOR_CLEARANCE` and leaves the final stop command to the
future safety path.

## Motion request handoff

`motion_request_adapter.py` is the second-stage ROS-free handoff layer. It
converts `TrajectoryTracker` output into serializable `MotionRequest` data for
the future `/motion/request -> safety_supervisor` boundary. It does not publish
ROS topics and it rejects zero-radius rotation.

The third-stage execution contract routes commands through
`MotionCommandBackend`.  The active backend is `TrajectoryTrackerBackend`,
which preserves the existing `TrajectoryTracker` behavior.  The reserved
`ExternalSpeedControllerBackend` is only an adapter shell for the speed
controller being developed by the chassis-debugging teammate; it must not be
selected as the default until that controller's input, output, limits and
status semantics are frozen.

`NavigationPlanExecutor` wraps a `NavigationPlan` and emits either:

```text
RUNNING MotionRequest
STOP MotionRequest for WAIT_FOR_CLEARANCE
STOP MotionRequest for ABORT/FAILED
STOP MotionRequest for COMPLETED/TIMEOUT/ABORTED tracker states
```

This keeps direct navigation, template maneuvers and safety-layer handoff on
one command contract before the ROS message package is frozen.

The minimum frozen `MotionRequest` contract is:

```text
input:  NavigationPlan + current Pose2D + timestamp + tracker/speed limits
output: request_id, source, sequence, timestamp_s, ttl_s,
        linear_x, angular_z, phase, state, progress, nearest_index,
        stop_required, reason, safety_constraints
```

`WAIT_FOR_CLEARANCE`, `ABORT`, failed plans, completed tracking, timeouts and
aborted tracking all emit zero-speed stop requests.  A request with zero linear
speed and non-zero angular speed is invalid.  `sequence` is monotonically
incremented by the adapter and `ttl_s` must be positive.

Before reusing the external speed controller, confirm whether it consumes full
trajectory points, target pose, curvature, current pose or current speed;
whether it outputs `linear_x/angular_z`, wheel speed or another chassis target;
whether it owns ramping, low-speed deadzone, limiting and braking; whether it
reports running/completed/timeout/failure/emergency states; and whether it can
be called ROS-free or requires a ROS2 node wrapper.

## Run the standalone tests

```text
python -m unittest discover -s tests -v
```

## Integration boundary

```text
Task intent
  -> maneuver_manager
  -> trajectory template
  -> MotionCommandBackend (TrajectoryTrackerBackend by default)
  -> MotionRequest
  -> safety_supervisor
  -> chassis_adapter
```

The initial implementation uses a local coordinate frame and does not assume
that RTK, INS or any particular chassis firmware protocol is available.
Generated trajectories must pass `validate_trajectory` before a future tracker
is allowed to convert them into `MotionRequest` messages.

## Run the disturbance matrix

From the repository root:

```text
$env:PYTHONPATH="cleaning_robot_ws/src/navigation_stack"
python cleaning_robot_ws/src/navigation_stack/run_simulation.py
```

The runner evaluates `STRAIGHT_RUN`, `U_TURN` and `N_SHIFT` against all
configured disturbance scenarios and writes:

```text
reports/latest_summary.json
reports/latest_summary.md
```

`ABORT` and `RETRY` results are intentional safety outcomes. They identify
profiles or disturbance levels that should not be taken directly to a real
chassis.

The full configured matrix is 36 cases (`3 profiles x 3 templates x 4
scenarios`). On `2026-09-20` it produced 30 `PASS`, 1 `DEGRADED` and 5
`ABORT`. The failures are concentrated in `poor_error` for SNOW/MOWING and
remain visible as calibration and robustness work; safety limits are not
relaxed to hide them.

The direct-navigation matrix covers clear direct travel, static obstacle
routing, dynamic-obstacle wait, space-limited turning and no-path failure. On
`2026-09-21` the full 60-case matrix produced 42 `PASS`, 2 `DEGRADED` and 16
`ABORT`; ABORT cases remain visible as tuning and robustness work, especially
for snow and high-disturbance static-obstacle tracking.
