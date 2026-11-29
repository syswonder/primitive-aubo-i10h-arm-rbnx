# primitive-aubo-i10h-arm-rbnx

Robonix primitive for AUBO i10H 6-DOF collaborative arms on an ARCS controller.
It implements the standard arm contracts over ROS 2 topics; skills never see
the AUBO SDK. End-effectors on separate buses (such as an RS-485 servo gripper)
run as their own primitives next to this package.

Checked controller:

| Model (`RobotConfig.getRobotType`) | Controller software | Checked |
|---|---|---|
| `aubo_i10H` (subtype `B0`) | 5.0.0-alpha.17 | real-arm reads, calibration and fruit-picking runs |

| Contract | Topic | Direction |
|---|---|---|
| `robonix/primitive/arm/joint_states` | `<prefix>/joint_states` | out: 6 measured joints |
| `robonix/primitive/arm/end_pose` | `<prefix>/end_pose` | out: TCP pose, base frame |
| `robonix/primitive/arm/pos_command` | `<prefix>/pos_command` | in: TCP target (moveLine) |
| `robonix/primitive/arm/joint_command` | `<prefix>/joint_command` | in: 6 joint targets |

Command topics exist only with `motion_enabled: true`.

## Behaviour

- INIT validates config only (`expected_model` must be `aubo_i10H` or an
  `aubo_i10H_*` variant). ACTIVATE connects, checks the robot model, joint
  limits and TCP offset, logs the controller's kinematics parameters, and
  starts feedback at `poll_hz`.
- A command runs only when the controller is Running/Normal with the required
  runtime state, the payload and collision level are at least
  `min_payload_kg` / `min_collision_level` (when set), the arm is
  stationary with an empty motion queue, and no fault is latched. A command
  arriving while the previous motion is still settling waits up to 1.5 s,
  then is refused.
- Targets must be inside `workspace` and within the step limits. A straight
  line must start and end inside the box (so all of it is) and is checked by
  IK at `line_check_points` points. A joint-space motion is checked by forward
  kinematics at 20 points along its interpolation, since its TCP path curves.
- Completion is measured: empty queue, stationary joints, target within
  tolerance. Timeout, mode change, a motion ending short of its target, or
  lost feedback stops the motion (`stopLine`/`stopJoint`) and latches a fault.
- A stop counts only once the controller accepted it and the arm stayed quiet
  for 1 s; a failed stop request is re-sent on every feedback sample.
  Deactivation that cannot confirm a stop keeps feedback and the connection
  alive and returns an error; deactivate again to retry. Activation is
  idempotent and is refused while the controller is executing any motion.
- Nothing powers the arm on or off, releases brakes, starts the runtime, or
  changes TCP, payload, speed fraction or safety settings. Prepare the
  controller on the pendant first.

## Transports

- `sdk`: official `pyaubo_sdk` 0.26 over RPC 30004. Credentials come from the
  0600 file named by `AUBO_RPC_CREDENTIALS`; writes also need
  `AUBO_ENABLE_MOTION=1`.
- `sim`: an in-process simulator (modified-DH kinematics for `aubo_i10H`,
  smooth timed motion, instant stop) for offline rehearsal of the whole Robonix
  chain. It models no dynamics or collisions.

See `config.spec` for every field.

## Notes

- `required_runtime` defaults to `""` because ARCS 5.0 `aubo_i10H` controllers
  report `RuntimeMachine` Stopped when idle while still executing non-blended
  RPC `moveLine` / `moveJoint` commands (`blend = 0`). Set `required_runtime:
  Running` if your cell requires an active runtime state.
- The primitive enforces the controller's joint limits, narrowed by
  `joint_limits`. If a cell cannot reach part of that range (wrist cabling,
  fixtures), set `joint_limits` and narrow `workspace` rather than relying on
  the controller to stop the arm.
- A controller started with payload 0 can raise false collision stops with a
  gripper mounted, and collision level 0 lets the motors push until they stall.
  `min_payload_kg` and `min_collision_level` refuse motion in those states.

## Tests

```bash
PYTHONPATH=. python3 -m unittest discover -s tests -v
```

The tests use the simulator and a fake SDK module; no ROS or arm is needed.
