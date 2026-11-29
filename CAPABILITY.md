---
description: AUBO i10H arm; measured 6-joint and TCP feedback, validated TCP and joint targets.
---

# AUBO i10H arm (aubo_arm)

- `joint_states`: six measured arm joints (positions in rad, velocities in rad/s).
- `end_pose`: measured TCP pose in the controller base frame.
- `pos_command`: move the TCP to a base-frame pose, in a straight line by
  default. Targets must lie inside the configured workspace box.
- `joint_command`: move all six arm joints to target positions (rad).

One motion runs at a time; a command sent while the arm moves is refused and
logged. Watch `joint_states` / `end_pose` to see a target reached. Faults
latch until the primitive is deactivated and activated again.
