# lsrc_mov_control

Locomotion nodes of `legged_servo_robot_control`: the **foot trajectory generator** (FTG), the
**kinematic translator** (KT), the **gait tuner** (tune the gait live on the real robot), the `LegIK` plugin interface
and the `create_robot_package` generator.

## Launch

```bash
ros2 launch lsrc_mov_control lsrc_movement.launch.py robot_name:=my_robot \
  params_file:=/path/my_robot_locomotion.yaml emotes_file:=/path/my_robot_emotes.yaml use_sim_time:=true
```

The package created by `create_robot_package` has its own launch file that calls this one. Both nodes run in
the namespace `robot_name` and read the **same YAML file** (`/**:` section). `gait_file:=<yaml>` (optional) is
loaded after `params_file` and overrides the gait (`movement.*`, `speed.*`): it is where the gait tuned on the real
robot goes, so the simulation gait in `params_file` stays as it is.

| Launch | Nodes | Use |
|---|---|---|
| `lsrc_movement.launch.py` | FTG + KT | Normal locomotion: `cmd_vel`, emotes |
| `lsrc_gait_tuner.launch.py` | gait_tuner + KT | Tune the gait live (instead of the FTG; never both) |

## Nodes

### foot_trajectory_generator

| Interface | Default | |
|---|---|---|
| sub `twist_topic` | `cmd_vel` | `geometry_msgs/Twist`. Below `linear_tolerance` / `angular_tolerance` = stop. |
| sub `height_topic` | `body_height` | `lsrc_interfaces/Height` |
| sub `orientation_topic` | `body_orientation` | `lsrc_interfaces/Orientation` |
| pub `movement_enabled_topic` | `movement_enabled` | `std_msgs/Bool` (transient local) |
| srv `ftg_get_step_service` | `ftg/get_step` | `lsrc_interfaces/GetStep` |
| srv `shutdown_service` | `shutdown` | `std_srvs/Trigger`: standby and stop |
| action `emote_action` | `execute_emote` | `lsrc_interfaces/ExecuteEmote` |

A twist is classified as forward, backward, side_left, side_right, spin_left, spin_right or diagonal; the
gait of each movement (step length, frequency...) comes from the parameters.

**Speed.** The size of the twist scales the **frequency** of the gait (the step length and the posture stay as tuned,
so the feet touch the ground in the same place): factor = |v| / `speed.reference_linear` (spins:
|ω| / `speed.reference_angular`), limited to [`speed.min_factor`, `speed.max_factor`], and the frequency never goes
above `speed.max_frequency_hz`. At the reference speed the gait runs exactly as tuned. The factor changes
gradually: when the robot starts (or changes movement) it begins at `speed.start_factor` (or lower) and moves towards
the asked factor by at most `speed.ramp_per_s` per second; a new speed for the same movement regenerates the queued
steps from the step being executed, so it is felt at the next step. With `teleop_twist_keyboard` (0.5 m/s and
1 rad/s at start) use reference 0.5 / 1.0: its `q`/`z` keys then make the robot faster or slower. Forward or backward
with `angular.z` is an **arc**: each leg follows the velocity of its origin (v + ω × r) with curvature
`angular.z / linear.x` (limited by `max_curvature`), so the outer legs make longer steps. Without new twists for
`twist_timeout_s` the robot goes back to standby. In spins each leg moves along the tangent of the circle
through its origin.

### kinematic_translator

| Interface | Default | |
|---|---|---|
| sub `movement_enabled_topic` | `movement_enabled` | starts/stops requesting steps |
| sub `robot_description_topic` | `/robot_description` | joint limits (the URDF limits are applied to every command) |
| client `get_step_service` | `ftg/get_step` | |
| action client `controller_action` | `/joint_trajectory_controller/follow_joint_trajectory` | |

A step is requested only after the controller has finished the previous one. If the IK fails, the step is
skipped and a warning names the leg and the target.

**Servo speed limit.** No joint is asked to move faster than `joint_velocity_scale` (default 0.9) × its URDF
`velocity` limit: if a step (or a jump between steps) is too fast, its points are spread out in time. The path is the
same, only slower, and a warning says which joint limited it (`Step slowed down x1.30: joint ...`). 0 disables it.

### gait_tuner

Based on the `cpg_params_tester` of the COCO quadruped: while you tune a movement, the robot keeps doing it, and
every change of its gait parameters is applied at the **next step**, so you see the effect on the real floor.
It replaces the FTG (it serves the same `ftg/get_step` to the KT): start it with `lsrc_gait_tuner.launch.py`
instead of `lsrc_movement.launch.py`, and drive it with the GUI of
[`lsrc_gait_tuner_gui`](../lsrc_gait_tuner_gui/README.md) on your computer (or with the CLI below).

| Interface | | |
|---|---|---|
| sub `gait_tuner/command` | `std_msgs/String` | `forward`, `backward`, `side_left`, `side_right`, `spin_left`, `spin_right` or `standby`. The robot walks while the command keeps arriving; after `tuner.command_timeout_s` (1 s) without it, it stops (standby). |
| parameters `movement.<name>.*` | | Changed live (`ros2 param set`, the GUI). Each value is checked: duty [0.1, 0.95], frequency ≤ `speed.max_frequency_hz`, step length [0, 150] mm, height [0, 80] mm, `step_out_mm` ±60, `leg_step_scale` [0.3, 1.7], `standby_mm` within `tuner.max_standby_offset_mm` of the leg standby. |
| srv `gait_tuner/save` | `std_srvs/Trigger` | Writes the gait of every enabled movement to `tuner.output_file` (a parameters file for `gait_file`) and returns the same YAML in `message`. |
| pub `gait_tuner/state` | `std_msgs/String` | `active=<movement> commanded=<movement> steps=<n>`, 4 Hz |
| srv `ftg/get_step`, pub `movement_enabled` | | As the FTG |

The gait runs at factor 1 (no speed scaling): what you tune is the gait at the reference speed. A change that moves
the foot path (posture, step length) is reached with a smooth transition step first. Diagonals are not tuned here.

```bash
# Without the GUI (robot in the namespace my_robot)
ros2 topic pub -r 5 /my_robot/gait_tuner/command std_msgs/msg/String "{data: forward}"   # Ctrl+C: it stops
ros2 param set /my_robot/gait_tuner movement.forward.frequency_hz 1.0
ros2 service call /my_robot/gait_tuner/save std_srvs/srv/Trigger
```

## Parameters (robot YAML)

| Parameter | Description |
|---|---|
| `robot_configuration` | `biped`, `quadruped`, `hexapod` or `custom`. Checks the number of legs and sets the default `gait_phases`. |
| `legs` | Leg names, in the order used by every step and emote. |
| `leg.<name>.joints` | Joints of the leg, from the body to the foot (any number). |
| `leg.<name>.origin_mm` | Leg origin in the body frame (usually the first joint axis). |
| `leg.<name>.standby_mm` | Foot at rest, relative to the origin. |
| `ik_plugin` | `LegIK` class, e.g. `my_robot_locomotion/MyRobotLegIK`. `ik.*` is free for its own parameters. |
| `controller_action`, `robot_description_topic` | See above. |
| `apply_body_rpy`, `roll_limit_deg`, `pitch_limit_deg`, `yaw_limit_deg` | Body orientation from `body_orientation`. |
| `gait_phases` | Optional, one phase (rad) per leg. Default: biped {0, π}, quadruped trot {0, π, π, 0} (LF, RF, LB, RB), hexapod tripod {0, π, π, 0, 0, π} (LF, RF, LM, RM, LB, RB). Do not write an empty list `[]` (ROS 2 cannot infer its type): leave the parameter out instead. |
| `movements_enabled` | Movements this robot can do. The rest are ignored (stay in standby). |
| `movement.<name>.{duty_factor, frequency_hz, step_length_mm, step_height_mm}` | Gait of each movement. One step = half a gait cycle. |
| `movement.<name>.standby_mm` | Optional standby for that movement (`n_legs * 3`). |
| `movement.<name>.leg_step_scale` | Optional step length factor per leg (trim), e.g. `[0.85, 1.0]` to correct a robot that veers. |
| `movement.<name>.step_out_mm` | Optional outward foot offset (mm, away from the body centre line) at touchdown, default 0. It grows during the swing (sine, so it opens early) and goes back to 0 linearly during the stance. Useful when the knee would hit the ground with the foot far forward: opening the first joint (hip abduction) lets the foot land further forward and push longer. |
| `max_curvature` | Maximum arc curvature (1/m), default 5. |
| `speed.{enabled, reference_linear, reference_angular, min_factor, max_factor, start_factor, ramp_per_s, max_frequency_hz}` | FTG speed scaling (see above). Defaults: true, 0.5 m/s, 1.0 rad/s, 0.5, 2.0, 0.5, 0.5/s, 2.0 Hz. |
| `joint_velocity_scale` | KT: fraction of the URDF joint velocity a step may use, default 0.9 (0 = no limit). |
| `tuner.{output_file, output_header, command_timeout_s, max_standby_offset_mm, transition_step_s}` | gait_tuner. Defaults: none, none, 1.0 s, 60 mm, 0.4 s. |
| `twist_timeout_s`, `linear_tolerance`, `angular_tolerance` | Teleoperation. With `teleop_twist_keyboard` use `twist_timeout_s` ≥ 0.6 (key repeat delay). |
| `step_points_per_step`, `max_fifo`, `standby_step_s`, `transition_step_s`, `emote_hold_step_s` | Step resolution and timing. |
| `default_height_mm` | Reference of the `body_height` topic (z of the standby positions is shifted by the difference). |
| `emotes_file` | YAML with the emotes (see below). |

## Emotes file

```yaml
emotes:
  wave:
    points:
      - time_s: 1.0                     # from the start of the emote, increasing
        positions_mm: [x0, y0, z0, ...]   # n_legs * 3, relative to each leg origin
      - time_s: 2.0
        standby_offset_mm: [dx0, dy0, dz0, ...]   # or an offset from the standby positions
```

Every emote is checked when the node starts (sizes, times); an invalid emote is reported and skipped.

**Cancelling an emote stops the robot where it is.** An emote goes to the KT as one long step. When its goal is
cancelled, the FTG disables the movement (`movement_enabled` = false) and the KT cancels the controller goal: the
joints hold the position reached at that moment, interpolated between the trajectory points. The goal ends
`CANCELED` and the robot keeps holding until the next command (`cmd_vel`, body height or orientation, or another
emote). The first step after it starts from where the KT stopped (the `current_leg_positions` of the next
`GetStep` request), not from the end of the emote. Disabling the movement (e.g. the `shutdown` service) also
stops the step being executed.

## IK plugin

Derive from `lsrc_mov_control::LegIK` (`include/lsrc_mov_control/leg_ik.hpp`), implement `solve()` and,
optionally, `initialize()` to read your parameters. `create_robot_package` writes the class, the pluginlib
XML and the CMake export for you.

## create_robot_package

```bash
ros2 run lsrc_mov_control create_robot_package <robot_name> [--configuration biped|quadruped|hexapod|custom]
    [--legs a,b,...] [--joints-per-leg N] [--package NAME] [--output DIR]
```

Creates `<robot_name>_locomotion` with `package.xml`, `CMakeLists.txt`, the plugin class (`src/`), the
pluginlib XML, `config/<robot_name>_locomotion.yaml`, `config/<robot_name>_emotes.yaml`, a launch file and a
README.
