# lsrc_interfaces

Messages, services and actions of the `legged_servo_robot_control` pipeline.

| Interface | Use |
|---|---|
| `msg/StepPoint` | Foot positions of every leg at one instant: `positions` = `[x0, y0, z0, x1, y1, z1, ...]` (mm, `n_legs * 3`, order of the `legs` parameter, relative to each leg origin) and `time_from_start`. |
| `msg/Step` | One step: ordered `StepPoint`s, `no_movement` (standby, transitions, emotes), optional body roll/pitch/yaw (`change_body_rpy`, `body_rpy_offset`) and `body_height`. |
| `srv/GetStep` | The kinematic translator asks the foot trajectory generator for the next step and sends the state reached after the last one. |
| `action/ExecuteEmote` | Play an emote by name (`emote_name`); `is_continuous` holds the last point until the same emote is requested again. |
| `msg/Height` | Requested body height (mm, same reference as `default_height_mm`). |
| `msg/Orientation` | Requested body roll, pitch and yaw (rad). |

```bash
ros2 action send_goal /my_robot/execute_emote lsrc_interfaces/action/ExecuteEmote "{emote_name: sit, is_continuous: true}"
```
