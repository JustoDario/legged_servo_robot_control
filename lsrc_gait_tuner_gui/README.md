# lsrc_gait_tuner_gui

Desktop GUI (Qt 5, C++) of the **gait tuner** of [`lsrc_mov_control`](../lsrc_mov_control/README.md): tune the gait of
a robot **while it walks**. It runs on your computer and talks to `gait_tuner`, on the robot, over ROS 2 (parameters,
a topic and a service), so the robot needs no screen. It is only needed on the computer: on the robot you can skip it
(`colcon build --packages-ignore lsrc_gait_tuner_gui`).

## Launch

```bash
# On the robot: lsrc_mov_control lsrc_gait_tuner.launch.py (gait_tuner + KT, instead of the normal locomotion)
# On your computer, with the same ROS_DOMAIN_ID and network as the robot:
ros2 launch lsrc_gait_tuner_gui gait_tuner_gui.launch.py robot_name:=my_robot [local_output_file:=/path/gait.yaml]
```

| Argument / parameter | Default | |
|---|---|---|
| `robot_name` | `robot` | The tuner is `/<robot_name>/gait_tuner` (parameter `tuner_node` to change it) |
| `local_output_file` | empty | When you save, the GUI also writes the YAML here (e.g. the gait file of your repository) |
| `command_rate_hz` | 5 | How often it repeats the movement command |

## How to use it

![gait_tuner_gui](doc/gait_tuner_gui.png)

1. **Movement:** a button (or `1`-`9`) starts that movement; the robot keeps doing it. **Space** or **Esc** (or the red
   button) stops it. The GUI sends the command 5 times per second: if the GUI closes or the network drops, the robot
   stops by itself after `tuner.command_timeout_s` (1 s).
2. **Parameters** of the movement shown in "Editando": `−`/`+` or the keys of each row (Shift = 5 times the step).
   The robot applies each change at its next step. Orange = different from the last saved value.
   - Duty factor, frequency, step length and height, swing opening (`step_out_mm`).
   - Posture (standby of that movement): feet forward/back (x), apart (|y|, mirrored on each side) and height (z;
     lower = more load on the feet, more push).
   - Step scale per leg: corrects a robot that veers.
3. The robot checks every value against its safe ranges; a rejected value is shown in red and the GUI goes back to
   the value the robot has.
4. **Guardar (Ctrl+S):** the robot writes the gait of every movement to its `tuner.output_file` and the GUI writes the
   same YAML to `local_output_file`. If you close with unsaved changes, it asks.
5. **Avisos del robot:** warnings of `gait_tuner` and of the kinematic translator, e.g. a foot that the IK cannot reach
   or a step slowed down because a servo would go too fast.

"Velocidad teórica" is the speed if the feet did not slip (step length × frequency): compare it with what the robot
really does to see how much it slips.

## Dependencies

`rclcpp`, `rcl_interfaces`, `std_msgs`, `std_srvs`, Qt 5 Widgets (`qtbase5-dev`).
