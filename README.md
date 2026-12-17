# legged_servo_robot_control (lsrc)

Locomotion framework for **legged robots driven by hobby position servos** (PWM servos on PCA9685 boards),
for ROS 2 Jazzy and `ros2_control`. It works for any number of legs (biped, quadruped, hexapod or custom)
and any number of joints per leg. To support a new robot you only write its **leg inverse kinematics** and
a YAML file; the framework itself is never edited.

It generalises the locomotion stack of the COCO quadruped. COCO showed that a servo-driven robot can walk
well without torque control or a dynamic model: a central pattern generator produces foot trajectories, and
the inverse kinematics turns them into joint trajectories for a `JointTrajectoryController`.

## Pipeline

```
cmd_vel ──► foot_trajectory_generator ──get_step──► kinematic_translator ──FollowJointTrajectory──► JointTrajectoryController
            (CPG gaits, emotes)          (pull)     (your LegIK plugin)                               (Gazebo or lsrc_hardware)
```

- **Foot trajectory generator (FTG):** maps `cmd_vel` to a movement (forward, backward, sideways, spin,
  diagonal), generates *steps* (foot positions in mm) with a CPG and keeps them in a FIFO. It also plays
  *emotes*: foot trajectories defined in a YAML file (sit, stretch, climb a step...).
- **Kinematic translator (KT):** asks for the next step only when the previous one has finished (pull
  model, so the generator never runs ahead of the robot), solves the IK of every foot with the robot's
  plugin, clamps the angles to the URDF limits and sends the trajectory to the controller.
- **Hardware (`lsrc_hardware`):** `ros2_control` system interface for servos on one or more PCA9685
  boards. In simulation the same controller runs on `gz_ros2_control`, so nothing else changes.

## Packages

| Package | Contents |
|---|---|
| [`lsrc_interfaces`](lsrc_interfaces/README.md) | `Step`, `StepPoint`, `GetStep`, `ExecuteEmote`, `Height`, `Orientation` |
| [`lsrc_mov_control`](lsrc_mov_control/README.md) | FTG and KT nodes, `LegIK` plugin interface, `create_robot_package` generator, launch file |
| [`lsrc_hardware`](lsrc_hardware/README.md) | `lsrc_hardware/Pca9685SystemHardware` (several boards, per-joint channel, pulse range, offset, direction) |
| [`lsrc_gait_tuner_gui`](lsrc_gait_tuner_gui/README.md) | Desktop GUI (Qt) to tune the gait live with `gait_tuner`. Only needed on your computer, not on the robot |

## Installation

Requirements: Ubuntu 24.04, [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html) and
`ros2_control`. For simulation, Gazebo Harmonic with `gz_ros2_control` (`ros-jazzy-ros-gz`,
`ros-jazzy-gz-ros2-control`).

```bash
mkdir -p ~/lsrc_ws/src && cd ~/lsrc_ws/src
git clone https://github.com/JustoDario/legged_servo_robot_control.git
cd ~/lsrc_ws
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

To use it from your robot's repository, add it to a `.repos` file and import it with `vcs import`:

```yaml
repositories:
  legged_servo_robot_control:
    type: git
    url: https://github.com/JustoDario/legged_servo_robot_control.git
    version: main
```

## Run

The locomotion nodes need your robot (real or simulated) running with a `JointTrajectoryController` and the
URDF published on `/robot_description`.

```bash
# Terminal 1: your robot or simulation (example)
ros2 launch my_robot_bringup simulation.launch.py
# Terminal 2: locomotion (the launch file created by create_robot_package)
ros2 launch my_robot_locomotion my_robot_locomotion.launch.py use_sim_time:=true
# Terminal 3: drive it with the keyboard (i forward, , backward, j/l spin, u/o arcs, k stop).
# The default twist_topic is cmd_vel inside the robot namespace:
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/my_robot/cmd_vel
# Play an emote defined in your emotes file
ros2 action send_goal /my_robot/execute_emote lsrc_interfaces/action/ExecuteEmote "{emote_name: sit}"
```

Without a robot package you can also launch the nodes directly:

```bash
ros2 launch lsrc_mov_control lsrc_movement.launch.py robot_name:=my_robot \
  params_file:=/path/my_robot_locomotion.yaml emotes_file:=/path/my_robot_emotes.yaml use_sim_time:=true
```

To run on the real robot, add `lsrc_hardware/Pca9685SystemHardware` as the `ros2_control` hardware plugin
of your URDF (see [`lsrc_hardware`](lsrc_hardware/README.md)); the locomotion side does not change.

### Tune the gait on the real robot

A gait tuned in simulation rarely works as well on a real floor (the feet slip, the servos lag). The **gait
tuner** keeps the robot doing one movement while you change its gait from a GUI on your computer; each change is
applied at the next step, and "Save" writes a parameters file that you then load with `gait_file:=`.

```bash
# On the robot (controllers up, WITHOUT lsrc_movement.launch.py): gait_tuner + KT
ros2 launch lsrc_mov_control lsrc_gait_tuner.launch.py robot_name:=my_robot \
  params_file:=/path/my_robot_locomotion.yaml gait_file:=/path/my_robot_gait_real.yaml \
  output_file:=/path/my_robot_gait_real.yaml
# On your computer (same ROS_DOMAIN_ID and network as the robot)
ros2 launch lsrc_gait_tuner_gui gait_tuner_gui.launch.py robot_name:=my_robot
# Afterwards, normal locomotion with the tuned gait
ros2 launch lsrc_mov_control lsrc_movement.launch.py robot_name:=my_robot \
  params_file:=/path/my_robot_locomotion.yaml gait_file:=/path/my_robot_gait_real.yaml
```

With the tuned gait, the size of `cmd_vel` sets the speed (`speed.*` in
[`lsrc_mov_control`](lsrc_mov_control/README.md)): faster or slower than tuned, within safe limits and with a ramp,
and never faster than the servos (the KT slows down any step that would exceed the URDF joint velocity).

## Add your robot (5 steps)

```bash
# 1. In your workspace (with this repo in src/ or as an underlay)
ros2 run lsrc_mov_control create_robot_package my_robot --configuration quadruped --joints-per-leg 3 --output src/
# 2. Fill in src/my_robot_locomotion/config/my_robot_locomotion.yaml (joints, leg origins, standby, gaits)
# 3. Write the IK in src/my_robot_locomotion/src/my_robot_leg_ik.cpp (only solve())
# 4. Build
colcon build --symlink-install && source install/setup.bash
# 5. Run (your robot or simulation must be running with a JointTrajectoryController)
ros2 launch my_robot_locomotion my_robot_locomotion.launch.py use_sim_time:=true
ros2 run teleop_twist_keyboard teleop_twist_keyboard   # if twist_topic is /cmd_vel
```

The IK is a small C++ class loaded with **pluginlib** (the same mechanism `ros2_control` uses for
controllers and hardware). The generator writes all the plugin boilerplate, so in practice you only fill in
one function:

```cpp
// x, y, z: foot target (mm) relative to the leg origin, body axes (x forward, y left, z up).
// joints:  one angle (rad) per joint of the leg, same order and convention as the URDF.
bool solve(const LegConfig & leg, double x, double y, double z, std::vector<double> & joints) override;
```

## Conventions

- Body frame: x forward, y left, z up (REP-103). Foot positions in **millimetres**, relative to the leg
  origin (`leg.<name>.origin_mm`), with the body axes.
- Joint angles in **radians** with the convention of your URDF. For hobby servos we recommend that each
  joint is the servo angle (`[0, pi]` for a 180° servo), so the hardware interface is a linear map to PWM.
- Each robot runs in its own namespace (`robot_name`): `/my_robot/cmd_vel`, `/my_robot/execute_emote`...
  Package and node names never change, so you can keep pulling updates of this repository.

## Validation

Tested in Gazebo Harmonic (ROS 2 Jazzy) with:

- **COCO (4 legs, 3 DoF):** COCO's own IK ported as a plugin. Forward, backward, sideways and diagonal
  trot and the original emotes work. The robot advanced ≈ 170-210 mm forward and ≈ 450 mm sideways in 6 s.
  COCO's original pipeline, run in the same simulation, advanced 137 mm and 275 mm. Spinning in place hardly
  rotates in this simulation, with the framework (≈ 1°) and with the original pipeline (≈ 1.2°).
- **Calleja (2 legs, 3 DoF):** a stair-climbing robot that crawls on two ball casters and pushes with both
  legs at the same time. It crawls straight (≈ 200 mm in 16 s, < 1° of heading error) with a per-leg step trim,
  steers with arcs and spins in place.

## License

[PolyForm Noncommercial 1.0.0](LICENSE): you may use, modify and share it for any noncommercial purpose
(research, education, personal projects). Commercial use requires permission from the author.
