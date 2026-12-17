# lsrc_hardware

`ros2_control` system interface for position servos driven by **one or more PCA9685** boards over I2C
(`lsrc_hardware/Pca9685SystemHardware`). Open loop: the reported position is the last command.

- Joints, channels, boards and pulse ranges come from the URDF, nothing is hard-coded.
- Several boards on the same I2C bus: give each one a different address with its A0-A5 jumpers
  (0x40, 0x41, ...) and set `board_address` per joint.
- On activation every servo moves to the `initial_value` of its position state interface (use the same
  pose as in simulation). On deactivation the servos keep their last position.
- `dry_run: true` runs without I2C (only logs), to test the configuration on a PC.
- `release_below: <value>` (optional): a joint command below this value turns that servo output off (no pulse, the
  servo goes limp) instead of moving it. Used to release a servo from a GUI, e.g. by a servo range calibration.

## Example (`ros2_control` xacro)

```xml
<ros2_control name="LegsHardware" type="system">
  <hardware>
    <plugin>lsrc_hardware/Pca9685SystemHardware</plugin>
    <param name="i2c_device">/dev/i2c-1</param>
    <param name="pwm_frequency_hz">50</param>
    <param name="dry_run">false</param>
  </hardware>
  <joint name="left_hip_joint">
    <command_interface name="position"/>
    <state_interface name="position"><param name="initial_value">1.5708</param></state_interface>
    <param name="channel">0</param>
    <param name="board_address">0x40</param>
    <param name="min_pulse_us">750</param>    <!-- pulse for joint angle 0 (servo datasheet) -->
    <param name="max_pulse_us">2250</param>   <!-- pulse for joint angle range_rad -->
    <param name="range_rad">3.14159</param>   <!-- 180 deg servo -->
    <param name="offset_rad">0.0</param>      <!-- calibration -->
    <param name="inverted">false</param>      <!-- true if the servo turns opposite to the URDF joint -->
  </joint>
  <!-- ... one <joint> per servo ... -->
</ros2_control>
```

Mapping: `servo = command + offset_rad` (or `range_rad - (command + offset_rad)` if inverted), clamped to
`[0, range_rad]`, then `pulse = min_pulse_us + servo / range_rad * (max_pulse_us - min_pulse_us)`.

## Dependencies

`hardware_interface`, `pluginlib`, `rclcpp_lifecycle`, `libi2c-dev`. The user running `ros2_control` needs
access to `/dev/i2c-*` (group `i2c`).
