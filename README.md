# auv_motor_sim

ROS 2 (`ament_python`) motor-control firmware simulator and bridge for AUV differential thrusters.

## Topics
- Subscribes: `/cmd_vel` (`geometry_msgs/msg/Twist`)
- Publishes: `/motor_rpm_target` (`std_msgs/msg/Float64MultiArray`)
- Publishes: `/motor_rpm_telemetry` (`std_msgs/msg/Float64MultiArray`)

## Parameters
- `max_rpm` (default `3000.0`)
- `max_linear_vel` (default `2.0`)
- `max_angular_vel` (default `2.0`)
- `time_constant_sec` (default `0.15`)
- `control_rate_hz` (default `50.0`)
- `noise_std_rpm` (default `5.0`)

## Build & Run
cd ~/auv_ws
colcon build --symlink-install
source install/setup.bash
ros2 run auv_motor_sim motor_bridge
