# Four-Wheel Rover With 3-DOF Arm

This package targets ROS 2 Jazzy, Ubuntu 24.04, and Gazebo Harmonic.
It launches a four-wheel differential/skid rover, a fixed 3-DOF arm, an
arm-mounted simulated range sensor, and a coordinator that repeats:

1. Drive the rover around a 2 m x 2 m square.
2. Detect the rover in front of the arm on the first side.
3. Pause the rover.
4. Move the arm through a smooth quintic touch trajectory toward the rover body.
5. Return the arm home.
6. Resume the rover and wait for the square-complete event before re-arming.

## Files

- `urdf/kbot.urdf.xacro`: four-wheel rover, no caster wheels and no top box.
- `urdf/arm.urdf.xacro`: 3-DOF arm, adjacent world mount, and arm-mounted range sensor.
- `worlds/rover_arm_square.sdf`: Gazebo Harmonic world and visible square path.
- `lab10/rover_square_controller.py`: odometry-refined square-path rover controller.
- `lab10/arm_trajectory_node.py`: quintic arm trajectory publisher.
- `lab10/range_sensor_monitor.py`: LaserScan filtering, hysteresis, safety stop.
- `lab10/rover_arm_coordinator.py`: main state machine.
- `launch/integrated.sim.launch.py`: unified simulation launch.

## Build And Launch

From a ROS 2 Jazzy workspace:

```bash
mkdir -p ~/ros2_ws/src
unzip asadcep_rover_arm_task_completed.zip -d ~/ros2_ws/src
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select lab10
source install/setup.bash
ros2 launch lab10 integrated.sim.launch.py
```

For a fresh ROS 2 Jazzy + Gazebo Harmonic install, the core runtime packages are:

```bash
sudo apt update
sudo apt install python3-rosdep ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-control ros-jazzy-ros2-controllers
```

Stop the simulation with `Ctrl+C` in the launch terminal.

## Coordinate Setup

- Rover start: `(x=0.0, y=0.0, z=0.0)` for `base_footprint`,
  heading along world `+X`; the rover body top is at approximately `z=0.06`.
- Square path: 2 m sides, counter-clockwise, first side from `(0, 0)` to `(2, 0)`.
- Arm start: `(x=0.75, y=-0.30, z=0.0)`, adjacent to the first side.
  This pose is encoded in `arm.urdf.xacro` through `world_to_arm`; the launch
  spawns the arm model at the world origin so Gazebo and TF use the same offset.
- Sensor: fixed to the arm at approximately world `(x=0.63, y=-0.21, z=0.05)`,
  pointing across the path toward `+Y`.

## Behavior Choices

- Motion is sequential during interaction: the rover pauses, the arm touches,
  the arm returns home, then the rover resumes.
- The rover square controller uses `/odom` feedback for side distance,
  heading correction on straight segments, and yaw-based 90-degree turns.
- The four-wheel rover uses a calibrated effective diff-drive separation:
  the physical wheel track is 0.208 m, while the Gazebo diff-drive
  `wheel_separation` is 0.312 m. This compensates four-wheel skid scrub so
  `/odom` yaw and the visible Gazebo body yaw reach 90 degrees together.
- The next arm interaction is allowed only after the rover controller publishes
  `square_complete`, which is the return-to-start condition.
- The range sensor is a Gazebo `gpu_lidar` configured as a short-range
  ultrasonic-style sensor and bridged to ROS as `sensor_msgs/LaserScan`.
- The range monitor uses hysteresis: detected at 0.24 m, cleared at 0.34 m.
- A safety stop is asserted if the sensor stream is stale or if range is below
  0.07 m.
- The coordinator uses a 10 s arm timeout and a 75 s square-return timeout.
- There is a 0.5 s post-touch pause before rover motion resumes.
- The coordinator and range monitor run at 50 Hz; the arm controller runs at
  100 Hz and receives 50 Hz quintic trajectory samples.

## 90 Degree Turn Fix

The original 60 degree corner symptom came from the four-wheel skid rover using
the geometric wheel-center track as the Gazebo diff-drive kinematic separation.
Gazebo odometry reached a 90 degree yaw target while the physical rover had
only rotated about 60 degrees. The fix is in `urdf/kbot.urdf.xacro`: keep the
visual wheel placement unchanged, but drive the plugin with a calibrated
0.312 m effective wheel separation and lower lateral wheel friction. The square
controller also uses a single `turn_angle = pi/2` parameter and the launch file
no longer masks the controller's yaw and turn-gain defaults.

## Prompt Questions Answered

1. Starting positions: the rover starts at world `(0, 0, 0)` facing `+X`;
   the arm base starts at `(0.75, -0.30, 0)` beside the first square side.
2. Movement order: rover and arm are sequential at the interaction point.
   The rover pauses, the arm touches and returns home, then the rover resumes.
3. Return condition: the next interaction is locked out until the rover
   controller publishes `square_complete`. If that event is not seen within
   75 s, the coordinator warns and re-arms for the next valid detection.
4. Sensor choice: a Gazebo Harmonic `gpu_lidar` is configured as a short-range
   ultrasonic-style range sensor and bridged to ROS 2 as `LaserScan`.
5. Pause between cycles: the arm holds contact briefly and the coordinator
   waits 0.5 s after the touch sequence before rover motion resumes.

## Main Topics

- `/cmd_vel`: rover velocity command bridged to Gazebo.
- `/tf`, `/tf_static`: `world -> odom -> base_footprint -> base_link`
  transform chain for RViz; use `world` as the RViz fixed frame.
- `/arm/approach_scan`: arm-mounted range scan.
- `/rover_arm/target_detected`: filtered detection boolean.
- `/rover_arm/safety_stop`: stale/too-close safety boolean.
- `/rover_square/command`: `start`, `pause`, `resume`, `stop`, `reset_cycle`.
- `/rover_square/event`: `side_complete:N`, `side_started:N`, `square_complete`.
- `/rover_arm/arm_command`: `touch`, `home`.
- `/rover_arm/arm_status`: `home` or `busy`.
