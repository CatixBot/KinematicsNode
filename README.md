# Kinematics node

ROS 2 package `catix_kinematics` in `ros2/` contains the kinematics and
open-loop locomotion nodes for CatixBot.
Servo indices follow the [clockwise order](https://github.com/CatixBot/node-servo-control#servo-order),
with the upper joint first in each leg. No joint feedback is consumed.

## Run locomotion

In a sourced ROS 2 workspace containing `catix_kinematics`, `servo_node`
and `catixbot_description`, start Gazebo and call the servo node's `stand`
service. Wait for the robot to reach the standing pose, then launch both nodes
in the same ROS domain.

```bash
ros2 launch catix_kinematics locomotion.launch.py
```

Locomotion sends coordinated foot targets to the kinematics node, which
publishes a single eight-joint trajectory to the servo node. The linear and
angular speed services accept signed values in m/s and rad/s respectively.
Positive linear speed moves forward. Positive angular speed turns left
when viewed from above. Negative speeds reverse these directions.
A new speed command replaces the previous mode. A zero speed completes the
stop and returns the robot to its standing pose.
Before turning, the robot moves its feet closer together. With the default
servo settings this takes about 15 seconds. The gait then accelerates over
one 20-second cycle.

Try one speed command at a time from the standing pose. Let the robot complete
the stop before starting another movement.

```bash
ros2 service call /locomotion/set_linear_speed catix_messages/srv/SetSpeed '{speed: 0.0004}'
ros2 service call /locomotion/set_linear_speed catix_messages/srv/SetSpeed '{speed: -0.0004}'
ros2 service call /locomotion/set_angular_speed catix_messages/srv/SetSpeed '{speed: 0.008}'
ros2 service call /locomotion/set_angular_speed catix_messages/srv/SetSpeed '{speed: -0.008}'
ros2 service call /locomotion/set_linear_speed catix_messages/srv/SetSpeed '{speed: 0.0}'
```

The launch file loads the servo configuration and model joint limits at
startup. Requested speed is checked against planned joint movements before
the command is accepted. Walking and turning have been verified in Gazebo
at ±0.0004 m/s and ±0.008 rad/s. Actual speed and heading depend on contact
with the ground. The heading can change during either pose transition.
Observe three full gait cycles after acceleration to check the turning direction.
Allow up to 29 seconds for the stop and settling in Gazebo.

## Control with `/cmd_vel`

To use a ROS velocity publisher, enable the adapter when launching locomotion.

```bash
ros2 launch catix_kinematics locomotion.launch.py enable_cmd_vel:=true
```

Publish either `linear.x` (m/s) or `angular.z` (rad/s) in `geometry_msgs/msg/Twist`.
The adapter calls the corresponding speed service. It requests a stop if
the command is zero, unsupported, or no new Twist arrives within 0.5 seconds
of ROS time. A continuous publisher can use 10 Hz, for example:

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.0004}}'
```

Press `Ctrl+C` to stop publishing. Keep the adapter running so it can request
the stop. For direct service control, use the default launch without the adapter.

### Keyboard control

The [getting started guide](https://github.com/CatixBot/getting-started-guide#keyboard-controls)
explains keyboard operation. For a manually launched locomotion stack with the
adapter enabled, run this from `docker-compose` in a separate terminal.

```bash
./run.sh client ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args -p speed:=0.0004 -p turn:=0.008
```

The keyboard tool displays speeds rounded to two decimal places. Hold one
movement key with keyboard repeat enabled. Releasing it triggers the adapter's
0.5-second timeout. The stop may take up to 29 seconds including settling in
Gazebo. Leave locomotion and the adapter running until the robot has stopped.
On the Raspberry Pi, `./run.sh robot --locomotion` starts the servo,
kinematics, locomotion and adapter nodes together with `use_sim_time:=false`.
Follow the [hardware workflow](https://github.com/CatixBot/getting-started-guide#start-locomotion)
to use the workstation keyboard as the velocity publisher.

## ROS 2 kinematics library

The `catix_kinematics` package in `ros2/` implements forward and inverse
kinematics for the four legs. Joint angles use the URDF zero positions and
the servo order above. Each foot target contains its distance from the hip
in meters and its angle from vertical down in radians, positive forward.
The library takes the joint limits as input and validates the complete pose.
See [Kinematics.h](ros2/include/catix_kinematics/Kinematics.h) for the interface.

Build the library and run its tests with a C++17 compiler from this repository.

```bash
g++ -std=c++17 -Iros2/include ros2/src/Kinematics.cpp \
  ros2/test/kinematics/test_kinematics.cpp -o /tmp/catix-kinematics-test
/tmp/catix-kinematics-test
```

## Crawl gait generator

The [CrawlGait](ros2/include/catix_kinematics/CrawlGait.h) library generates
four synchronized foot targets from a standing pose, a linear or angular
speed command and the caller's clock. It lifts one foot at a time and
returns to the standing pose on a stop command. Run its standalone test
from this repository.

```bash
g++ -std=c++17 -Iros2/include ros2/src/gait/CrawlGait.cpp \
  ros2/test/gait/test_crawl_gait.cpp -o /tmp/catix-crawl-test
/tmp/catix-crawl-test
```

The legacy ROS 1 Qt prototype in `src/` uses `Catix/Servo` commands and
requires its original catkin environment.
