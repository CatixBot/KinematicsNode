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
A new speed command replaces the previous mode. A zero speed completes the
stop and returns the robot to its standing pose.

```bash
ros2 service call /locomotion/set_linear_speed catix_messages/srv/SetSpeed '{speed: 0.0004}'
ros2 service call /locomotion/set_angular_speed catix_messages/srv/SetSpeed '{speed: 0.008}'
ros2 service call /locomotion/set_linear_speed catix_messages/srv/SetSpeed '{speed: 0.0}'
```

The launch file loads the servo configuration and model joint limits at
startup. Requested speed is checked against planned joint movements before
the command is accepted. Actual walking and turning in Gazebo still need
verification.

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
