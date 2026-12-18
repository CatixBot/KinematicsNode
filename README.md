# Kinematics node

ROS 1 prototype that calculates leg angles and sends `Catix/Servo` commands.
Servo indices follow the [clockwise order](https://github.com/CatixBot/node-servo-control#servo-order),
with the upper joint first in each leg. No joint feedback is consumed.

This node still requires a ROS 2 port to connect to the current servo node.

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
