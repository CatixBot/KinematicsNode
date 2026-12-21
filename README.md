# Kinematics node

ROS 2 package `catix_kinematics` in `ros2/` contains two nodes for moving CatixBot.
Locomotion calculates where each foot should go, and kinematics converts those
positions into angles for all eight joints. The servo node then executes the
movement. Both nodes use commanded positions without joint feedback.

## Run locomotion

For keyboard control, follow the [getting started guide](https://github.com/CatixBot/getting-started-guide#run-the-simulation).
To send speed commands directly, build the package and start Gazebo from the
`docker-compose` directory:

```bash
./run.sh dev colcon build --packages-up-to catix_kinematics
./run.sh sim
```

Use the [standing pose service](https://github.com/CatixBot/node-servo-control#standing-pose)
in a second terminal and wait for the robot to stand. Then start the kinematics
and locomotion nodes in that terminal:

```bash
./run.sh dev ros2 launch catix_kinematics locomotion.launch.py
```

The linear and angular speed services take speeds in m/s and rad/s respectively.
Positive linear speed moves forward, positive angular speed turns left, and
negative speeds reverse direction. Calling either service replaces the previous
movement. A zero speed returns the robot to its standing pose.

Try one command at a time in a third terminal in `docker-compose`. Wait for
the robot to finish stopping before starting another movement.

```bash
./run.sh client ros2 service call /locomotion/set_linear_speed catix_messages/srv/SetSpeed '{speed: 0.05}'
./run.sh client ros2 service call /locomotion/set_linear_speed catix_messages/srv/SetSpeed '{speed: -0.05}'
./run.sh client ros2 service call /locomotion/set_angular_speed catix_messages/srv/SetSpeed '{speed: 0.2}'
./run.sh client ros2 service call /locomotion/set_angular_speed catix_messages/srv/SetSpeed '{speed: -0.2}'
./run.sh client ros2 service call /locomotion/set_linear_speed catix_messages/srv/SetSpeed '{speed: 0.0}'
```

## How the robot moves

For walking, the robot lifts one foot at a time. The maximum step length grows
from 8 mm to 32 mm as the requested speed increases. For turning, the two diagonal
pairs alternate. One pair lifts while the other pushes in opposite directions
on each side. The robot accelerates over its first gait cycle and returns to
the standing pose when stopped.

Locomotion checks the planned joint movements with the servo node before
accepting a speed command. The [servo profile](https://github.com/CatixBot/node-servo-control#servo-profile)
and the hardware calibration determine whether the movement is feasible.
Locomotion can shorten the step cycle to fit the requested speed and the
servo capabilities.

Actual speed and heading depend on contact with the ground.

<details>
<summary>Gait settings</summary>

The launch file loads the standing pose and model joint limits at startup.
The linear crawl spends 80% of its cycle with each foot on the ground, with a
maximum cycle period of 20 seconds. At speeds up to 10 mm/s the step length is
limited to 8 mm, increasing to 32 mm at 40 mm/s. The turning gait lifts a
diagonal pair by up to 4 mm, scaled to its step length. All four feet are on
the ground for part of the turning cycle.

Foot targets are sent every 20 ms by default (50 Hz). The gait period is
calculated from the requested speed and step length. Set the `command_interval`
launch argument in seconds to change the interval between commands.

</details>

## Control with `/cmd_vel`

To send velocity commands from another ROS node, stop the manual locomotion
launch and start it again with the velocity adapter enabled:

```bash
./run.sh dev ros2 launch catix_kinematics locomotion.launch.py enable_cmd_vel:=true
```

Publish either `linear.x` (m/s) or `angular.z` (rad/s) in `geometry_msgs/msg/Twist`.
The adapter calls the corresponding speed service. It requests a stop if
the command is zero, unsupported, or no new Twist arrives within 0.5 seconds
of ROS time. A continuous publisher can use 10 Hz, for example:

```bash
./run.sh dev ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.05}}'
```

Press `Ctrl+C` to stop publishing. Keep the adapter running so it can request
the stop. For direct service control, use the default launch without the adapter.

### Keyboard control

For a manually launched locomotion stack with the adapter enabled, run
`./run.sh keyboard` from `docker-compose` in a separate terminal. See the
[keyboard controls](https://github.com/CatixBot/getting-started-guide#keyboard-controls)
for the keys and starting speeds.

On the Raspberry Pi, `./run.sh robot --locomotion` starts the servo,
kinematics, locomotion and adapter nodes using the Pi's clock.
Follow the [hardware workflow](https://github.com/CatixBot/getting-started-guide#start-locomotion)
to use the workstation keyboard as the velocity publisher.

## ROS 2 kinematics library

The [kinematics library](ros2/include/catix_kinematics/Kinematics.h) converts foot
positions to joint angles and vice versa. Joint angles use the model's zero
positions and [servo order](https://github.com/CatixBot/node-servo-control#servo-order).
Each foot target contains its distance from the hip
in meters and its angle from vertical down in radians, positive forward.
The library takes the joint limits as input and validates the complete pose.

Build the library and run its tests with a C++17 compiler from this repository.

```bash
g++ -std=c++17 -Iros2/include ros2/src/Kinematics.cpp \
  ros2/test/kinematics/test_kinematics.cpp -o /tmp/catix-kinematics-test
/tmp/catix-kinematics-test
```

## Crawl gait generator

The [CrawlGait](ros2/include/catix_kinematics/CrawlGait.h) library generates
four synchronized foot targets from a standing pose, a linear or angular
speed command and the caller's clock. Run its standalone test from this repository.

```bash
g++ -std=c++17 -Iros2/include ros2/src/gait/CrawlGait.cpp \
  ros2/test/gait/test_crawl_gait.cpp -o /tmp/catix-crawl-test
/tmp/catix-crawl-test
```

The legacy ROS 1 Qt prototype in `src/` uses `Catix/Servo` commands and
requires its original catkin environment.
