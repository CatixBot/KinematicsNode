# Kinematics node

ROS 1 prototype that calculates leg angles and sends `Catix/Servo` commands.
Servo indices follow the [clockwise order](https://github.com/CatixBot/node-servo-control#servo-order),
with the upper joint first in each leg. No joint feedback is consumed.

This node still requires a ROS 2 port to connect to the current servo node.
