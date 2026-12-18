#include "JointConfiguration.h"

#include <catix_messages/msg/foot_targets.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

namespace catix_kinematics
{
    class KinematicsNode : public rclcpp::Node
    {
    public:
        KinematicsNode()
            : Node("kinematics"), joints(loadJointConfiguration(*this)), kinematics(joints.limits)
        {
            publisher = create_publisher<trajectory_msgs::msg::JointTrajectory>("/servo_control/joint_trajectory", 1);
            subscriber = create_subscription<catix_messages::msg::FootTargets>("/kinematics/foot_targets", 1,
                [this](const catix_messages::msg::FootTargets& message) { receiveTargets(message); });
        }

    private:
        void receiveTargets(const catix_messages::msg::FootTargets& message)
        {
            const auto& duration = message.duration;
            if (duration.sec < 0 || duration.nanosec >= 1000000000U ||
                (duration.sec == 0 && duration.nanosec < 20000000U))
            {
                RCLCPP_WARN(get_logger(), "Rejected foot targets: duration must be at least 20 ms");
                return;
            }

            FootTargets targets{};
            for (std::size_t leg = 0; leg < targets.size(); ++leg)
            {
                const auto& target = message.legs[leg];
                if (target.leg_index != leg)
                {
                    RCLCPP_WARN(get_logger(), "Rejected foot targets: expected leg indices 0, 1, 2, 3 in order");
                    return;
                }
                targets[leg] = {target.radial_coordinate, target.angular_coordinate};
            }

            std::string reason;
            const auto angles = kinematics.inverse(targets, reason);
            if (!angles)
            {
                RCLCPP_WARN(get_logger(), "Rejected foot targets: %s", reason.c_str());
                return;
            }

            trajectory_msgs::msg::JointTrajectory trajectory;
            trajectory.joint_names = joints.names;
            trajectory_msgs::msg::JointTrajectoryPoint point;
            point.positions.assign(angles->begin(), angles->end());
            point.time_from_start = duration;
            trajectory.points.push_back(std::move(point));
            publisher->publish(trajectory);
        }

        JointConfiguration joints;
        Kinematics kinematics;
        rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr publisher;
        rclcpp::Subscription<catix_messages::msg::FootTargets>::SharedPtr subscriber;
    };
}

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    try
    {
        rclcpp::spin(std::make_shared<catix_kinematics::KinematicsNode>());
    }
    catch (const std::exception& error)
    {
        RCLCPP_FATAL(rclcpp::get_logger("kinematics"), "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
