#include "JointConfiguration.h"

#include <algorithm>
#include <stdexcept>

namespace catix_kinematics
{
    JointConfiguration loadJointConfiguration(rclcpp::Node& node)
    {
        const std::vector<std::string> expected = {
            "front_left_hip_joint", "front_left_knee_joint",
            "front_right_hip_joint", "front_right_knee_joint",
            "rear_right_hip_joint", "rear_right_knee_joint",
            "rear_left_hip_joint", "rear_left_knee_joint"
        };
        JointConfiguration configuration;
        configuration.names = node.declare_parameter("joints", std::vector<std::string>{});
        const auto lower = node.declare_parameter("lower_limits", std::vector<double>{});
        const auto upper = node.declare_parameter("upper_limits", std::vector<double>{});
        if (configuration.names != expected)
            throw std::invalid_argument("joints must contain all eight joint names in CatixBot servo order");
        if (lower.size() != expected.size() || upper.size() != expected.size())
            throw std::invalid_argument("lower_limits and upper_limits must contain eight values");

        for (std::size_t joint = 0; joint < expected.size(); ++joint)
            configuration.limits[joint] = {lower[joint], upper[joint]};
        return configuration;
    }

    JointAngles loadStandingPose(rclcpp::Node& node)
    {
        const auto positions = node.declare_parameter("standing_pose", std::vector<double>{});
        JointAngles angles{};
        if (positions.size() != angles.size())
            throw std::invalid_argument("standing_pose must contain eight joint angles");
        std::copy(positions.begin(), positions.end(), angles.begin());
        return angles;
    }
}
