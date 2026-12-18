#pragma once

#include "catix_kinematics/Kinematics.h"

#include <rclcpp/rclcpp.hpp>

namespace catix_kinematics
{
    struct JointConfiguration
    {
        std::vector<std::string> names;
        JointLimits limits;
    };

    JointConfiguration loadJointConfiguration(rclcpp::Node& node);
    JointAngles loadStandingPose(rclcpp::Node& node);
}
