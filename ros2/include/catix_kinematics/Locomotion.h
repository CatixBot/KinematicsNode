#pragma once

#include "catix_kinematics/CrawlGait.h"

namespace catix_kinematics
{
    // Plans a stream of foot targets at a fixed command interval, independently of ROS.
    class Locomotion
    {
    public:
        static constexpr double commandInterval = 0.1;

        Locomotion(const JointLimits& limits, const JointAngles& standingPose, double maxVelocity);

        // Simulates the requested transition, a full steady cycle, and stopping
        // before replacing the active gait.
        bool setSpeed(const SpeedCommand& command, std::string& reason);

        // Advances by one command interval. Emits the final standing pose once.
        std::optional<FootTargets> nextTargets();

    private:
        struct Frame
        {
            FootTargets targets;
            JointAngles angles;
        };

        std::optional<Frame> sample(CrawlGait& gait, double time, const JointAngles& previous,
            std::string& reason) const;
        bool preview(CrawlGait& gait, double& time, JointAngles& previous, double duration,
            std::string& reason) const;

        Kinematics kinematics;
        CrawlConfig config;
        CrawlGait gait;
        JointAngles lastAngles;
        double maxVelocity;
        double time = 0.0;
    };
}
