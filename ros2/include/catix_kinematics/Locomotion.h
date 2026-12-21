#pragma once

#include "catix_kinematics/CrawlGait.h"

#include <functional>
#include <vector>

namespace catix_kinematics
{
    struct TimedJointPose
    {
        JointAngles angles;
        double duration; // seconds since previous point; zero for the initial pose
    };

    // Returns the minimum uniform time scale for a path, or a rejection reason.
    using TrajectoryTiming = std::function<std::optional<double>(const std::vector<TimedJointPose>&, std::string&)>;

    // Plans a stream of foot targets at a fixed command interval, independently of ROS.
    class Locomotion
    {
    public:
        static constexpr double defaultCommandInterval = 0.02;

        Locomotion(const JointLimits& limits, const JointAngles& standingPose, TrajectoryTiming timing,
            double commandInterval = defaultCommandInterval);

        // Validates the requested motion and its transitions before accepting it.
        bool setSpeed(const SpeedCommand& command, std::string& reason);

        // Advances by one command interval. Emits the final standing pose once.
        std::optional<FootTargets> nextTargets();

    private:
        std::optional<CrawlGait> makeGait(const SpeedCommand& command, double now, std::string& reason) const;
        bool request(const SpeedCommand& command, std::string& reason);
        std::optional<FootTargets> step(std::string& reason);
        bool preview(double duration, std::vector<TimedJointPose>& path, std::string& reason);
        std::optional<std::vector<TimedJointPose>> previewPlan(const SpeedCommand& command,
            double previousPeriod, double newPeriod, std::string& reason) const;

        Kinematics kinematics;
        JointAngles standingPose;
        std::optional<CrawlGait> gait;
        JointAngles lastAngles;
        TrajectoryTiming timing;
        double commandInterval;
        double cycleLimit = CrawlConfig{}.cycleDuration;
        double time = 0.0;

        SpeedCommand activeCommand;
        SpeedCommand requestedCommand;
    };
}
