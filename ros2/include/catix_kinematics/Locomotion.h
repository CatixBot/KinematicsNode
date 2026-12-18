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

        // Validates the requested motion and its transitions before accepting it.
        bool setSpeed(const SpeedCommand& command, std::string& reason);

        // Advances by one command interval. Emits the final standing pose once.
        std::optional<FootTargets> nextTargets();

    private:
        enum class Phase { Standing, EnteringTurn, Moving, LeavingTurn };

        std::optional<CrawlGait> makeGait(const SpeedCommand& command, double now, std::string& reason) const;
        bool request(const SpeedCommand& command, std::string& reason);
        bool startRequested(std::string& reason);
        void beginTransition(Phase nextPhase);
        std::optional<FootTargets> transitionTargets(std::string& reason);
        std::optional<FootTargets> step(std::string& reason);
        bool preview(double duration, std::string& reason);

        Kinematics kinematics;
        JointAngles standingPose;
        JointAngles turningPose;
        std::optional<CrawlGait> gait;
        JointAngles lastAngles;
        double maxVelocity;
        double time = 0.0;

        Phase phase = Phase::Standing;
        SpeedCommand activeCommand;
        SpeedCommand requestedCommand;
        JointAngles transitionStart;
        int transitionSteps = 0;
        int transitionStep = 0;
    };
}
