#pragma once

#include "catix_kinematics/Kinematics.h"

#include <cstddef>

namespace catix_kinematics
{
    enum class MotionMode
    {
        Linear,
        Angular
    };

    struct SpeedCommand
    {
        MotionMode mode = MotionMode::Linear;
        double speed = 0.0;  // m/s forward or rad/s counterclockwise
    };

    struct CrawlConfig
    {
        double cycleDuration = 20.0;   // seconds
        double dutyFactor = 0.8;       // fraction of the cycle in stance
        double maxStepLength = 0.008;  // meters
        double maxStepHeight = 0.003;  // meters
        unsigned stopRampQuarters = 4; // deceleration in quarter cycles
        bool diagonal = false;         // transfer diagonal pairs together
    };

    class CrawlGait
    {
    public:
        // Standing targets and lateral foot coordinates relative to the body, in meters.
        CrawlGait(const FootTargets& standingPose, const std::array<double, 4>& footY,
            const CrawlConfig& config = {});

        // Time is supplied by the caller in seconds and must be finite and nondecreasing.
        // Rejected requests leave the active motion unchanged.
        bool setSpeed(const SpeedCommand& command, double now, std::string& reason);
        FootTargets update(double now);
        bool isStanding() const;
        bool isStopping() const;
        double cycleDuration() const;
        double stepLengthLimit() const;

    private:
        enum class State { Standing, Moving, Stopping };

        struct CartesianFoot
        {
            double x;
            double z;
        };

        bool validTime(double now) const;
        bool validCommand(const SpeedCommand& command, std::string& reason) const;
        void advance(double now);
        void beginMotion(const SpeedCommand& command, double now);
        void beginRamp(double from, double to, double now, double duration);
        double currentSpeed(double now) const;
        double phase(double now) const;
        double phaseInterval() const;
        double remainingSwingTime(double now) const;
        double stride(const SpeedCommand& command, std::size_t leg) const;
        CartesianFoot crawlOffset(double legPhase, double step) const;
        CartesianFoot diagonalOffset(double legPhase, double step) const;

        FootTargets standingPose;
        std::array<CartesianFoot, 4> standingFeet;
        std::array<double, 4> footY;
        CrawlConfig config;

        State state = State::Standing;
        SpeedCommand activeCommand;
        SpeedCommand pendingCommand;
        double cycleStart = 0.0;
        double rampStart = 0.0;
        double rampDuration = 0.0;
        double rampFrom = 0.0;
        double rampTo = 0.0;
        std::optional<double> lastTime;
    };
}
