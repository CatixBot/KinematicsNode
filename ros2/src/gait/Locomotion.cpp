#include "catix_kinematics/Locomotion.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace catix_kinematics
{
    namespace
    {
        bool sameDirection(const SpeedCommand& first, const SpeedCommand& second)
        {
            return first.speed != 0.0 && second.speed != 0.0 &&
                first.mode == second.mode && std::signbit(first.speed) == std::signbit(second.speed);
        }
    }

    Locomotion::Locomotion(const JointLimits& limits, const JointAngles& standingPose, TrajectoryTiming timing,
        double commandInterval)
        : kinematics(limits), standingPose(standingPose), lastAngles(standingPose),
          timing(std::move(timing)), commandInterval(commandInterval)
    {
        if (!this->timing)
            throw std::invalid_argument("trajectory timing must be provided");
        if (!std::isfinite(commandInterval) || commandInterval <= 0.0)
            throw std::invalid_argument("command interval must be finite and positive");

        std::string reason;
        if (!kinematics.forward(standingPose, reason))
            throw std::invalid_argument("invalid standing pose: " + reason);
    }

    std::optional<CrawlGait> Locomotion::makeGait(const SpeedCommand& command, double now, std::string& reason) const
    {
        const bool turning = command.mode == MotionMode::Angular;
        const auto targets = kinematics.forward(standingPose, reason);
        if (!targets)
            return std::nullopt;

        CrawlConfig config;
        if (turning)
        {
            config.diagonal = true;
            config.dutyFactor = 0.6;
            config.maxStepHeight = 0.004;
            config.stopRampQuarters = 2;
        }
        else
        {
            // Increase stride with speed while keeping the cadence at the reference speed.
            constexpr double referenceSpeed = 0.01; // m/s
            constexpr double maxLinearStepLength = 0.032; // meters
            config.maxStepLength = std::clamp(config.maxStepLength * std::abs(command.speed) / referenceSpeed,
                config.maxStepLength, maxLinearStepLength);
        }
        const auto footY = Kinematics::footLateralPositions();
        double footSpeed = std::abs(command.speed);
        if (turning)
        {
            double halfWidth = 0.0;
            for (double y : footY)
                halfWidth = std::max(halfWidth, std::abs(y));
            footSpeed *= halfWidth;
        }
        // Keep the stride within the foot path by shortening the cycle as requested speed grows.
        config.cycleDuration = std::min(cycleLimit, config.maxStepLength / (footSpeed * config.dutyFactor));
        if (config.cycleDuration * (1.0 - config.dutyFactor) < 4 * commandInterval - 1e-9)
        {
            reason = "step period is too short to sample the swing trajectory";
            return std::nullopt;
        }
        CrawlGait candidate(*targets, footY, config);
        if (!candidate.setSpeed(command, now, reason))
            return std::nullopt;
        return candidate;
    }

    bool Locomotion::request(const SpeedCommand& command, std::string& reason)
    {
        if (!std::isfinite(command.speed) ||
            (command.mode != MotionMode::Linear && command.mode != MotionMode::Angular))
        {
            reason = "invalid speed command";
            return false;
        }
        auto nextGait = command.speed != 0.0 ? makeGait(command, time, reason) : std::nullopt;
        if (command.speed != 0.0 && !nextGait)
            return false;

        requestedCommand = command;
        if (!gait)
        {
            if (nextGait)
            {
                gait = std::move(nextGait);
                activeCommand = command;
            }
            return true;
        }
        if (gait->isStopping())
            return true;
        if (sameDirection(activeCommand, command) && gait->cycleDuration() == nextGait->cycleDuration() &&
            gait->stepLengthLimit() == nextGait->stepLengthLimit())
        {
            activeCommand = command;
            return gait->setSpeed(command, time, reason);
        }
        return gait->setSpeed({activeCommand.mode, 0.0}, time, reason);
    }

    std::optional<FootTargets> Locomotion::step(std::string& reason)
    {
        if (!gait)
        {
            if (requestedCommand.speed == 0.0)
                return std::nullopt;
            gait = makeGait(requestedCommand, time, reason);
            if (!gait)
                return std::nullopt;
            activeCommand = requestedCommand;
        }
        time += commandInterval;
        auto targets = gait->update(time);

        // Validate the values as they will be received in FootTargets.msg.
        for (auto& target : targets)
        {
            target.radialCoordinate = static_cast<float>(target.radialCoordinate);
            target.angularCoordinate = static_cast<float>(target.angularCoordinate);
        }
        const auto angles = kinematics.inverse(targets, reason);
        if (!angles)
            return std::nullopt;

        lastAngles = *angles;
        if (gait->isStanding())
            gait.reset();
        return targets;
    }

    bool Locomotion::preview(double duration, std::vector<TimedJointPose>& path, std::string& reason)
    {
        const double count = std::ceil(duration / commandInterval);
        if (!std::isfinite(count) || count > std::numeric_limits<int>::max())
        {
            reason = "trajectory duration exceeds the supported sample count";
            return false;
        }
        const int steps = static_cast<int>(count);
        for (int index = 0; index < steps; ++index)
        {
            if (!step(reason))
                return reason.empty();
            path.push_back({lastAngles, commandInterval});
        }
        return true;
    }

    std::optional<std::vector<TimedJointPose>> Locomotion::previewPlan(const SpeedCommand& command,
        double previousPeriod, double newPeriod, std::string& reason) const
    {
        auto predicted = *this;
        std::vector<TimedJointPose> path{{lastAngles, 0.0}};
        // Include any previous stop, acceleration and a complete new cycle.
        const double motionHorizon = 1.25 * previousPeriod + 2.0 * newPeriod + 2.0 * commandInterval;
        if (command.speed != 0.0 && !predicted.preview(motionHorizon, path, reason))
            return std::nullopt;

        const double stopPeriod = predicted.gait ? predicted.gait->cycleDuration() : previousPeriod;
        if (!predicted.request({command.mode, 0.0}, reason) ||
            !predicted.preview(1.25 * stopPeriod + 2.0 * commandInterval, path, reason))
            return std::nullopt;
        if (predicted.gait)
        {
            reason = "gait did not return to stand during preview";
            return std::nullopt;
        }
        return path;
    }

    bool Locomotion::setSpeed(const SpeedCommand& command, std::string& reason)
    {
        reason.clear();
        if (command.mode == requestedCommand.mode && command.speed == requestedCommand.speed)
            return true;
        if (!std::isfinite(command.speed) ||
            (command.mode != MotionMode::Linear && command.mode != MotionMode::Angular))
        {
            reason = "invalid speed command";
            return false;
        }

        double periodLimit = CrawlConfig{}.cycleDuration;
        std::string failure;
        for (;;)
        {
            auto candidate = *this;
            if (command.speed != 0.0)
                candidate.cycleLimit = periodLimit;
            double newPeriod = 0.0;
            if (command.speed != 0.0)
            {
                const auto planned = candidate.makeGait(command, time, reason);
                if (!planned)
                {
                    if (!failure.empty())
                        reason = failure;
                    return false;
                }
                newPeriod = planned->cycleDuration();
            }
            if (!candidate.request(command, reason))
                return false;

            const double previousPeriod = gait ? gait->cycleDuration() : 0.0;
            const auto path = candidate.previewPlan(command, previousPeriod, newPeriod, reason);
            bool feasible = path.has_value();
            if (feasible && path->size() > 1)
            {
                const auto scale = timing(*path, reason);
                if (!scale)
                    return false;
                if (*scale > 1.0 + 1e-9)
                {
                    reason = "trajectory timing exceeds servo capability (requires " + std::to_string(*scale) + " times the available time)";
                    feasible = false;
                }
            }
            if (feasible)
            {
                *this = std::move(candidate);
                reason.clear();
                return true;
            }
            if (command.speed == 0.0)
                return false;
            // A shorter stride may make the requested speed feasible. Keep
            // reducing the cycle until the path passes the servo timing check
            // or it can no longer be sampled at the command interval.
            failure = reason;
            periodLimit = newPeriod * 0.8;
        }
    }

    std::optional<FootTargets> Locomotion::nextTargets()
    {
        std::string reason;
        const auto targets = step(reason);
        if (!reason.empty())
            throw std::runtime_error("invalid planned gait: " + reason);
        return targets;
    }
}
