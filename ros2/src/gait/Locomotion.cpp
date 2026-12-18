#include "catix_kinematics/Locomotion.h"

#include <cmath>
#include <stdexcept>

namespace catix_kinematics
{
    namespace
    {
        // Reserve headroom for scheduling and transport delays at the servo node.
        // Keep some of that headroom available to finish a step when stopping.
        constexpr double motionVelocityFraction = 0.8;
        constexpr double stoppingVelocityFraction = 0.85;

        FootTargets standingTargets(const Kinematics& kinematics, const JointAngles& standingPose)
        {
            std::string reason;
            const auto targets = kinematics.forward(standingPose, reason);
            if (!targets)
                throw std::invalid_argument("invalid standing pose: " + reason);
            return *targets;
        }
    }

    Locomotion::Locomotion(const JointLimits& limits, const JointAngles& standingPose, double maxVelocity)
        : kinematics(limits), gait(standingTargets(kinematics, standingPose), Kinematics::footLateralPositions(), config),
          lastAngles(standingPose), maxVelocity(maxVelocity)
    {
        if (!std::isfinite(maxVelocity) || maxVelocity <= 0.0)
            throw std::invalid_argument("max_velocity must be finite and positive");
    }

    std::optional<Locomotion::Frame> Locomotion::sample(CrawlGait& candidate, double sampleTime,
        const JointAngles& previous, std::string& reason) const
    {
        const double velocityLimit = maxVelocity * (candidate.isStopping() ? stoppingVelocityFraction : motionVelocityFraction);
        auto targets = candidate.update(sampleTime);
        // Validate the values as they will be received in FootTargets.msg.
        for (auto& target : targets)
        {
            target.radialCoordinate = static_cast<float>(target.radialCoordinate);
            target.angularCoordinate = static_cast<float>(target.angularCoordinate);
        }

        const auto angles = kinematics.inverse(targets, reason);
        if (!angles)
            return std::nullopt;

        for (std::size_t joint = 0; joint < angles->size(); ++joint)
        {
            if (std::abs((*angles)[joint] - previous[joint]) > velocityLimit * commandInterval)
            {
                reason = "joint " + std::to_string(joint) + " exceeds the gait velocity limit";
                return std::nullopt;
            }
        }
        return Frame{targets, *angles};
    }

    bool Locomotion::preview(CrawlGait& candidate, double& sampleTime, JointAngles& previous,
        double duration, std::string& reason) const
    {
        const int steps = static_cast<int>(std::ceil(duration / commandInterval));
        for (int step = 0; step < steps && !candidate.isStanding(); ++step)
        {
            sampleTime += commandInterval;
            const auto frame = sample(candidate, sampleTime, previous, reason);
            if (!frame)
                return false;
            previous = frame->angles;
        }
        return true;
    }

    bool Locomotion::setSpeed(const SpeedCommand& command, std::string& reason)
    {
        auto candidate = gait;
        if (!candidate.setSpeed(command, time, reason))
            return false;

        auto predicted = candidate;
        auto previous = lastAngles;
        double sampleTime = time;
        const double maxStopDuration = config.cycleDuration * (2.0 - config.dutyFactor) + commandInterval;

        // A mode change may require stopping, ramping up, and then one complete cycle.
        const double previewDuration = maxStopDuration + 2.0 * config.cycleDuration;
        if (!preview(predicted, sampleTime, previous, previewDuration, reason))
            return false;

        if (!predicted.setSpeed({command.mode, 0.0}, sampleTime, reason) ||
            !preview(predicted, sampleTime, previous, maxStopDuration, reason))
            return false;
        if (!predicted.isStanding())
        {
            reason = "gait did not return to stand during preview";
            return false;
        }

        gait = candidate;
        return true;
    }

    std::optional<FootTargets> Locomotion::nextTargets()
    {
        if (gait.isStanding())
            return std::nullopt;

        std::string reason;
        time += commandInterval;
        const auto frame = sample(gait, time, lastAngles, reason);
        if (!frame)
            throw std::runtime_error("invalid planned gait: " + reason);

        lastAngles = frame->angles;
        return frame->targets;
    }
}
