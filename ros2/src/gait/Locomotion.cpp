#include "catix_kinematics/Locomotion.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace catix_kinematics
{
    namespace
    {
        // Reserve headroom for scheduling and transport delays at the servo node.
        constexpr double motionVelocityFraction = 0.8;
        constexpr double stoppingVelocityFraction = 0.85;
        // Moving all four hips back to stand raises the body under load.
        constexpr double transitionVelocityFraction = 0.42;
        constexpr double turningHipAngle = 25.0 * 3.14159265358979323846 / 180.0;
        constexpr double maxStopDuration = 24.1;

        bool sameDirection(const SpeedCommand& first, const SpeedCommand& second)
        {
            return first.speed != 0.0 && second.speed != 0.0 &&
                first.mode == second.mode && std::signbit(first.speed) == std::signbit(second.speed);
        }
    }

    Locomotion::Locomotion(const JointLimits& limits, const JointAngles& standingPose, double maxVelocity)
        : kinematics(limits), standingPose(standingPose), turningPose(standingPose),
          lastAngles(standingPose), maxVelocity(maxVelocity), transitionStart(standingPose)
    {
        if (!std::isfinite(maxVelocity) || maxVelocity <= 0.0)
            throw std::invalid_argument("max_velocity must be finite and positive");

        std::string reason;
        if (!kinematics.forward(standingPose, reason))
            throw std::invalid_argument("invalid standing pose: " + reason);

        for (std::size_t joint = 0; joint < turningPose.size(); joint += 2)
            turningPose[joint] = std::copysign(std::min(std::abs(standingPose[joint]), turningHipAngle),
                standingPose[joint]);
    }

    std::optional<CrawlGait> Locomotion::makeGait(const SpeedCommand& command, double now, std::string& reason) const
    {
        const bool turning = command.mode == MotionMode::Angular;
        const auto targets = kinematics.forward(turning ? turningPose : standingPose, reason);
        if (!targets)
            return std::nullopt;

        CrawlConfig config;
        if (turning)
        {
            config.dutyFactor = 0.78;
            config.stopRampQuarters = 1; // Reserve time to restore the normal stance.
        }
        CrawlGait candidate(*targets, Kinematics::footLateralPositions(), config);
        if (!candidate.setSpeed(command, now, reason))
            return std::nullopt;
        return candidate;
    }

    void Locomotion::beginTransition(Phase nextPhase)
    {
        phase = nextPhase;
        transitionStart = lastAngles;
        const auto& goal = phase == Phase::EnteringTurn ? turningPose : standingPose;
        double distance = 0.0;
        for (std::size_t joint = 0; joint < goal.size(); ++joint)
            distance = std::max(distance, std::abs(goal[joint] - transitionStart[joint]));
        // Use the available velocity margin and keep the transition on the command grid.
        const double steps = std::ceil(distance / (maxVelocity * transitionVelocityFraction * commandInterval));
        transitionSteps = static_cast<int>(std::clamp(steps, 1.0, maxStopDuration / commandInterval));
        transitionStep = 0;
    }

    bool Locomotion::startRequested(std::string& reason)
    {
        activeCommand = requestedCommand;
        if (activeCommand.mode == MotionMode::Angular)
        {
            beginTransition(Phase::EnteringTurn);
            return true;
        }

        gait = makeGait(activeCommand, time, reason);
        if (!gait)
            return false;
        phase = Phase::Moving;
        return true;
    }

    bool Locomotion::request(const SpeedCommand& command, std::string& reason)
    {
        if (!std::isfinite(command.speed) ||
            (command.mode != MotionMode::Linear && command.mode != MotionMode::Angular))
        {
            reason = "invalid speed command";
            return false;
        }
        if (command.speed != 0.0 && !makeGait(command, time, reason))
            return false;

        requestedCommand = command;
        switch (phase)
        {
        case Phase::Standing:
            return command.speed == 0.0 || startRequested(reason);
        case Phase::EnteringTurn:
            if (sameDirection(activeCommand, command))
                activeCommand = command;
            else
                beginTransition(Phase::LeavingTurn);
            return true;
        case Phase::LeavingTurn:
            return true;
        case Phase::Moving:
            if (gait->isStopping())
                return true;
            if (sameDirection(activeCommand, command))
            {
                activeCommand = command;
                return gait->setSpeed(command, time, reason);
            }
            return gait->setSpeed({activeCommand.mode, 0.0}, time, reason);
        }
        return false;
    }

    std::optional<FootTargets> Locomotion::transitionTargets(std::string& reason)
    {
        const auto& goal = phase == Phase::EnteringTurn ? turningPose : standingPose;
        const double fraction = static_cast<double>(++transitionStep) / transitionSteps;
        JointAngles angles;
        for (std::size_t joint = 0; joint < goal.size(); ++joint)
            angles[joint] = transitionStart[joint] + fraction * (goal[joint] - transitionStart[joint]);

        const auto targets = kinematics.forward(angles, reason);
        if (!targets)
            return std::nullopt;
        if (transitionStep == transitionSteps)
        {
            if (phase == Phase::EnteringTurn)
            {
                gait = makeGait(activeCommand, time, reason);
                if (!gait)
                    return std::nullopt;
                phase = Phase::Moving;
            }
            else
                phase = Phase::Standing;
        }
        return targets;
    }

    std::optional<FootTargets> Locomotion::step(std::string& reason)
    {
        if (phase == Phase::Standing)
        {
            if (requestedCommand.speed == 0.0 || !startRequested(reason))
                return std::nullopt;
        }
        time += commandInterval;
        const bool moving = phase == Phase::Moving;
        const double velocityLimit = maxVelocity *
            (moving && gait->isStopping() ? stoppingVelocityFraction : motionVelocityFraction);

        auto targets = moving ? std::optional<FootTargets>(gait->update(time)) : transitionTargets(reason);
        if (!targets)
            return std::nullopt;

        // Validate the values as they will be received in FootTargets.msg.
        for (auto& target : *targets)
        {
            target.radialCoordinate = static_cast<float>(target.radialCoordinate);
            target.angularCoordinate = static_cast<float>(target.angularCoordinate);
        }
        const auto angles = kinematics.inverse(*targets, reason);
        if (!angles)
            return std::nullopt;

        for (std::size_t joint = 0; joint < angles->size(); ++joint)
        {
            if (std::abs((*angles)[joint] - lastAngles[joint]) > velocityLimit * commandInterval)
            {
                reason = "joint " + std::to_string(joint) + " exceeds the gait velocity limit";
                return std::nullopt;
            }
        }
        lastAngles = *angles;
        if (moving && gait->isStanding())
        {
            if (activeCommand.mode == MotionMode::Angular)
                beginTransition(Phase::LeavingTurn);
            else
                phase = Phase::Standing;
        }
        return targets;
    }

    bool Locomotion::preview(double duration, std::string& reason)
    {
        const int steps = static_cast<int>(std::ceil(duration / commandInterval));
        for (int index = 0; index < steps; ++index)
        {
            if (!step(reason))
                return reason.empty();
        }
        return true;
    }

    bool Locomotion::setSpeed(const SpeedCommand& command, std::string& reason)
    {
        reason.clear();
        if (command.mode == requestedCommand.mode && command.speed == requestedCommand.speed)
            return true;

        auto candidate = *this;
        if (!candidate.request(command, reason))
            return false;

        auto predicted = candidate;
        // Allow a stop, entry into the new pose, acceleration and a complete cycle.
        if (command.speed != 0.0 && !predicted.preview(80.0, reason))
            return false;
        if (!predicted.request({command.mode, 0.0}, reason) ||
            !predicted.preview(maxStopDuration, reason))
            return false;
        if (predicted.phase != Phase::Standing)
        {
            reason = "gait did not return to stand during preview";
            return false;
        }

        *this = candidate;
        return true;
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
