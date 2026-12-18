#include "catix_kinematics/CrawlGait.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace catix_kinematics
{
    namespace
    {
        constexpr double pi = 3.14159265358979323846;
        constexpr double quarterCycle = 0.25;
        // Indices are front left, front right, rear right, rear left.
        // The ranks give the forward swing order 3, 0, 2, 1.
        constexpr std::array<std::size_t, 4> swingRank = {1, 3, 2, 0};

        double smoothstep(double fraction)
        {
            const double u = std::clamp(fraction, 0.0, 1.0);
            return u * u * (3.0 - 2.0 * u);
        }

        double wrapPhase(double value)
        {
            return value - std::floor(value);
        }

        bool sameCommand(const SpeedCommand& first, const SpeedCommand& second)
        {
            return first.mode == second.mode && first.speed == second.speed;
        }
    }

    CrawlGait::CrawlGait(const FootTargets& standingPose, const std::array<double, 4>& footY,
        const CrawlConfig& config)
        : standingPose(standingPose), footY(footY), config(config)
    {
        if (!std::isfinite(config.cycleDuration) || config.cycleDuration <= 0.0 ||
            !std::isfinite(config.dutyFactor) || config.dutyFactor < 0.75 || config.dutyFactor >= 1.0 ||
            !std::isfinite(config.maxStepLength) || config.maxStepLength <= 0.0 ||
            !std::isfinite(config.maxStepHeight) || config.maxStepHeight < 0.0 || config.stopRampQuarters == 0)
            throw std::invalid_argument("invalid crawl configuration");

        for (std::size_t leg = 0; leg < standingPose.size(); ++leg)
        {
            const auto& target = standingPose[leg];
            const bool left = leg == 0 || leg == 3;
            if (!std::isfinite(target.radialCoordinate) || target.radialCoordinate <= 0.0 ||
                !std::isfinite(target.angularCoordinate) || !std::isfinite(footY[leg]) ||
                (left ? footY[leg] <= 0.0 : footY[leg] >= 0.0))
                throw std::invalid_argument("invalid standing geometry for leg " + std::to_string(leg));

            standingFeet[leg] = {target.radialCoordinate * std::sin(target.angularCoordinate),
                -target.radialCoordinate * std::cos(target.angularCoordinate)};
        }
    }

    bool CrawlGait::validTime(double now) const
    {
        return std::isfinite(now) && (!lastTime || now >= *lastTime);
    }

    double CrawlGait::stride(const SpeedCommand& command, std::size_t leg) const
    {
        const double velocity = command.mode == MotionMode::Linear ? command.speed : -command.speed * footY[leg];
        const double supportDuration = config.cycleDuration * config.dutyFactor;
        return velocity * supportDuration;
    }

    bool CrawlGait::validCommand(const SpeedCommand& command, std::string& reason) const
    {
        if (!std::isfinite(command.speed) ||
            (command.mode != MotionMode::Linear && command.mode != MotionMode::Angular))
        {
            reason = "invalid speed command";
            return false;
        }

        for (std::size_t leg = 0; leg < standingPose.size(); ++leg)
        {
            const double length = std::abs(stride(command, leg));
            // Allow rounding when the requested speed corresponds to the maximum step.
            if (!std::isfinite(length) || length > config.maxStepLength + 1e-12)
            {
                reason = "step length exceeds crawl limit for leg " + std::to_string(leg);
                return false;
            }
        }
        return true;
    }

    void CrawlGait::beginRamp(double from, double to, double now, double duration)
    {
        rampFrom = from;
        rampTo = to;
        rampStart = now;
        rampDuration = duration;
    }

    double CrawlGait::currentSpeed(double now) const
    {
        return rampFrom + (rampTo - rampFrom) * smoothstep((now - rampStart) / rampDuration);
    }

    double CrawlGait::phase(double now) const
    {
        return wrapPhase((now - cycleStart) / config.cycleDuration);
    }

    double CrawlGait::remainingSwingTime(double now) const
    {
        const double swing = 1.0 - config.dutyFactor;
        const double halfGap = (quarterCycle - swing) / 2.0;
        const double withinQuarter = std::fmod(phase(now) + quarterCycle - halfGap, quarterCycle);
        return std::max(0.0, swing - withinQuarter) * config.cycleDuration;
    }

    void CrawlGait::beginMotion(const SpeedCommand& command, double now)
    {
        activeCommand = command;
        cycleStart = now;
        beginRamp(0.0, command.speed, now, config.cycleDuration);
        state = State::Moving;
    }

    void CrawlGait::advance(double now)
    {
        if (state == State::Stopping && now - rampStart >= rampDuration)
        {
            const double stoppedAt = rampStart + rampDuration;
            state = State::Standing;
            if (pendingCommand.speed != 0.0)
                beginMotion(pendingCommand, stoppedAt);
        }
        lastTime = now;
    }

    bool CrawlGait::setSpeed(const SpeedCommand& command, double now, std::string& reason)
    {
        reason.clear();
        if (!validTime(now))
        {
            reason = "time must be finite and nondecreasing";
            return false;
        }
        if (!validCommand(command, reason))
            return false;

        advance(now);
        if (state == State::Standing)
        {
            if (command.speed != 0.0)
                beginMotion(command, now);
        }
        else if (state == State::Stopping)
        {
            pendingCommand = command;
        }
        else if (!sameCommand(command, activeCommand))
        {
            const double speed = currentSpeed(now);
            const bool sameDirection = command.speed != 0.0 && command.mode == activeCommand.mode &&
                std::signbit(command.speed) == std::signbit(activeCommand.speed);
            if (speed == 0.0)
            {
                state = State::Standing;
                if (command.speed != 0.0)
                    beginMotion(command, now);
            }
            else if (sameDirection)
            {
                activeCommand = command;
                beginRamp(speed, command.speed, now, config.cycleDuration);
            }
            else
            {
                pendingCommand = command;
                // End the deceleration in an all-feet-down interval. Keep the
                // current phase and swing order until the amplitude reaches zero.
                beginRamp(speed, 0.0, now, config.cycleDuration * quarterCycle * config.stopRampQuarters + remainingSwingTime(now));
                state = State::Stopping;
            }
        }
        return true;
    }

    FootTargets CrawlGait::update(double now)
    {
        if (!validTime(now))
            throw std::invalid_argument("time must be finite and nondecreasing");
        advance(now);
        if (state == State::Standing)
            return standingPose;

        const double speed = currentSpeed(now);
        if (speed == 0.0)
            return standingPose;

        const double swing = 1.0 - config.dutyFactor;
        const double halfGap = (quarterCycle - swing) / 2.0;
        const double cyclePhase = phase(now);
        FootTargets targets{};
        for (std::size_t leg = 0; leg < targets.size(); ++leg)
        {
            const auto rank = activeCommand.speed > 0.0 ? swingRank[leg] : 3 - swingRank[leg];
            const double legPhase = wrapPhase(cyclePhase - halfGap - rank * quarterCycle);
            const double step = std::clamp(stride({activeCommand.mode, speed}, leg),
                -config.maxStepLength, config.maxStepLength);
            double x;
            double lift = 0.0;
            if (legPhase < swing)
            {
                const double u = legPhase / swing;
                x = step * (smoothstep(u) - 0.5);
                const double sine = std::sin(pi * u);
                const double amplitude = std::abs(step) / config.maxStepLength;
                lift = config.maxStepHeight * amplitude * sine * sine;
            }
            else
            {
                const double u = (legPhase - swing) / config.dutyFactor;
                x = step * (0.5 - u);
            }

            x += standingFeet[leg].x;
            const double z = standingFeet[leg].z + lift;
            targets[leg] = {std::hypot(x, z), std::atan2(x, -z)};
        }
        return targets;
    }

    bool CrawlGait::isStanding() const
    {
        return state == State::Standing;
    }

    bool CrawlGait::isStopping() const
    {
        return state == State::Stopping;
    }
}
