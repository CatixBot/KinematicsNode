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
        constexpr double halfCycle = 0.5;
        constexpr double liftFraction = 0.2; // first and last fifth of diagonal swing
        // Indices are front left, front right, rear right, rear left.
        // The ranks give the forward swing order 3, 0, 2, 1.
        constexpr std::array<std::size_t, 4> swingRank = {1, 3, 2, 0};
        constexpr std::array<std::size_t, 4> diagonalRank = {0, 1, 0, 1};

        double smoothstep(double fraction)
        {
            const double u = std::clamp(fraction, 0.0, 1.0);
            return u * u * (3.0 - 2.0 * u);
        }

        double wrapPhase(double value)
        {
            return value - std::floor(value);
        }

        double transferProgress(double swingPhase)
        {
            return smoothstep((swingPhase - liftFraction) / (1.0 - 2.0 * liftFraction));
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
            !std::isfinite(config.dutyFactor) || config.dutyFactor < 1.0 - phaseInterval() || config.dutyFactor >= 1.0 ||
            !std::isfinite(config.maxStepLength) || config.maxStepLength <= 0.0 ||
            !std::isfinite(config.maxStepHeight) || config.maxStepHeight < 0.0 || config.stopRampQuarters == 0 ||
            (config.diagonal && config.stopRampQuarters % 2 != 0))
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

    double CrawlGait::phaseInterval() const
    {
        return config.diagonal ? halfCycle : quarterCycle;
    }

    double CrawlGait::remainingSwingTime(double now) const
    {
        const double swing = 1.0 - config.dutyFactor;
        const double interval = phaseInterval();
        const double halfGap = (interval - swing) / 2.0;
        const double withinInterval = std::fmod(phase(now) + interval - halfGap, interval);
        return std::max(0.0, swing - withinInterval) * config.cycleDuration;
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

    CrawlGait::CartesianFoot CrawlGait::crawlOffset(double legPhase, double step) const
    {
        const double swing = 1.0 - config.dutyFactor;
        if (legPhase < swing)
        {
            const double u = legPhase / swing;
            const double sine = std::sin(pi * u);
            const double amplitude = std::abs(step) / config.maxStepLength;
            return {step * (smoothstep(u) - 0.5), config.maxStepHeight * amplitude * sine * sine};
        }
        const double u = (legPhase - swing) / config.dutyFactor;
        return {step * (0.5 - u), 0.0};
    }

    CrawlGait::CartesianFoot CrawlGait::diagonalOffset(double legPhase, double step) const
    {
        const double swing = 1.0 - config.dutyFactor;
        if (legPhase < swing)
        {
            const double u = legPhase / swing;
            const double amplitude = std::abs(step) / config.maxStepLength;
            const double lift = smoothstep(u / liftFraction) * smoothstep((1.0 - u) / liftFraction);
            return {step * (transferProgress(u) - 0.5), config.maxStepHeight * amplitude * lift};
        }

        // Push only after the other diagonal has lifted and before it lands.
        const double otherSwingPhase = (legPhase - halfCycle) / swing;
        return {step * (0.5 - transferProgress(otherSwingPhase)), 0.0};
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
        const double interval = phaseInterval();
        const double halfGap = (interval - swing) / 2.0;
        const double cyclePhase = phase(now);
        const auto& ranks = config.diagonal ? diagonalRank : swingRank;
        const unsigned lastRank = config.diagonal ? 1 : 3;
        FootTargets targets{};
        for (std::size_t leg = 0; leg < targets.size(); ++leg)
        {
            const auto rank = activeCommand.speed > 0.0 ? ranks[leg] : lastRank - ranks[leg];
            const double legPhase = wrapPhase(cyclePhase - halfGap - rank * interval);
            const double step = std::clamp(stride({activeCommand.mode, speed}, leg),
                -config.maxStepLength, config.maxStepLength);
            const auto offset = config.diagonal ? diagonalOffset(legPhase, step) : crawlOffset(legPhase, step);
            const double x = standingFeet[leg].x + offset.x;
            const double z = standingFeet[leg].z + offset.z;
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

    double CrawlGait::cycleDuration() const
    {
        return config.cycleDuration;
    }

    double CrawlGait::stepLengthLimit() const
    {
        return config.maxStepLength;
    }
}
