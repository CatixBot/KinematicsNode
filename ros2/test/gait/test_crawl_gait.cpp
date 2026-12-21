#include "catix_kinematics/CrawlGait.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

using namespace catix_kinematics;

namespace
{
    constexpr double tolerance = 1e-10;
    constexpr double period = 20.0;
    constexpr double dutyFactor = 0.8;
    constexpr double maximumLinearSpeed = 0.0005;
    constexpr std::array<double, 4> footY = {0.0445, -0.0445, -0.0445, 0.0445};
    constexpr std::array<std::size_t, 4> forwardOrder = {3, 0, 2, 1};
    constexpr std::array<std::size_t, 4> reverseOrder = {1, 2, 0, 3};

    struct Foot
    {
        double x;
        double z;
    };

    Foot cartesian(const PolarCoordinates& target)
    {
        return {target.radialCoordinate * std::sin(target.angularCoordinate),
            -target.radialCoordinate * std::cos(target.angularCoordinate)};
    }

    FootTargets makeStandingPose()
    {
        // Independent stand coordinates from the STL/URDF measurements in S2-02.
        constexpr double x = 0.0044766337;
        constexpr double z = -0.1001137995;
        const PolarCoordinates front{std::hypot(x, z), std::atan2(x, -z)};
        const PolarCoordinates rear{front.radialCoordinate, -front.angularCoordinate};
        return {front, front, rear, rear};
    }

    const FootTargets standingPose = makeStandingPose();

    void require(bool condition, const std::string& message)
    {
        if (!condition)
            throw std::runtime_error(message);
    }

    void expectNear(double actual, double expected, const std::string& name, double epsilon = tolerance)
    {
        require(std::isfinite(actual) && std::abs(actual - expected) <= epsilon,
            name + ": expected " + std::to_string(expected) + ", got " + std::to_string(actual));
    }

    void expectPose(const FootTargets& actual, const FootTargets& expected)
    {
        for (std::size_t leg = 0; leg < actual.size(); ++leg)
        {
            expectNear(actual[leg].radialCoordinate, expected[leg].radialCoordinate, "radius");
            expectNear(actual[leg].angularCoordinate, expected[leg].angularCoordinate, "polar angle");
        }
    }

    void setSpeed(CrawlGait& gait, SpeedCommand command, double now)
    {
        std::string reason;
        require(gait.setSpeed(command, now, reason), reason);
    }

    double expectedStep(SpeedCommand command, std::size_t leg)
    {
        const double velocity = command.mode == MotionMode::Linear ? command.speed : -command.speed * footY[leg];
        return velocity * period * dutyFactor;
    }

    void checkFootBounds(const FootTargets& targets)
    {
        unsigned swingFeet = 0;
        for (std::size_t leg = 0; leg < targets.size(); ++leg)
        {
            const auto foot = cartesian(targets[leg]);
            const auto stand = cartesian(standingPose[leg]);
            const double lift = foot.z - stand.z;
            require(std::abs(foot.x - stand.x) <= 0.004 + tolerance, "excessive horizontal travel");
            require(lift >= -tolerance && lift <= 0.003 + tolerance, "invalid foot height");
            swingFeet += lift > tolerance;
        }
        require(swingFeet <= 1, "more than one foot in swing");
    }

    void checkContinuity(const FootTargets& previous, const FootTargets& next, double elapsed)
    {
        for (std::size_t leg = 0; leg < next.size(); ++leg)
        {
            const auto oldFoot = cartesian(previous[leg]);
            const auto newFoot = cartesian(next[leg]);
            require(std::hypot(newFoot.x - oldFoot.x, newFoot.z - oldFoot.z) <= 0.005 * elapsed + tolerance,
                "discontinuous foot trajectory at leg " + std::to_string(leg));
        }
    }

    void testSteadyCycles(SpeedCommand command)
    {
        CrawlGait gait(standingPose, footY);
        setSpeed(gait, command, 0.0);
        expectPose(gait.update(0.0), standingPose);

        const auto& order = command.speed > 0.0 ? forwardOrder : reverseOrder;
        for (double start = period; start < 3 * period; start += period)
        {
            for (std::size_t rank = 0; rank < order.size(); ++rank)
            {
                const double swingStart = start + 0.5 + 5.0 * rank;
                const std::size_t leg = order[rank];
                const auto stand = cartesian(standingPose[leg]);
                const double step = expectedStep(command, leg);

                const auto first = cartesian(gait.update(swingStart)[leg]);
                expectNear(first.z, stand.z, "lift-off height");
                expectNear(first.x, stand.x - step / 2.0, "lift-off position");

                const auto beforeMid = gait.update(swingStart + 1.99);
                const auto mid = gait.update(swingStart + 2.0);
                checkFootBounds(mid);
                for (std::size_t index = 0; index < mid.size(); ++index)
                {
                    const auto foot = cartesian(mid[index]);
                    const auto reference = cartesian(standingPose[index]);
                    if (index == leg)
                    {
                        expectNear(foot.x, reference.x, "mid-swing position");
                        expectNear(foot.z - reference.z, 0.003 * std::abs(step) / 0.008, "swing height");
                    }
                    else
                    {
                        expectNear(foot.z, reference.z, "stance height");
                        expectNear((foot.x - cartesian(beforeMid[index]).x) / 0.01,
                            -expectedStep(command, index) / (period * dutyFactor), "stance velocity");
                    }
                }

                const auto last = cartesian(gait.update(swingStart + 4.0)[leg]);
                expectNear(last.z, stand.z, "touch-down height");
                expectNear(last.x, stand.x + step / 2.0, "touch-down position");
            }
        }

        // Another instance checks the ramp-up and both cycle boundaries densely,
        // including the samples between the swing phases.
        CrawlGait sweep(standingPose, footY);
        setSpeed(sweep, command, 0.0);
        auto previous = sweep.update(0.0);
        for (int sample = 1; sample <= 6000; ++sample)
        {
            const auto next = sweep.update(sample / 100.0);
            checkFootBounds(next);
            checkContinuity(previous, next, 0.01);
            previous = next;
        }
    }

    void testRepeatAndMagnitudeChange()
    {
        const SpeedCommand original{MotionMode::Linear, maximumLinearSpeed};
        const SpeedCommand slower{MotionMode::Linear, maximumLinearSpeed / 2.0};
        CrawlGait gait(standingPose, footY);
        CrawlGait reference(standingPose, footY);
        setSpeed(gait, original, 0.0);
        setSpeed(reference, original, 0.0);
        for (int sample = 1; sample <= 2500; ++sample)
        {
            const double now = sample / 100.0;
            setSpeed(gait, original, now);
            expectPose(gait.update(now), reference.update(now));
        }

        const auto before = gait.update(27.5);
        setSpeed(gait, slower, 27.5);
        expectPose(gait.update(27.5), before);
        auto previous = before;
        for (int sample = 1; sample <= 2000; ++sample)
        {
            const double now = 27.5 + sample / 100.0;
            setSpeed(gait, slower, now);
            const auto next = gait.update(now);
            checkFootBounds(next);
            checkContinuity(previous, next, 0.01);
            previous = next;
        }

        // The new speed is reached with the original phase after the ramp.
        CrawlGait slowerReference(standingPose, footY);
        setSpeed(slowerReference, slower, 0.0);
        expectPose(gait.update(47.5), slowerReference.update(47.5));
    }

    double testStop()
    {
        double maximumStopTime = 0.0;
        for (int phaseSample = 0; phaseSample < 80; ++phaseSample)
        {
            CrawlGait gait(standingPose, footY);
            setSpeed(gait, {MotionMode::Linear, maximumLinearSpeed}, 0.0);
            const double requestedAt = period + phaseSample * 0.25;
            auto previous = gait.update(requestedAt);
            setSpeed(gait, {MotionMode::Linear, 0.0}, requestedAt);
            expectPose(gait.update(requestedAt), previous);

            int sample = 0;
            while (!gait.isStanding() && sample < 2401)
            {
                const double now = requestedAt + ++sample / 100.0;
                setSpeed(gait, {MotionMode::Angular, 0.0}, now);
                const auto next = gait.update(now);
                checkFootBounds(next);
                checkContinuity(previous, next, 0.01);
                previous = next;
            }
            require(gait.isStanding(), "stop did not finish");
            const double elapsed = sample / 100.0;
            require(elapsed <= 24.01, "stop exceeded one cycle plus a swing");
            maximumStopTime = std::max(maximumStopTime, elapsed);
            expectPose(previous, standingPose);
            expectPose(gait.update(requestedAt + elapsed + 40.0), standingPose);
        }
        return maximumStopTime;
    }

    void testSwitch(SpeedCommand first, SpeedCommand second, bool replacePending)
    {
        CrawlGait gait(standingPose, footY);
        setSpeed(gait, first, 0.0);
        // At 22.5 s the first leg is halfway through its 4-second swing.
        auto previous = gait.update(22.5);
        setSpeed(gait, second, 22.5);
        expectPose(gait.update(22.5), previous);
        if (replacePending)
            second = {MotionMode::Angular, -0.01};

        for (int sample = 1; sample <= 2200; ++sample)
        {
            const double now = 22.5 + sample / 100.0;
            if (replacePending && sample == 300)
                setSpeed(gait, second, now);
            const auto next = gait.update(now);
            checkFootBounds(next);
            checkContinuity(previous, next, 0.01);
            previous = next;
        }

        // The old motion reaches stand at 44.5 s. A fresh cycle then ramps up.
        expectPose(gait.update(44.5), standingPose);
        CrawlGait newMotion(standingPose, footY);
        setSpeed(newMotion, second, 44.5);
        for (int sample = 1; sample <= 2500; ++sample)
        {
            const double now = 44.5 + sample / 100.0;
            const auto next = gait.update(now);
            expectPose(next, newMotion.update(now));
            checkContinuity(previous, next, 0.01);
            previous = next;
        }
    }

    void testInvalidInputs()
    {
        CrawlGait gait(standingPose, footY);
        setSpeed(gait, {MotionMode::Linear, 0.0}, 0.0);
        setSpeed(gait, {MotionMode::Angular, 0.0}, 1.0);
        require(gait.isStanding(), "zero speed started a step");
        expectPose(gait.update(10.0), standingPose);

        const SpeedCommand valid{MotionMode::Linear, maximumLinearSpeed};
        CrawlGait reference(standingPose, footY);
        setSpeed(gait, valid, 10.0);
        setSpeed(reference, valid, 10.0);
        std::string reason;
        for (const auto& invalid : std::array<SpeedCommand, 5>{{
            {MotionMode::Linear, 0.001}, {MotionMode::Angular, 1.0},
            {MotionMode::Linear, std::numeric_limits<double>::quiet_NaN()},
            {MotionMode::Angular, std::numeric_limits<double>::infinity()},
            {static_cast<MotionMode>(2), 0.0}
        }})
        {
            require(!gait.setSpeed(invalid, 11.0, reason) && !reason.empty(), "invalid command accepted");
        }
        require(!gait.setSpeed(valid, 9.0, reason), "backward clock accepted");
        require(!gait.setSpeed(valid, std::numeric_limits<double>::quiet_NaN(), reason), "invalid clock accepted");
        expectPose(gait.update(20.0), reference.update(20.0));
        expectPose(gait.update(20.0), reference.update(20.0));

        try
        {
            gait.update(19.0);
            throw std::runtime_error("backward update accepted");
        }
        catch (const std::invalid_argument&) {}

        CrawlConfig invalidConfig;
        invalidConfig.dutyFactor = 0.7;
        try
        {
            CrawlGait invalid(standingPose, footY, invalidConfig);
            throw std::runtime_error("overlapping swing intervals accepted");
        }
        catch (const std::invalid_argument&) {}

        auto invalidPose = standingPose;
        invalidPose[1].radialCoordinate = 0.0;
        try
        {
            CrawlGait invalid(invalidPose, footY);
            throw std::runtime_error("invalid standing geometry accepted");
        }
        catch (const std::invalid_argument&) {}
    }

    void testImmediateCommands()
    {
        CrawlGait gait(standingPose, footY);
        setSpeed(gait, {MotionMode::Linear, maximumLinearSpeed}, 0.0);
        setSpeed(gait, {MotionMode::Angular, 0.0}, 0.0);
        require(gait.isStanding(), "stop before first motion must keep stand");
        expectPose(gait.update(1.0), standingPose);

        const SpeedCommand angular{MotionMode::Angular, 0.008 / (period * dutyFactor * 0.0445)};
        setSpeed(gait, {MotionMode::Linear, maximumLinearSpeed}, 1.0);
        setSpeed(gait, angular, 1.0);
        CrawlGait reference(standingPose, footY);
        setSpeed(reference, angular, 1.0);
        expectPose(gait.update(2.0), reference.update(2.0));
    }

    void testDiagonalTurn(double speed)
    {
        CrawlConfig config;
        config.diagonal = true;
        config.dutyFactor = 0.6;
        config.maxStepHeight = 0.004;
        config.stopRampQuarters = 2;
        CrawlGait gait(standingPose, footY, config);
        setSpeed(gait, {MotionMode::Angular, speed}, 0.0);
        constexpr std::array<double, 5> times = {0.0, 0.2, 0.5, 0.8, 1.0};
        constexpr std::array<double, 5> progress = {0.0, 0.0, 0.5, 1.0, 1.0};
        constexpr std::array<double, 5> lifted = {0.0, 1.0, 1.0, 1.0, 0.0};
        const double swingDuration = period * (1.0 - config.dutyFactor);
        for (std::size_t pair = 0; pair < 2; ++pair)
        {
            const double start = period + (period / 2.0 - swingDuration) / 2.0 + pair * period / 2.0;
            const std::size_t swingingPair = speed > 0.0 ? pair : 1 - pair;
            for (std::size_t sample = 0; sample < times.size(); ++sample)
            {
                const auto targets = gait.update(start + times[sample] * swingDuration);
                for (std::size_t leg = 0; leg < targets.size(); ++leg)
                {
                    const auto foot = cartesian(targets[leg]);
                    const auto stand = cartesian(standingPose[leg]);
                    const bool swinging = leg % 2 == swingingPair;
                    const double step = -speed * footY[leg] * period * config.dutyFactor;
                    const double x = step * (progress[sample] - 0.5);
                    const double height = config.maxStepHeight * std::abs(step) / config.maxStepLength;
                    expectNear(foot.x, stand.x + (swinging ? x : -x), "diagonal stroke");
                    expectNear(foot.z, stand.z + (swinging ? height * lifted[sample] : 0.0), "diagonal lift");
                }
            }
        }
    }
}

int main()
{
    try
    {
        testSteadyCycles({MotionMode::Linear, maximumLinearSpeed});
        testSteadyCycles({MotionMode::Linear, -maximumLinearSpeed});
        testSteadyCycles({MotionMode::Angular, 0.01});
        testSteadyCycles({MotionMode::Angular, -0.01});
        testRepeatAndMagnitudeChange();
        const double stopTime = testStop();
        testSwitch({MotionMode::Linear, maximumLinearSpeed}, {MotionMode::Linear, -maximumLinearSpeed}, false);
        testSwitch({MotionMode::Angular, 0.01}, {MotionMode::Linear, maximumLinearSpeed}, false);
        testSwitch({MotionMode::Linear, maximumLinearSpeed}, {MotionMode::Angular, 0.01}, true);
        testInvalidInputs();
        testImmediateCommands();
        testDiagonalTurn(0.008);
        testDiagonalTurn(-0.008);
        std::cout << "Crawl tests passed. Maximum measured stop time: " << stopTime << " s.\n";
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
