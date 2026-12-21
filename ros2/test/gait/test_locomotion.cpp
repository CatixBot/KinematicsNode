#include "catix_kinematics/Locomotion.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

using namespace catix_kinematics;

namespace
{
    constexpr double pi = 3.14159265358979323846;
    const JointLimits limits = {{
        {-pi / 2, 0.05}, {-pi / 2, 0.27},
        {-0.05, pi / 2}, {-0.27, pi / 2},
        {-pi / 2, 0.05}, {-pi / 2, 0.27},
        {-0.05, pi / 2}, {-0.27, pi / 2}
    }};
    const JointAngles stand = {
        -pi / 3, -pi * 75 / 180, pi / 3, pi * 75 / 180,
        -pi / 3, -pi * 75 / 180, pi / 3, pi * 75 / 180
    };

    TrajectoryTiming servoTiming(double maximumVelocity)
    {
        return [maximumVelocity](const std::vector<TimedJointPose>& path, std::string&) {
            double scale = 0.0;
            for (std::size_t index = 1; index < path.size(); ++index)
            {
                double required = 0.02;
                for (std::size_t joint = 0; joint < path[index].angles.size(); ++joint)
                    required = std::max(required, std::abs(path[index].angles[joint] - path[index - 1].angles[joint]) / maximumVelocity);
                scale = std::max(scale, required / path[index].duration);
            }
            return std::optional<double>(scale);
        };
    }

    void require(bool condition, const std::string& message)
    {
        if (!condition)
            throw std::runtime_error(message);
    }

    void expectSame(const FootTargets& first, const FootTargets& second)
    {
        for (std::size_t leg = 0; leg < first.size(); ++leg)
        {
            require(first[leg].radialCoordinate == second[leg].radialCoordinate, "radius changed after rejected or repeated command");
            require(first[leg].angularCoordinate == second[leg].angularCoordinate, "angle changed after rejected or repeated command");
        }
    }

    void accept(Locomotion& motion, SpeedCommand command)
    {
        std::string reason;
        require(motion.setSpeed(command, reason), reason);
    }

    void testMotion(SpeedCommand command)
    {
        Locomotion motion(limits, stand, servoTiming(0.1), 0.1);
        Locomotion reference(limits, stand, servoTiming(0.1), 0.1);
        Kinematics kinematics(limits);
        std::string reason;
        require(!motion.nextTargets(), "motion started without command");
        accept(motion, {MotionMode::Linear, 0.0});
        require(!motion.nextTargets(), "zero started motion");
        accept(motion, command);
        accept(reference, command);
        auto previous = stand;

        for (int step = 0; step < 450; ++step)
        {
            if (step == 50)
                accept(motion, command);
            if (step == 75)
            {
                require(!motion.setSpeed({MotionMode::Linear, 0.01}, reason), "excessive command accepted");
                require(!motion.setSpeed({MotionMode::Angular, std::numeric_limits<double>::quiet_NaN()}, reason),
                    "NaN command accepted");
            }

            const auto target = motion.nextTargets();
            const auto expected = reference.nextTargets();
            require(target && expected, "motion stopped prematurely");
            expectSame(*target, *expected);
            const auto angles = kinematics.inverse(*target, reason);
            require(angles.has_value(), reason);
            for (std::size_t joint = 0; joint < angles->size(); ++joint)
                require(std::abs((*angles)[joint] - previous[joint]) <= 0.008, "rate limit exceeded");
            previous = *angles;
        }

        accept(motion, {MotionMode::Linear, 0.0});
        int samples = 0;
        while (const auto target = motion.nextTargets())
        {
            const auto angles = kinematics.inverse(*target, reason);
            require(angles.has_value(), reason);
            for (std::size_t joint = 0; joint < angles->size(); ++joint)
                require(std::abs((*angles)[joint] - previous[joint]) <= 0.008, "stop rate limit exceeded");
            previous = *angles;
            require(++samples <= 241, "stop did not finish");
        }
        for (std::size_t joint = 0; joint < previous.size(); ++joint)
            require(std::abs(previous[joint] - stand[joint]) < 0.001, "stop did not reach stand");
        require(!motion.nextTargets(), "targets continued after stop");
    }

    void testTransitions()
    {
        Locomotion motion(limits, stand, servoTiming(0.1), 0.1);
        accept(motion, {MotionMode::Linear, 0.0004});
        for (int step = 0; step < 220; ++step)
            require(motion.nextTargets().has_value(), "motion stopped");
        accept(motion, {MotionMode::Linear, -0.0004});
        for (int step = 0; step < 50; ++step)
            require(motion.nextTargets().has_value(), "reversal stopped");
        accept(motion, {MotionMode::Angular, 0.008});
        for (int step = 0; step < 700; ++step)
            require(motion.nextTargets().has_value(), "mode switch stopped");

        std::string reason;
        Locomotion slow(limits, stand, servoTiming(0.01), 0.1);
        require(!slow.setSpeed({MotionMode::Linear, 0.0004}, reason), "infeasible joint velocity accepted");
        require(reason.find("servo capability") != std::string::npos, reason);
        require(!slow.nextTargets(), "rejected command started motion");
    }

    JointAngles nextAngles(Locomotion& motion, const JointAngles& previous)
    {
        Kinematics kinematics(limits);
        std::string reason;
        const auto targets = motion.nextTargets();
        require(targets.has_value(), "motion ended early");
        const auto angles = kinematics.inverse(*targets, reason);
        require(angles.has_value(), reason);
        for (std::size_t joint = 0; joint < angles->size(); ++joint)
            require(std::abs((*angles)[joint] - previous[joint]) <= 0.0085, "transition rate exceeded");
        return *angles;
    }

    bool atPose(const JointAngles& angles, const JointAngles& pose)
    {
        for (std::size_t joint = 0; joint < angles.size(); ++joint)
            if (std::abs(angles[joint] - pose[joint]) > 1e-5)
                return false;
        return true;
    }

    void testTurnTransitions(double speed)
    {
        Locomotion motion(limits, stand, servoTiming(0.1), 0.1);
        accept(motion, {MotionMode::Angular, speed});
        auto angles = stand;
        bool moved = false;
        for (int step = 0; step < 690; ++step)
        {
            // At every phase, zero must reach the original standing pose within 24 s.
            auto stopping = motion;
            accept(stopping, {MotionMode::Linear, 0.0});
            auto stopped = angles;
            int samples = 0;
            while (const auto targets = stopping.nextTargets())
            {
                Kinematics kinematics(limits);
                std::string reason;
                const auto next = kinematics.inverse(*targets, reason);
                require(next.has_value(), reason);
                for (std::size_t joint = 0; joint < next->size(); ++joint)
                    require(std::abs((*next)[joint] - stopped[joint]) <= 0.0085, "stop rate exceeded");
                stopped = *next;
                require(++samples <= 240, "turn stop took longer than 24 s");
            }
            require(atPose(stopped, stand), "turn stop did not return to stand");

            angles = nextAngles(motion, angles);
            moved |= !atPose(angles, stand);
        }
        require(moved, "turn did not move");

        // A reversal must first return to stand, then start the next gait.
        accept(motion, {MotionMode::Angular, -speed});
        bool reachedStand = false;
        bool movedAgain = false;
        for (int step = 0; step < 370; ++step)
        {
            angles = nextAngles(motion, angles);
            reachedStand |= atPose(angles, stand);
            movedAgain |= reachedStand && !atPose(angles, stand);
        }
        require(movedAgain, "reversal did not pass through stand");

        accept(motion, {MotionMode::Linear, 0.0004});
        reachedStand = false;
        movedAgain = false;
        for (int step = 0; step < 450; ++step)
        {
            angles = nextAngles(motion, angles);
            reachedStand |= atPose(angles, stand);
            movedAgain |= reachedStand && !atPose(angles, stand);
        }
        require(movedAgain, "turn to walk did not pass through stand");
    }

    void testInterruptedTurn()
    {
        Locomotion motion(limits, stand, servoTiming(0.1), 0.1);
        accept(motion, {MotionMode::Angular, 0.008});
        auto angles = stand;
        for (int step = 0; step < 30; ++step)
            angles = nextAngles(motion, angles);
        accept(motion, {MotionMode::Angular, -0.008});
        for (int step = 0; step < 10; ++step)
            angles = nextAngles(motion, angles);
        accept(motion, {MotionMode::Linear, 0.0004});
        bool reachedStand = false;
        for (int step = 0; step < 300; ++step)
        {
            angles = nextAngles(motion, angles);
            reachedStand |= atPose(angles, stand);
        }
        require(reachedStand, "interrupted turn did not return to stand");
    }

    void testAdaptivePeriod()
    {
        // A faster virtual servo can execute a shorter cycle at a body speed
        // above the previous fixed 20-second gait limit.
        Locomotion motion(limits, stand, servoTiming(0.5), 0.1);
        accept(motion, {MotionMode::Linear, 0.001});
        for (int step = 0; step < 300; ++step)
            require(motion.nextTargets().has_value(), "adaptive gait stopped early");
        accept(motion, {MotionMode::Linear, 0.0});
        int samples = 0;
        while (motion.nextTargets())
            require(++samples <= 125, "adaptive gait did not stop in its shorter cycle");
        require(samples > 0, "adaptive gait skipped stopping");
    }

    void testStopNearSpeedLimit()
    {
        Locomotion motion(limits, stand, servoTiming(0.1), 0.1);
        accept(motion, {MotionMode::Linear, 0.00047});
        for (int step = 0; step < 600; ++step)
        {
            // A stop must remain feasible even where the steady gait is close
            // to its reserved speed limit. Check startup and all cycle phases.
            auto stopping = motion;
            accept(stopping, {MotionMode::Linear, 0.0});
            require(motion.nextTargets().has_value(), "motion stopped prematurely");
        }
    }

    void testDefaultInterval()
    {
        Locomotion motion(limits, stand, servoTiming(10.0));
        accept(motion, {MotionMode::Linear, 0.01});
        for (int step = 0; step < 100; ++step)
            require(motion.nextTargets().has_value(), "10 mm/s gait stopped early");
        accept(motion, {MotionMode::Linear, 0.0});
        int samples = 0;
        while (motion.nextTargets())
            require(++samples <= 65, "10 mm/s gait did not stop");
        require(samples > 0, "10 mm/s gait skipped stopping");

        // The same gait should have the same phase at equal times even when
        // the cycle period is not a multiple of either command interval.
        Locomotion fine(limits, stand, servoTiming(10.0));
        Locomotion coarse(limits, stand, servoTiming(10.0), 0.04);
        accept(fine, {MotionMode::Linear, 0.0093});
        accept(coarse, {MotionMode::Linear, 0.0093});
        for (int step = 0; step < 100; ++step)
        {
            require(fine.nextTargets().has_value(), "fine gait stopped early");
            const auto first = fine.nextTargets();
            const auto second = coarse.nextTargets();
            require(first && second, "gait stopped early");
            for (std::size_t leg = 0; leg < first->size(); ++leg)
            {
                require(std::abs((*first)[leg].radialCoordinate - (*second)[leg].radialCoordinate) < 1e-6,
                    "radial coordinate depends on the command interval");
                require(std::abs((*first)[leg].angularCoordinate - (*second)[leg].angularCoordinate) < 1e-6,
                    "angular coordinate depends on the command interval");
            }
        }
    }

    void testDefaultTurn()
    {
        Locomotion motion(limits, stand, servoTiming(10.0));
        accept(motion, {MotionMode::Angular, 0.008});
        auto angles = stand;
        bool moved = false;
        for (int step = 0; step < 1000; ++step)
        {
            angles = nextAngles(motion, angles);
            moved |= !atPose(angles, stand);
            for (std::size_t joint = 0; joint < angles.size(); joint += 2)
                require(std::abs(angles[joint] - stand[joint]) < 0.2, "turn moved a hip away from the standing pose");
        }
        require(moved, "turn did not move at the default command interval");
        accept(motion, {MotionMode::Angular, 0.0});
        Kinematics kinematics(limits);
        std::string reason;
        int samples = 0;
        while (const auto target = motion.nextTargets())
        {
            const auto next = kinematics.inverse(*target, reason);
            require(next.has_value(), reason);
            angles = *next;
            require(++samples <= 901, "turn did not stop within half a cycle plus one swing");
        }
        require(atPose(angles, stand), "turn did not return to stand at the default interval");
    }

    void testWiderSteps()
    {
        Locomotion motion(limits, stand, servoTiming(10.0));
        for (double speed : {0.01, 0.02, 0.01, 0.08, -0.08})
        {
            accept(motion, {MotionMode::Linear, speed});
            double minX = 1.0;
            double maxX = -1.0;
            for (int step = 0; step < 300; ++step)
            {
                const auto targets = motion.nextTargets();
                require(targets.has_value(), "motion stopped during a speed change");
                if (step < 200)
                    continue;
                const auto& foot = (*targets)[0];
                const double x = foot.radialCoordinate * std::sin(foot.angularCoordinate);
                minX = std::min(minX, x);
                maxX = std::max(maxX, x);
            }
            const double expected = std::min(0.032, 0.8 * std::abs(speed));
            require(std::abs(maxX - minX - expected) < 0.002, "step length did not follow the requested speed");
        }
    }
}

int main()
{
    try
    {
        testMotion({MotionMode::Linear, 0.0004});
        testMotion({MotionMode::Linear, -0.0004});
        testMotion({MotionMode::Angular, 0.008});
        testMotion({MotionMode::Angular, -0.008});
        testTransitions();
        testStopNearSpeedLimit();
        testAdaptivePeriod();
        testTurnTransitions(0.008);
        testTurnTransitions(-0.008);
        testInterruptedTurn();
        testDefaultInterval();
        testWiderSteps();
        testDefaultTurn();
        std::cout << "Locomotion preview and streaming tests passed.\n";
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
