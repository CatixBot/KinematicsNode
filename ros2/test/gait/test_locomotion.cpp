#include "catix_kinematics/Locomotion.h"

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
        Locomotion motion(limits, stand, 0.1);
        Locomotion reference(limits, stand, 0.1);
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
        Locomotion motion(limits, stand, 0.1);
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
        Locomotion slow(limits, stand, 0.01);
        require(!slow.setSpeed({MotionMode::Linear, 0.0004}, reason), "infeasible joint velocity accepted");
        require(reason.find("velocity") != std::string::npos, reason);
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
        Locomotion motion(limits, stand, 0.1);
        JointAngles compact = stand;
        for (std::size_t joint = 0; joint < compact.size(); joint += 2)
            compact[joint] = std::copysign(25 * pi / 180, compact[joint]);

        accept(motion, {MotionMode::Angular, speed});
        auto angles = stand;
        bool entered = false;
        for (int step = 0; step < 690; ++step)
        {
            // At every phase, including entering the compact pose, zero must
            // be accepted and reach the original standing pose within 24 s.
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
            entered |= atPose(angles, compact);
            if (step < 80)
            {
                for (std::size_t joint = 1; joint < angles.size(); joint += 2)
                    require(std::abs(angles[joint] - stand[joint]) < 1e-5, "knee moved during entry");
            }
        }
        require(entered, "turn pose was never reached");

        // A reversal must first return to stand, then enter the turn pose again.
        accept(motion, {MotionMode::Angular, -speed});
        bool reachedStand = false;
        bool enteredAgain = false;
        for (int step = 0; step < 370; ++step)
        {
            angles = nextAngles(motion, angles);
            reachedStand |= atPose(angles, stand);
            enteredAgain |= reachedStand && atPose(angles, compact);
        }
        require(enteredAgain, "reversal did not pass through stand");

        accept(motion, {MotionMode::Linear, 0.0004});
        reachedStand = false;
        for (int step = 0; step < 450; ++step)
        {
            angles = nextAngles(motion, angles);
            reachedStand |= atPose(angles, stand);
        }
        require(reachedStand && !atPose(angles, compact), "turn to walk did not pass through stand");
    }

    void testInterruptedEntry()
    {
        Locomotion motion(limits, stand, 0.1);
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
        require(reachedStand, "interrupted entry did not return to stand");
    }

    void testStopNearSpeedLimit()
    {
        Locomotion motion(limits, stand, 0.1);
        accept(motion, {MotionMode::Linear, 0.000438});
        for (int step = 0; step < 600; ++step)
        {
            // A stop must remain feasible even where the steady gait is close
            // to its reserved speed limit. Check startup and all cycle phases.
            auto stopping = motion;
            accept(stopping, {MotionMode::Linear, 0.0});
            require(motion.nextTargets().has_value(), "motion stopped prematurely");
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
        testTurnTransitions(0.008);
        testTurnTransitions(-0.008);
        testInterruptedEntry();
        std::cout << "Locomotion preview and streaming tests passed.\n";
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
