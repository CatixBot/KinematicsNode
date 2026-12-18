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
        std::cout << "Locomotion preview and streaming tests passed.\n";
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
