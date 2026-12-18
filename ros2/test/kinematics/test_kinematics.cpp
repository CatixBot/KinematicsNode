#include "catix_kinematics/Kinematics.h"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

using namespace catix_kinematics;

namespace
{
    constexpr double pi = 3.14159265358979323846;
    constexpr std::array<double, 4> signs = {-1.0, 1.0, -1.0, 1.0};

    // Limits from 3d-printing-model/simulation/config/joint_limits.yaml.
    const JointLimits limits = {{
        {-pi / 2, 0.05}, {-pi / 2, 0.27},
        {-0.05, pi / 2}, {-0.27, pi / 2},
        {-pi / 2, 0.05}, {-pi / 2, 0.27},
        {-0.05, pi / 2}, {-0.27, pi / 2}
    }};

    void require(bool condition, const std::string& message)
    {
        if (!condition)
            throw std::runtime_error(message);
    }

    void expectNear(double actual, double expected, double tolerance, const std::string& message)
    {
        require(std::isfinite(actual) && std::abs(actual - expected) <= tolerance,
            message + ": expected " + std::to_string(expected) + ", got " + std::to_string(actual));
    }

    JointAngles pose(double hipDegrees, double kneeDegrees)
    {
        JointAngles result{};
        for (std::size_t leg = 0; leg < signs.size(); ++leg)
        {
            result[2 * leg] = signs[leg] * hipDegrees * pi / 180;
            result[2 * leg + 1] = signs[leg] * kneeDegrees * pi / 180;
        }
        return result;
    }

    void expectAngles(const JointAngles& actual, const JointAngles& expected, double tolerance)
    {
        for (std::size_t joint = 0; joint < actual.size(); ++joint)
            expectNear(actual[joint], expected[joint], tolerance, "joint " + std::to_string(joint));
    }

    FootTargets forward(const Kinematics& kinematics, const JointAngles& angles)
    {
        std::string reason;
        const auto targets = kinematics.forward(angles, reason);
        require(targets.has_value(), "forward failed: " + reason);
        return *targets;
    }

    void expectInverse(const Kinematics& kinematics, const FootTargets& targets, const JointAngles& angles)
    {
        std::string reason;
        const auto result = kinematics.inverse(targets, reason);
        require(result.has_value(), "inverse failed: " + reason);
        expectAngles(*result, angles, 0.001);
    }

    void testModelCoordinates(const Kinematics& kinematics)
    {
        struct ModelPose
        {
            double hipDegrees;
            double kneeDegrees;
            double frontX;
            double z;
        };

        // Independent fixtures obtained by applying the URDF joint transforms
        // to the selected STL vertices. Rear legs have mirrored X positions.
        const std::array<ModelPose, 4> fixtures = {{
            {0, 0, -0.0060824127, -0.0482135010},
            {60, 75, 0.0044766337, -0.1001137995},
            {35, 50, -0.0111618165, -0.0857838001},
            {75, 25, 0.0518384446, -0.0454446273}
        }};

        for (const auto& fixture : fixtures)
        {
            const auto angles = pose(fixture.hipDegrees, fixture.kneeDegrees);
            const auto targets = forward(kinematics, angles);
            FootTargets measured{};
            for (std::size_t leg = 0; leg < targets.size(); ++leg)
            {
                const double x = leg < 2 ? fixture.frontX : -fixture.frontX;
                const double radius = std::hypot(x, fixture.z);
                const double angle = std::atan2(x, -fixture.z);
                expectNear(targets[leg].radialCoordinate, radius, 1e-8, "STL radius");
                expectNear(targets[leg].angularCoordinate, angle, 1e-8, "STL polar angle");
                measured[leg] = {radius, angle};
            }
            expectInverse(kinematics, measured, angles);
        }
    }

    void testWorkspaceRoundTrips(const Kinematics& kinematics)
    {
        // Sweep across the configured joint ranges, including the end stops.
        for (int hipStep = 0; hipStep <= 10; ++hipStep)
        {
            for (int kneeStep = 0; kneeStep <= 10; ++kneeStep)
            {
                JointAngles angles{};
                for (std::size_t leg = 0; leg < signs.size(); ++leg)
                {
                    const auto& hip = limits[2 * leg];
                    const auto& knee = limits[2 * leg + 1];
                    const double hipFraction = (leg % 2 == 0 ? hipStep : 10 - hipStep) / 10.0;
                    const double kneeFraction = (leg < 2 ? kneeStep : 10 - kneeStep) / 10.0;
                    angles[2 * leg] = hip.lower + hipFraction * (hip.upper - hip.lower);
                    angles[2 * leg + 1] = knee.lower + kneeFraction * (knee.upper - knee.lower);
                }

                auto targets = forward(kinematics, angles);
                expectInverse(kinematics, targets, angles);
                // FootTargets.msg uses float32 for both polar coordinates.
                for (auto& target : targets)
                {
                    target.radialCoordinate = static_cast<float>(target.radialCoordinate);
                    target.angularCoordinate = static_cast<float>(target.angularCoordinate);
                }
                expectInverse(kinematics, targets, angles);
            }
        }
    }

    void expectRejection(const Kinematics& kinematics, const FootTargets& targets,
        std::size_t leg, const std::string& expectedReason)
    {
        std::string reason;
        require(!kinematics.inverse(targets, reason), "invalid pose was accepted");
        require(reason.find("leg " + std::to_string(leg) + ": ") == 0, "wrong leg in rejection: " + reason);
        require(reason.find(expectedReason) != std::string::npos, "unexpected rejection: " + reason);
    }

    void testInvalidTargets(const Kinematics& kinematics)
    {
        const auto stand = forward(kinematics, pose(60, 75));
        auto targets = stand;
        targets[0].radialCoordinate = 0.0;
        expectRejection(kinematics, targets, 0, "positive radius");
        targets[0].radialCoordinate = -0.1;
        expectRejection(kinematics, targets, 0, "positive radius");

        targets = stand;
        targets[1].angularCoordinate = std::numeric_limits<double>::quiet_NaN();
        expectRejection(kinematics, targets, 1, "finite coordinates");
        targets = stand;
        targets[2].radialCoordinate = std::numeric_limits<double>::infinity();
        expectRejection(kinematics, targets, 2, "finite coordinates");

        targets = stand;
        targets[3].radialCoordinate = 0.2;
        expectRejection(kinematics, targets, 3, "geometric reach");
        targets[3].radialCoordinate = 0.001;
        expectRejection(kinematics, targets, 3, "geometric reach");

        targets = stand;
        targets[0].angularCoordinate = kinematics.sectors()[0].minAngle - 0.1;
        expectRejection(kinematics, targets, 0, "workspace sector");

        // The target fits the leg lengths but requires a knee beyond its actual limit.
        auto extendedLimits = limits;
        extendedLimits[5].lower = -1.8;
        Kinematics extendedKinematics(extendedLimits);
        auto angles = pose(60, 75);
        angles[5] = -95 * pi / 180;
        targets = forward(extendedKinematics, angles);
        expectRejection(kinematics, targets, 2, "workspace sector");

        // The sector bounds alone are insufficient to validate the hip at a given radius.
        extendedLimits = limits;
        extendedLimits[0].lower = -1.8;
        Kinematics extendedHipKinematics(extendedLimits);
        angles = pose(60, 75);
        angles[0] = -95 * pi / 180;
        targets = forward(extendedHipKinematics, angles);
        expectRejection(kinematics, targets, 0, "joint angle outside limits");

        std::string reason;
        angles = pose(60, 75);
        angles[7] = std::numeric_limits<double>::quiet_NaN();
        require(!kinematics.forward(angles, reason) && reason.find("leg 3:") == 0,
            "forward accepted an invalid knee or reported the wrong leg");
        angles[7] = 2.0;
        require(!kinematics.forward(angles, reason) && reason.find("leg 3:") == 0,
            "forward accepted a knee outside joint limits");
    }

    void testInvalidLimits()
    {
        const auto expectInvalid = [](const JointLimits& invalid, const std::string& leg) {
            try
            {
                Kinematics kinematics(invalid);
                throw std::runtime_error("invalid configuration was accepted");
            }
            catch (const std::invalid_argument& error)
            {
                require(std::string(error.what()).find(leg) == 0, "wrong leg in configuration error");
            }
        };

        auto invalid = limits;
        invalid[0].upper = std::numeric_limits<double>::quiet_NaN();
        expectInvalid(invalid, "leg 0:");
        invalid = limits;
        invalid[3] = {0.5, 0.0};
        expectInvalid(invalid, "leg 1:");
        invalid = limits;
        invalid[5] = {1.0, 1.5};
        expectInvalid(invalid, "leg 2:");
    }
}

int main()
{
    try
    {
        const Kinematics kinematics(limits);
        testModelCoordinates(kinematics);
        testWorkspaceRoundTrips(kinematics);
        testInvalidTargets(kinematics);
        testInvalidLimits();
        std::cout << "Kinematics tests passed (4 STL poses, 121 workspace poses, invalid inputs and limits).\n";
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
