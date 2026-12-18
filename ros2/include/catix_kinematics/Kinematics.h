#pragma once

#include <array>
#include <optional>
#include <string>

namespace catix_kinematics
{
    // Leg order: front left, front right, rear right, rear left.
    struct PolarCoordinates
    {
        double radialCoordinate;   // meters from the hip axis
        double angularCoordinate;  // radians from vertical down, positive forward
    };

    struct JointLimit
    {
        double lower;
        double upper;
    };

    struct FootSector
    {
        double minRadius;
        double maxRadius;
        double minAngle;
        double maxAngle;
    };

    using FootTargets = std::array<PolarCoordinates, 4>;
    // Hip first, knee second for each leg, using the URDF joint signs and zeros.
    using JointAngles = std::array<double, 8>;
    using JointLimits = std::array<JointLimit, 8>;
    using FootSectors = std::array<FootSector, 4>;

    class Kinematics
    {
    public:
        // Throws std::invalid_argument for an invalid joint configuration.
        explicit Kinematics(const JointLimits& limits);

        std::optional<FootTargets> forward(const JointAngles& angles, std::string& reason) const;
        std::optional<JointAngles> inverse(const FootTargets& targets, std::string& reason) const;

        // Lateral coordinates of the selected foot points relative to the body, in meters.
        static std::array<double, 4> footLateralPositions();

        // Conservative bounds of the workspace on the knee branch used in stand.
        const FootSectors& sectors() const;

    private:
        JointLimits limits;
        FootSectors footSectors;
    };
}
