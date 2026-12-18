#include "catix_kinematics/Kinematics.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>

namespace catix_kinematics
{
    namespace
    {
        constexpr double pi = 3.14159265358979323846;
        // The ROS foot coordinates are float32. Allow only rounding at the bounds.
        constexpr double radiusTolerance = 1e-8;
        constexpr double angleTolerance = 1e-6;
        constexpr double cosineTolerance = 1e-12;
        constexpr double upperLength = 0.049;
        // Midpoint of the STL foot edge that is lowest in the standing pose.
        // The components are measured from the knee at zero in the front-leg plane.
        constexpr double lowerFootX = 0.042917587280273437;
        constexpr double lowerFootZ = -0.048213500976562504;
        const double lowerLength = std::hypot(lowerFootX, lowerFootZ);
        const double kneeZero = std::atan2(-lowerFootZ, lowerFootX);

        // Positive normalized hip and knee angles move toward the standing pose.
        constexpr std::array<double, 4> jointSigns = {-1.0, 1.0, -1.0, 1.0};

        double frontSign(std::size_t leg)
        {
            return leg < 2 ? 1.0 : -1.0;
        }

        bool within(double value, double lower, double upper, double tolerance = angleTolerance)
        {
            return std::isfinite(value) && value >= lower - tolerance && value <= upper + tolerance;
        }

        std::string legReason(std::size_t leg, const std::string& reason)
        {
            return "leg " + std::to_string(leg) + ": " + reason;
        }

        JointLimit normalizedLimit(const JointLimit& limit, double sign)
        {
            return sign > 0 ? limit : JointLimit{-limit.upper, -limit.lower};
        }

        double radiusForKnee(double beta)
        {
            return std::hypot(upperLength - lowerLength * std::cos(beta), lowerLength * std::sin(beta));
        }

        // Angle between the upper link and the hip-to-foot vector.
        double hipTriangleAngle(double beta)
        {
            return std::atan2(lowerLength * std::sin(beta), upperLength - lowerLength * std::cos(beta));
        }

        FootSector makeSector(std::size_t leg, const JointLimits& limits)
        {
            const auto hip = normalizedLimit(limits[2 * leg], jointSigns[leg]);
            const auto knee = normalizedLimit(limits[2 * leg + 1], jointSigns[leg]);
            const double betaMin = std::max(0.0, kneeZero + knee.lower);
            const double betaMax = std::min(pi, kneeZero + knee.upper);
            if (betaMin > betaMax)
                throw std::invalid_argument(legReason(leg, "knee limits exclude the standing branch"));

            // On this branch r increases and the triangle angle decreases with beta
            // because the lower link is longer than the upper link.
            double minAngle = hip.lower + hipTriangleAngle(betaMax) - pi / 2;
            double maxAngle = hip.upper + hipTriangleAngle(betaMin) - pi / 2;
            if (minAngle < -pi || maxAngle > pi)
            {
                // A wrapped sector cannot be represented by one angular interval.
                minAngle = -pi;
                maxAngle = pi;
            }
            if (frontSign(leg) < 0)
            {
                std::swap(minAngle, maxAngle);
                minAngle = -minAngle;
                maxAngle = -maxAngle;
            }
            return {radiusForKnee(betaMin), radiusForKnee(betaMax), minAngle, maxAngle};
        }

        bool validLimit(const JointLimit& limit)
        {
            return std::isfinite(limit.lower) && std::isfinite(limit.upper) && limit.lower <= limit.upper;
        }

        // Select an equivalent joint angle in the configured range, including
        // when atan2 has wrapped the foot direction across -pi or pi.
        double hipAngleInRange(double angle, const JointLimit& limit)
        {
            if (within(angle, limit.lower, limit.upper))
                return angle;
            const double turns = std::ceil((limit.lower - angle - angleTolerance) / (2 * pi));
            return angle + turns * 2 * pi;
        }
    }

    Kinematics::Kinematics(const JointLimits& limits)
        : limits(limits)
    {
        for (std::size_t leg = 0; leg < footSectors.size(); ++leg)
        {
            if (!validLimit(limits[2 * leg]) || !validLimit(limits[2 * leg + 1]))
                throw std::invalid_argument(legReason(leg, "invalid joint limits"));
            footSectors[leg] = makeSector(leg, limits);
        }
    }

    std::optional<FootTargets> Kinematics::forward(const JointAngles& angles, std::string& reason) const
    {
        reason.clear();
        FootTargets targets{};
        for (std::size_t leg = 0; leg < targets.size(); ++leg)
        {
            const std::size_t hipIndex = 2 * leg;
            const std::size_t kneeIndex = hipIndex + 1;
            if (!within(angles[hipIndex], limits[hipIndex].lower, limits[hipIndex].upper) ||
                !within(angles[kneeIndex], limits[kneeIndex].lower, limits[kneeIndex].upper))
            {
                reason = legReason(leg, "joint angle outside limits or non-finite");
                return std::nullopt;
            }

            const double hip = jointSigns[leg] * angles[hipIndex];
            const double beta = kneeZero + jointSigns[leg] * angles[kneeIndex];
            if (!within(beta, 0.0, pi))
            {
                reason = legReason(leg, "knee angle outside the standing branch");
                return std::nullopt;
            }

            const double x = frontSign(leg) * (-upperLength * std::cos(hip) + lowerLength * std::cos(beta - hip));
            const double z = -upperLength * std::sin(hip) - lowerLength * std::sin(beta - hip);
            targets[leg] = {std::hypot(x, z), std::atan2(x, -z)};
        }
        return targets;
    }

    std::optional<JointAngles> Kinematics::inverse(const FootTargets& targets, std::string& reason) const
    {
        reason.clear();
        JointAngles angles{};
        for (std::size_t leg = 0; leg < targets.size(); ++leg)
        {
            const auto& target = targets[leg];
            const double radius = target.radialCoordinate;
            if (!std::isfinite(radius) || radius <= 0.0 || !std::isfinite(target.angularCoordinate))
            {
                reason = legReason(leg, "foot target must have finite coordinates and a positive radius");
                return std::nullopt;
            }
            if (!within(radius, std::abs(upperLength - lowerLength), upperLength + lowerLength, radiusTolerance))
            {
                reason = legReason(leg, "foot target outside geometric reach");
                return std::nullopt;
            }

            const auto& sector = footSectors[leg];
            if (!within(radius, sector.minRadius, sector.maxRadius, radiusTolerance) ||
                !within(target.angularCoordinate, sector.minAngle, sector.maxAngle))
            {
                reason = legReason(leg, "foot target outside workspace sector");
                return std::nullopt;
            }

            const double roundedRadius = std::clamp(radius, sector.minRadius, sector.maxRadius);
            const double cosine = (upperLength * upperLength + lowerLength * lowerLength - roundedRadius * roundedRadius) /
                (2 * upperLength * lowerLength);
            if (!within(cosine, -1.0, 1.0, cosineTolerance))
            {
                reason = legReason(leg, "foot target outside geometric reach");
                return std::nullopt;
            }
            // The included knee angle is unique on the branch that contains stand.
            const double beta = std::acos(std::clamp(cosine, -1.0, 1.0));
            const double hip = frontSign(leg) * target.angularCoordinate + pi / 2 - hipTriangleAngle(beta);
            const std::size_t hipIndex = 2 * leg;
            const std::size_t kneeIndex = hipIndex + 1;
            const auto& hipLimit = limits[hipIndex];
            const auto& kneeLimit = limits[kneeIndex];
            const double hipAngle = hipAngleInRange(jointSigns[leg] * hip, hipLimit);
            const double kneeAngle = jointSigns[leg] * (beta - kneeZero);

            if (!within(hipAngle, hipLimit.lower, hipLimit.upper) ||
                !within(kneeAngle, kneeLimit.lower, kneeLimit.upper))
            {
                reason = legReason(leg, "joint angle outside limits");
                return std::nullopt;
            }

            angles[hipIndex] = std::clamp(hipAngle, hipLimit.lower, hipLimit.upper);
            angles[kneeIndex] = std::clamp(kneeAngle, kneeLimit.lower, kneeLimit.upper);
        }
        return angles;
    }

    const FootSectors& Kinematics::sectors() const
    {
        return footSectors;
    }

    std::array<double, 4> Kinematics::footLateralPositions()
    {
        // Half-width between the midpoints of the foot contact edges in the STL.
        constexpr double lateralOffset = 0.0445;
        return {lateralOffset, -lateralOffset, -lateralOffset, lateralOffset};
    }
}
