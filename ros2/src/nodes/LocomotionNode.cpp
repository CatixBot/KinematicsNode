#include "JointConfiguration.h"
#include "catix_kinematics/Locomotion.h"

#include <catix_messages/msg/foot_targets.hpp>
#include <catix_messages/srv/set_speed.hpp>
#include <rclcpp/create_timer.hpp>

namespace catix_kinematics
{
    class LocomotionNode : public rclcpp::Node
    {
    public:
        LocomotionNode()
            : Node("locomotion")
        {
            const auto joints = loadJointConfiguration(*this);
            const auto standingPose = loadStandingPose(*this);
            const double maxVelocity = declare_parameter("max_velocity", 0.0);
            locomotion = std::make_unique<Locomotion>(joints.limits, standingPose, maxVelocity);

            publisher = create_publisher<catix_messages::msg::FootTargets>("/kinematics/foot_targets", 1);
            linearService = create_service<SetSpeed>("/locomotion/set_linear_speed",
                [this](const SetSpeed::Request::SharedPtr request, SetSpeed::Response::SharedPtr response) {
                    setSpeed(MotionMode::Linear, request->speed, *response);
                });
            angularService = create_service<SetSpeed>("/locomotion/set_angular_speed",
                [this](const SetSpeed::Request::SharedPtr request, SetSpeed::Response::SharedPtr response) {
                    setSpeed(MotionMode::Angular, request->speed, *response);
                });
            timer = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(Locomotion::commandInterval),
                [this] { publishTargets(); });
        }

    private:
        using SetSpeed = catix_messages::srv::SetSpeed;

        void setSpeed(MotionMode mode, double speed, SetSpeed::Response& response)
        {
            response.success = locomotion->setSpeed({mode, speed}, response.message);
            if (response.success)
                response.message = "Motion command accepted";
        }

        void publishTargets()
        {
            const auto time = now();
            const auto minimumInterval = rclcpp::Duration::from_seconds(0.9 * Locomotion::commandInterval);
            if (lastPublication && time >= *lastPublication && time - *lastPublication < minimumInterval)
                return;

            // Advance one gait interval per ROS clock tick. A missed tick slows
            // the motion instead of skipping targets or requesting a faster move.
            const auto targets = locomotion->nextTargets();
            if (!targets)
                return;

            catix_messages::msg::FootTargets message;
            message.duration = rclcpp::Duration::from_seconds(Locomotion::commandInterval);
            for (std::size_t leg = 0; leg < targets->size(); ++leg)
            {
                message.legs[leg].leg_index = static_cast<uint8_t>(leg);
                message.legs[leg].radial_coordinate = static_cast<float>((*targets)[leg].radialCoordinate);
                message.legs[leg].angular_coordinate = static_cast<float>((*targets)[leg].angularCoordinate);
            }
            publisher->publish(message);
            lastPublication = time;
        }

        std::unique_ptr<Locomotion> locomotion;
        rclcpp::Publisher<catix_messages::msg::FootTargets>::SharedPtr publisher;
        rclcpp::Service<SetSpeed>::SharedPtr linearService;
        rclcpp::Service<SetSpeed>::SharedPtr angularService;
        rclcpp::TimerBase::SharedPtr timer;
        std::optional<rclcpp::Time> lastPublication;
    };
}

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    try
    {
        rclcpp::spin(std::make_shared<catix_kinematics::LocomotionNode>());
    }
    catch (const std::exception& error)
    {
        RCLCPP_FATAL(rclcpp::get_logger("locomotion"), "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
