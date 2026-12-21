#include "JointConfiguration.h"
#include "catix_kinematics/Locomotion.h"

#include <catix_messages/msg/foot_targets.hpp>
#include <catix_messages/srv/check_trajectory.hpp>
#include <catix_messages/srv/set_speed.hpp>
#include <rclcpp/create_timer.hpp>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>

#include <cmath>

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
            jointNames = joints.names;
            timingGroup = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
            timingClient = create_client<CheckTrajectory>("/servo_node/check_trajectory",
                rclcpp::ServicesQoS(), timingGroup);
            timingExecutor.add_callback_group(timingGroup, get_node_base_interface());
            rcl_interfaces::msg::ParameterDescriptor intervalDescriptor;
            intervalDescriptor.read_only = true;
            commandInterval = declare_parameter("command_interval", Locomotion::defaultCommandInterval, intervalDescriptor);
            locomotion = std::make_unique<Locomotion>(joints.limits, standingPose,
                [this](const std::vector<TimedJointPose>& path, std::string& reason) {
                    return checkTiming(path, reason);
                }, commandInterval);

            publisher = create_publisher<catix_messages::msg::FootTargets>("/kinematics/foot_targets", 1);
            linearService = create_service<SetSpeed>("/locomotion/set_linear_speed",
                [this](const SetSpeed::Request::SharedPtr request, SetSpeed::Response::SharedPtr response) {
                    setSpeed(MotionMode::Linear, request->speed, *response);
                });
            angularService = create_service<SetSpeed>("/locomotion/set_angular_speed",
                [this](const SetSpeed::Request::SharedPtr request, SetSpeed::Response::SharedPtr response) {
                    setSpeed(MotionMode::Angular, request->speed, *response);
                });
            timer = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(commandInterval),
                [this] { publishTargets(); });
        }

    private:
        using SetSpeed = catix_messages::srv::SetSpeed;
        using CheckTrajectory = catix_messages::srv::CheckTrajectory;

        std::optional<double> checkTiming(const std::vector<TimedJointPose>& path, std::string& reason)
        {
            if (!timingClient->service_is_ready())
            {
                reason = "ServoNode trajectory check is unavailable";
                return std::nullopt;
            }
            auto request = std::make_shared<CheckTrajectory::Request>();
            request->trajectory.joint_names = jointNames;
            rclcpp::Duration time(0, 0);
            for (const auto& sample : path)
            {
                time += rclcpp::Duration::from_seconds(sample.duration);
                trajectory_msgs::msg::JointTrajectoryPoint point;
                point.positions.assign(sample.angles.begin(), sample.angles.end());
                point.time_from_start = time;
                request->trajectory.points.push_back(std::move(point));
            }
            try
            {
                auto future = timingClient->async_send_request(request);
                if (timingExecutor.spin_until_future_complete(future, std::chrono::seconds(2)) !=
                    rclcpp::FutureReturnCode::SUCCESS)
                {
                    timingClient->remove_pending_request(future);
                    reason = "ServoNode trajectory check timed out";
                    return std::nullopt;
                }
                const auto response = future.get();
                if (!response->success)
                {
                    reason = response->message;
                    return std::nullopt;
                }
                if (!std::isfinite(response->minimum_time_scale) || response->minimum_time_scale <= 0.0)
                {
                    reason = "ServoNode returned an invalid trajectory time scale";
                    return std::nullopt;
                }
                reason.clear();
                return response->minimum_time_scale;
            }
            catch (const std::exception& error)
            {
                reason = std::string("ServoNode trajectory check failed: ") + error.what();
                return std::nullopt;
            }
        }

        void setSpeed(MotionMode mode, double speed, SetSpeed::Response& response)
        {
            response.success = locomotion->setSpeed({mode, speed}, response.message);
            if (response.success)
                response.message = "Motion command accepted";
        }

        void publishTargets()
        {
            const auto time = now();
            const auto minimumInterval = rclcpp::Duration::from_seconds(0.9 * commandInterval);
            if (lastPublication && time >= *lastPublication && time - *lastPublication < minimumInterval)
                return;

            // Advance one gait interval per ROS clock tick. A missed tick slows
            // the motion instead of skipping targets or requesting a faster move.
            const auto targets = locomotion->nextTargets();
            if (!targets)
                return;

            catix_messages::msg::FootTargets message;
            message.duration = rclcpp::Duration::from_seconds(commandInterval);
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
        double commandInterval;
        std::vector<std::string> jointNames;
        rclcpp::CallbackGroup::SharedPtr timingGroup;
        rclcpp::Client<CheckTrajectory>::SharedPtr timingClient;
        rclcpp::executors::SingleThreadedExecutor timingExecutor;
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
