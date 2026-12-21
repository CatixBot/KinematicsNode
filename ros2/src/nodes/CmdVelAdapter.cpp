#include <catix_messages/srv/set_speed.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/create_timer.hpp>
#include <rclcpp/rclcpp.hpp>

#include <cmath>
#include <optional>

namespace catix_kinematics
{
    class CmdVelAdapter : public rclcpp::Node
    {
    public:
        CmdVelAdapter() : Node("cmd_vel_adapter")
        {
            linearClient = create_client<SetSpeed>("/locomotion/set_linear_speed");
            angularClient = create_client<SetSpeed>("/locomotion/set_angular_speed");
            subscriber = create_subscription<geometry_msgs::msg::Twist>("/cmd_vel", 1,
                [this](const geometry_msgs::msg::Twist& message) { receive(message); });
            timer = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(0.05),
                [this] { dispatch(); });
        }

    private:
        using SetSpeed = catix_messages::srv::SetSpeed;
        using Client = rclcpp::Client<SetSpeed>;

        struct Command
        {
            bool angular = false;
            double speed = 0.0;

            bool operator==(const Command& other) const
            {
                return angular == other.angular && speed == other.speed;
            }
        };

        struct PendingRequest
        {
            Command command;
            int64_t requestId;
        };

        const Client::SharedPtr& client(const Command& command) const
        {
            return command.angular ? angularClient : linearClient;
        }

        void receive(const geometry_msgs::msg::Twist& message)
        {
            expireCommand();
            lastTwist = now();
            const auto& linear = message.linear;
            const auto& angular = message.angular;
            if (!std::isfinite(linear.x) || !std::isfinite(angular.z) ||
                linear.y != 0.0 || linear.z != 0.0 || angular.x != 0.0 || angular.y != 0.0 ||
                (linear.x != 0.0 && angular.z != 0.0))
            {
                RCLCPP_WARN(get_logger(), "Unsupported Twist: use only finite linear.x or angular.z, one at a time. Stopping.");
                desired = Command{};
            }
            else
            {
                desired = angular.z != 0.0 ? Command{true, angular.z} : Command{false, linear.x};
            }
            if (rejected && desired == rejected)
                desired = Command{};
            else
                rejected.reset();
            dispatch();
        }

        void requireStop()
        {
            desired = Command{};
            applied.reset();
            recoveryStop = true;
        }

        void expireCommand()
        {
            if (lastTwist)
            {
                const auto elapsed = now() - *lastTwist;
                if (elapsed.nanoseconds() < 0 || elapsed.seconds() >= 0.5)
                {
                    if (desired && desired->speed != 0.0)
                        desired = Command{};
                    rejected.reset();
                }
            }
        }

        void dispatch()
        {
            expireCommand();
            if (pending)
            {
                if (client(pending->command)->service_is_ready())
                    return;
                client(pending->command)->remove_pending_request(pending->requestId);
                pending.reset();
                RCLCPP_WARN(get_logger(), "Locomotion service disconnected; requesting stop on recovery.");
                requireStop();
            }
            else if (applied && applied->speed != 0.0 && !client(*applied)->service_is_ready())
            {
                RCLCPP_WARN(get_logger(), "Locomotion service disconnected; requesting stop on recovery.");
                requireStop();
            }

            if (!desired)
                return;
            const Command command = recoveryStop ? Command{} : *desired;
            if (applied && command == *applied && !recoveryStop)
                return;
            if (!client(command)->service_is_ready())
            {
                if (command.speed != 0.0)
                    RCLCPP_WARN(get_logger(), "Locomotion service unavailable; discarding motion command.");
                requireStop();
                return;
            }

            auto request = std::make_shared<SetSpeed::Request>();
            request->speed = command.speed;
            try
            {
                auto result = client(command)->async_send_request(request,
                    [this, command](Client::SharedFuture future) { receiveResponse(command, future); });
                pending = PendingRequest{command, result.request_id};
            }
            catch (const std::exception& error)
            {
                RCLCPP_WARN(get_logger(), "Speed request failed: %s", error.what());
                requireStop();
            }
        }

        void receiveResponse(const Command& command, Client::SharedFuture future)
        {
            pending.reset();
            const auto response = future.get();
            if (!response->success)
            {
                RCLCPP_WARN(get_logger(), "Locomotion rejected speed: %s", response->message.c_str());
                if (command.speed != 0.0)
                    rejected = command;
                requireStop();
                return;
            }
            applied = command;
            if (command.speed == 0.0)
                recoveryStop = false;
            dispatch();
        }

        Client::SharedPtr linearClient;
        Client::SharedPtr angularClient;
        rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr subscriber;
        rclcpp::TimerBase::SharedPtr timer;
        std::optional<rclcpp::Time> lastTwist;
        std::optional<Command> desired;
        std::optional<Command> applied;
        std::optional<Command> rejected;
        std::optional<PendingRequest> pending;
        bool recoveryStop = false;
    };
}

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<catix_kinematics::CmdVelAdapter>());
    rclcpp::shutdown();
    return 0;
}
