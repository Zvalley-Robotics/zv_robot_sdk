#pragma once

#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <zv/idl/t4/RobotIntentAck_.hpp>
#include <zv/idl/t4/RobotIntentRequest_.hpp>
#include <zv/robot/channel/channel_publisher.hpp>
#include <zv/robot/channel/channel_subscriber.hpp>

namespace zv::robot
{

class ReliableIntentClient
{
public:
    using Request = robot_interfaces::msg::dds_::RobotIntentRequest_;
    using Ack = robot_interfaces::msg::dds_::RobotIntentAck_;

    // Initialize ChannelFactory first. Both names are native DDS topics from the gateway configuration.
    ReliableIntentClient(const std::string & request_topic, const std::string & ack_topic);

    // Sends the same request on each retry. Concurrent calls on this client run in order of lock acquisition.
    // Returns an empty optional on ACK timeout. An ACK describes gateway processing only.
    // Reuse a nonempty request ID only for retries of the same logical request.
    std::optional<Ack> Send(const Request & request, uint32_t timeout_ms = 1500, uint32_t retry_interval_ms = 200);

private:
    struct AckState;

    std::mutex send_mutex_;
    std::shared_ptr<AckState> ack_state_;
    ChannelPublisher<Request> request_publisher_;
    ChannelSubscriber<Ack> ack_subscriber_;
};

}  // namespace zv::robot
