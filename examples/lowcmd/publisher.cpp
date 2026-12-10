#include <chrono>
#include <cmath>
#include <iostream>
#include <sstream>
#include <thread>
#include <vector>
#include <zv/idl/ros2/Float64MultiArray_.hpp>
#include <zv/idl/ros2/Twist_.hpp>
#include <zv/idl/t4/HeadControl_.hpp>
#include <zv/robot/channel/channel_publisher.hpp>

#include "../dds_options.hpp"
#include "../example_runtime.hpp"

namespace
{
std::vector<double> ParseUpperBodyPositions(const std::string & positions)
{
    constexpr std::size_t joint_count = 14;
    const auto error = "upper_body_target requires --positions with 14 comma-separated finite joint angles";
    if (positions.empty() || positions.back() == ',') throw std::invalid_argument(error);

    std::vector<double> angles;
    angles.reserve(joint_count);
    std::istringstream values(positions);
    for (std::string field; std::getline(values, field, ',');) {
        std::istringstream input(field);
        double angle = 0.0;
        if (!(input >> angle) || !std::isfinite(angle) || !(input >> std::ws).eof())
            throw std::invalid_argument(error);
        angles.push_back(angle);
    }
    if (angles.size() != joint_count) throw std::invalid_argument(error);
    return angles;
}
}  // namespace

int main(int argc, const char * const argv[])
{
    try {
        const auto options =
            example::ParseDdsArguments(argc, argv,
                                       {"topic", "yaw", "pitch", "is_relative", "linear_x", "linear_y", "linear_z",
                                        "angular_x", "angular_y", "angular_z", "count", "period_ms", "positions"});
        if (options.help || argc == 1) {
            std::cout << "HeadControl -> rt/robot/external/head_control; Twist -> rt/cmd_vel\n"
                         "Float64MultiArray -> rt/robot/t4_balance/upper_body_target\n"
                         "选项： [--use_config] [--network_interface=<iface>] \n"
                         "  [--topic=head|velocity|upper_body_target] [--count=1] [--period_ms=50]\n"
                         "  [--yaw=0] [--pitch=0] [--is_relative=0|1]\n"
                         "  [--linear_x=0] [--linear_y=0] [--linear_z=0]\n"
                         "  [--angular_x=0] [--angular_y=0] [--angular_z=0]\n"
                         "  --topic=upper_body_target --positions=<14 个逗号分隔的关节角，单位 rad>\n"
                         "  左臂 7 轴在前，右臂 7 轴在后。每臂依次为肩 pitch/roll/yaw、肘、腕 yaw/pitch/roll。仅发送一次。\n"
                         "count=0 持续发布，停止发送 Twist 时补发零速度。\n";
            return 0;
        }
        const auto value = [&](const std::string & key, const std::string & fallback) {
            const auto found = options.values.find(key);
            return found == options.values.end() ? fallback : found->second;
        };
        const auto topic = value("topic", "head");
        if (topic != "head" && topic != "velocity" && topic != "upper_body_target")
            throw std::invalid_argument("Unsupported topic: " + topic);
        const int count = example::ParseInteger(value("count", "1"), 0, 1000000);
        if (topic == "upper_body_target") {
            if (count != 1) throw std::invalid_argument("upper_body_target requires count=1");
            std_msgs::msg::dds_::Float64MultiArray_ target;
            target.data_(ParseUpperBodyPositions(value("positions", "")));

            example::InitDds(options.network_interface, options.use_config);
            example::InstallStopHandler();
            zv::robot::ChannelPublisher<std_msgs::msg::dds_::Float64MultiArray_> publisher(
                "rt/robot/t4_balance/upper_body_target");
            publisher.InitChannel();
            if (!example::WaitFor(std::chrono::seconds(2), [&] { return publisher.GetMatchedSubscriberCount() > 0; }))
                throw std::runtime_error("upper_body_target 发布取消或 2 秒内未匹配到订阅端");
            publisher.Write(target);
            std::cout << "Published " << publisher.GetChannelName() << " count=1" << std::endl;
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            publisher.CloseChannel();
            return 0;
        }
        if (options.values.count("positions"))
            throw std::invalid_argument("--positions is only supported with --topic=upper_body_target");
        const int period = example::ParseInteger(value("period_ms", "50"), 10, 60000);
        // 构造头部与底盘消息，直接设置各字段。
        robot_interfaces::msg::dds_::HeadControl_ head;
        geometry_msgs::msg::dds_::Twist_ velocity;
        head.yaw_(std::stof(value("yaw", "0")));
        head.pitch_(std::stof(value("pitch", "0")));
        head.is_relative_(example::ParseInteger(value("is_relative", "0"), 0, 1) != 0);
        if (topic == "head" && head.is_relative_() && count != 1)
            throw std::invalid_argument("relative head control requires count=1");
        velocity.linear_().x_(std::stod(value("linear_x", "0")));
        velocity.linear_().y_(std::stod(value("linear_y", "0")));
        velocity.linear_().z_(std::stod(value("linear_z", "0")));
        velocity.angular_().x_(std::stod(value("angular_x", "0")));
        velocity.angular_().y_(std::stod(value("angular_y", "0")));
        velocity.angular_().z_(std::stod(value("angular_z", "0")));
        example::InitDds(options.network_interface, options.use_config);
        example::InstallStopHandler();
        if (topic == "head") {
            zv::robot::ChannelPublisher<robot_interfaces::msg::dds_::HeadControl_> publisher(
                "rt/robot/external/head_control");
            publisher.InitChannel();
            example::SleepFor(std::chrono::milliseconds(500));
            for (int sent = 0; !example::StopRequested() && (count == 0 || sent < count); ++sent) {
                publisher.Write(head);
                std::cout << "Published rt/robot/external/head_control count=" << sent + 1 << std::endl;
                if (count == 0 || sent + 1 < count) example::SleepFor(std::chrono::milliseconds(period));
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            publisher.CloseChannel();
        } else {
            zv::robot::ChannelPublisher<geometry_msgs::msg::dds_::Twist_> publisher("rt/cmd_vel");
            publisher.InitChannel();
            example::SleepFor(std::chrono::milliseconds(500));
            for (int sent = 0; !example::StopRequested() && (count == 0 || sent < count); ++sent) {
                publisher.Write(velocity);
                std::cout << "Published rt/cmd_vel count=" << sent + 1 << std::endl;
                if (count == 0 || sent + 1 < count) example::SleepFor(std::chrono::milliseconds(period));
            }
            if (count == 0 || example::StopRequested()) {
                publisher.Write(geometry_msgs::msg::dds_::Twist_{});
                std::cout << "Stopped; sent zero velocity on rt/cmd_vel" << std::endl;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            publisher.CloseChannel();
        }
    } catch (const std::exception & error) {
        std::cerr << error.what() << std::endl;
        return 1;
    }
    return 0;
}
