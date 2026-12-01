#include <iostream>
#include <zv/idl/t4/Ball_.hpp>
#include <zv/robot/channel/channel_subscriber.hpp>

#include "../dds_options.hpp"
#include "../example_runtime.hpp"

int main(int argc, const char * const argv[])
{
    try {
        const auto options = example::ParseDdsArguments(argc, argv, {"topic"});
        if (options.help || argc == 1) {
            std::cout << "Usage: ballSubscriber --topic=<DDS topic> [--use_config] [--network_interface=<iface>]\n";
            return 0;
        }
        const auto & topic = example::RequireOption(options, "topic");
        example::InstallStopHandler();
        example::InitDds(options.network_interface, options.use_config);

        using Ball = robot_interfaces::msg::dds_::Ball_;
        zv::robot::ChannelSubscriber<Ball> subscriber(topic);
        // 按发布端消息原样展示坐标、置信度和采集时间。
        subscriber.InitChannel(
            [](const void * sample) {
                const auto & ball = *static_cast<const Ball *>(sample);
                const auto & stamp = ball.header_().stamp_();
                std::cout << "stamp_sec=" << stamp.sec_() << " stamp_nanosec=" << stamp.nanosec_()
                          << " frame_id=" << ball.header_().frame_id_() << " x=" << ball.x_() << " y=" << ball.y_()
                          << " confidence=" << ball.confidence_() << std::endl;
            },
            1, false);
        while (!example::StopRequested()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        subscriber.CloseChannel();
    } catch (const std::exception & error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
