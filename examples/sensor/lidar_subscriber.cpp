#include <chrono>
#include <iostream>
#include <zv/idl/t4/CustomMsg_.hpp>
#include <zv/robot/channel/channel_subscriber.hpp>
#include <zv/third_party/nlohmann_json/json.hpp>

#include "../dds_options.hpp"
#include "../example_runtime.hpp"

int main(int argc, const char * const argv[])
{
    try {
        const auto options = example::ParseDdsArguments(argc, argv, {"topic", "period_ms"});
        if (options.help) {
            std::cout << "用法：lidarSubscriber [--topic=rt/livox/lidar] [--period_ms=1000]"
                         " [--use_config] [--network_interface=<iface>]\n"
                         "以尽力而为 QoS 订阅 livox_ros_driver2/msg/CustomMsg。\n";
            return 0;
        }
        const auto topic_it = options.values.find("topic");
        const auto topic =
            topic_it == options.values.end() ? "rt/livox/lidar" : example::RequireOption(options, "topic");
        const auto period_it = options.values.find("period_ms");
        const auto period = std::chrono::milliseconds(
            period_it == options.values.end() ? 1000 : example::ParseInteger(period_it->second, 10, 60000));

        example::InstallStopHandler();
        example::InitDds(options.network_interface, options.use_config);
        using Cloud = livox_ros_driver2::msg::dds_::CustomMsg_;
        using Clock = std::chrono::steady_clock;
        zv::robot::ChannelSubscriber<Cloud> subscriber(topic);
        // Show a bounded summary for each reporting interval; points_ contains the full cloud.
        subscriber.InitChannel(
            [period, next_log = Clock::time_point::min()](const void * sample) mutable {
                const auto now = Clock::now();
                if (now < next_log) return;
                next_log = now + period;

                const auto & cloud = *static_cast<const Cloud *>(sample);
                const auto & header = cloud.header_();
                const auto & points = cloud.points_();
                using Json = nlohmann::json;
                Json result{
                    {"frame_id",      header.frame_id_()        },
                    {"stamp_sec",     header.stamp_().sec_()    },
                    {"stamp_nanosec", header.stamp_().nanosec_()},
                    {"timebase",      cloud.timebase_()         },
                    {"lidar_id",      cloud.lidar_id_()         },
                    {"point_num",     cloud.point_num_()        },
                    {"points_count",  points.size()             },
                    {"first_point",   nullptr                   }
                };
                if (!points.empty()) {
                    const auto & point = points.front();
                    result["first_point"] = {
                        {"x",            point.x_()           },
                        {"y",            point.y_()           },
                        {"z",            point.z_()           },
                        {"reflectivity", point.reflectivity_()},
                        {"tag",          point.tag_()         },
                        {"line",         point.line_()        },
                        {"offset_time",  point.offset_time_() }
                    };
                }
                std::cout << result.dump(-1, ' ', false, Json::error_handler_t::replace) << std::endl;
            },
            1, false);
        while (!example::StopRequested()) {
            example::SleepFor(std::chrono::milliseconds(100));
        }
        subscriber.CloseChannel();
    } catch (const std::exception & error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
