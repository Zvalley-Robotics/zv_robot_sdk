#include <atomic>
#include <cstdint>
#include <iostream>
#include <limits>
#include <sstream>
#include <vector>
#include <zv/idl/t4/ToolCmd_.hpp>
#include <zv/idl/t4/ToolStates_.hpp>
#include <zv/robot/channel/channel_publisher.hpp>
#include <zv/robot/channel/channel_subscriber.hpp>
#include <zv/third_party/nlohmann_json/json.hpp>

#include "../dds_options.hpp"
#include "../example_runtime.hpp"

namespace
{
using namespace robot_interfaces::msg::dds_;
using namespace std::chrono_literals;

template <typename T>
std::vector<T> ParseTargets(const std::string & value, int minimum, int maximum)
{
    std::istringstream fields(value);
    std::vector<T> targets;
    std::string field;
    while (std::getline(fields, field, ',')) {
        targets.push_back(static_cast<T>(example::ParseInteger(field, minimum, maximum)));
    }
    if (targets.size() != 6 || value.back() == ',') {
        throw std::invalid_argument("Each target option requires six comma-separated integers");
    }
    return targets;
}
}  // namespace

int main(int argc, const char * const argv[])
{
    try {
        const auto options = example::ParseDdsArguments(
            argc, argv, {"command_topic", "state_topic", "hand", "positions", "forces", "durations"});
        if (options.help || argc == 1) {
            std::cout << "Usage: toolControl --command_topic=<DDS topic> --state_topic=<DDS topic> --hand=Left|Right\n"
                         " --positions=<6 integers 0..1000> --forces=<6 int16 values> "
                         "--durations=<6 uint16 values in ms>\n"
                         " Separate target values with commas. [--use_config] [--network_interface=<iface>]\n";
            return 0;
        }
        const auto & command_topic = example::RequireOption(options, "command_topic");
        const auto & state_topic = example::RequireOption(options, "state_topic");
        const auto & hand = example::RequireOption(options, "hand");
        if (command_topic == state_topic || (hand != "Left" && hand != "Right")) {
            throw std::invalid_argument("Use distinct command/state topics and --hand=Left or --hand=Right");
        }

        ToolControl_ target;
        target.name_(hand);
        target.tar_pos_(ParseTargets<uint16_t>(example::RequireOption(options, "positions"), 0, 1000));
        target.tar_force_(ParseTargets<int16_t>(example::RequireOption(options, "forces"),
                                                std::numeric_limits<int16_t>::min(),
                                                std::numeric_limits<int16_t>::max()));
        target.tar_duration_(ParseTargets<uint16_t>(example::RequireOption(options, "durations"), 0,
                                                    std::numeric_limits<uint16_t>::max()));
        example::InstallStopHandler();
        example::InitDds(options.network_interface, options.use_config);

        const auto started = std::chrono::system_clock::now().time_since_epoch();
        const auto trace_id =
            static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(started).count());
        std::atomic<bool> received{false};
        zv::robot::ChannelSubscriber<ToolStates_> subscriber(state_topic);
        // 只展示本次命令对应的所选侧反馈。
        subscriber.InitChannel(
            [&](const void * sample) {
                const auto & frame = *static_cast<const ToolStates_ *>(sample);
                if (frame.trace_id_() != trace_id || received.load()) {
                    return;
                }
                for (const auto & state : frame.states_()) {
                    if (state.name_() == hand) {
                        std::cout << nlohmann::json{{"trace_id", trace_id},
                                                   {"name", state.name_()},
                                                   {"enable_state", state.enable_state_()},
                                                   {"description", state.description_()},
                                                   {"current_force", state.current_force_()},
                                                   {"actpos", state.actpos_()}}
                                         .dump()
                                  << std::endl;
                        received.store(true);
                        break;
                    }
                }
            },
            5, false);
        zv::robot::ChannelPublisher<ToolCmd_> publisher(command_topic);
        publisher.InitChannel();
        const bool matched = example::WaitFor(
            5s, [&] { return publisher.GetMatchedSubscriberCount() > 0 && subscriber.GetMatchedPublisherCount() > 0; });
        if (example::StopRequested()) {
            return 0;
        }
        if (!matched) {
            std::cerr << "Timed out waiting for the tool DDS endpoints\n";
            return 1;
        }

        // 发现完成后只发送一帧，时间戳在发布时生成。
        ToolCmd_ command;
        command.trace_id_(trace_id);
        command.cmds_({target});
        const auto now = std::chrono::system_clock::now().time_since_epoch();
        const auto seconds = std::chrono::duration_cast<std::chrono::seconds>(now);
        command.header_().stamp_().sec_(static_cast<int32_t>(seconds.count()));
        command.header_().stamp_().nanosec_(
            static_cast<uint32_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(now - seconds).count()));
        publisher.Write(command);
        const bool ready = example::WaitFor(5s, [&] { return received.load(); });
        subscriber.CloseChannel();
        if (!ready && !example::StopRequested()) {
            std::cerr << "Timed out waiting for tool feedback, trace_id=" << trace_id << '\n';
            return 1;
        }
    } catch (const std::exception & error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
