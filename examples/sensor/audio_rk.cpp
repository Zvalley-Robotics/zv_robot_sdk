#include <chrono>
#include <iostream>
#include <stdexcept>
#include <string>
#include <zv/robot/audio_rk/audio_rk_client.hpp>
#include <zv/robot/channel/channel_subscriber.hpp>
#include <zv/robot/internal/idl/Response_.hpp>
#include <zv/third_party/nlohmann_json/json.hpp>

#include "../dds_options.hpp"
#include "../example_runtime.hpp"

namespace
{

constexpr char kAudioRkResponseTopic[] = "rt/rpc/audio_rk/response";

void PrintUsage()
{
    std::cout << "audioRk [--kind=1|2|3 --name=<value>] [--priority=0..255] [--interrupt=true|false]\n"
                 "        [--watch_only=true] [--json=true] [--duration=<seconds>] [--network_interface=<iface>] [--use_config]\n\n"
                 "kind: 1=tip key, 2=audio file, 3=text to speech.\n"
                 "Example: audioRk --kind=3 --name=你好\n"
                 "Watch status only: audioRk --watch_only=true --duration=60\n";
}

void PrintStatus(const void * message, bool json_output)
{
    const auto * event = static_cast<const zv_api::msg::dds_::Response_ *>(message);
    if (event->header_().identity_().api_id_() != 0) {
        return;
    }

    try {
        auto status = nlohmann::json::parse(event->data_());
        if (json_output) {
            status["event"] = "status";
            std::cout << status.dump() << std::endl;
            return;
        }
        std::cout << "status=" << status.value("status", 0)
                  << ", current_text=" << status.value("current_text", std::string{})
                  << ", queue_size=" << status.value("queue_size", 0) << std::endl;
    } catch (const nlohmann::json::exception & error) {
        std::cerr << "Invalid audio_rk status event: " << error.what() << std::endl;
    }
}

}  // namespace

int main(int argc, const char * const argv[])
{
    try {
        const auto options =
            example::ParseDdsArguments(
                argc, argv, {"kind", "name", "priority", "interrupt", "watch_only", "duration", "json"});
        if (options.help || argc == 1) {
            PrintUsage();
            return 0;
        }

        const auto value = [&](const std::string & key, const std::string & fallback) {
            const auto found = options.values.find(key);
            return found == options.values.end() ? fallback : found->second;
        };
        const auto watch_only_value = value("watch_only", "false");
        if (watch_only_value != "true" && watch_only_value != "false") {
            throw std::invalid_argument("--watch_only must be true or false");
        }
        const bool watch_only = watch_only_value == "true";
        const auto json_value = value("json", "false");
        if (json_value != "true" && json_value != "false") {
            throw std::invalid_argument("--json must be true or false");
        }
        const bool json_output = json_value == "true";
        const int duration_seconds = example::ParseInteger(value("duration", "10"), 1, 86400);

        example::InitDds(options.network_interface, options.use_config);
        example::InstallStopHandler();

        zv::robot::ChannelSubscriber<zv_api::msg::dds_::Response_> status_subscriber(kAudioRkResponseTopic);
        if (watch_only || !json_output) {
            status_subscriber.InitChannel(
                [json_output](const void * message) { PrintStatus(message, json_output); }, 10, true);
        }

        if (!watch_only) {
            const auto kind = static_cast<uint8_t>(example::ParseInteger(value("kind", "3"), 1, 3));
            const auto & name = example::RequireOption(options, "name");
            const auto priority = static_cast<uint8_t>(example::ParseInteger(value("priority", "100"), 0, 255));
            const auto interrupt_value = value("interrupt", "false");
            if (interrupt_value != "true" && interrupt_value != "false") {
                throw std::invalid_argument("--interrupt must be true or false");
            }

            example::SleepFor(std::chrono::milliseconds(500));
            zv::robot::AudioRkClient client;
            client.Init();
            zv::robot::AudioRkRequestResult result;
            const int32_t ret = client.PublishRequest(kind, name, priority, interrupt_value == "true", result);
            const bool accepted = ret == zv::robot::RPC_OK && result.success;
            if (json_output) {
                const nlohmann::json reply{
                    {"event", "request"}, {"rpc_code", ret}, {"success", result.success}, {"message", result.message}
                };
                std::cout << reply.dump() << std::endl;
                return accepted ? 0 : 1;
            }
            std::ostream & output = accepted ? std::cout : std::cerr;
            output << "audio_rk request: rpc_code=" << ret << ", success=" << std::boolalpha << result.success
                   << ", message=" << result.message << std::endl;
            if (!accepted) {
                status_subscriber.CloseChannel();
                return 1;
            }
        }

        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(duration_seconds);
        while (!example::StopRequested() && std::chrono::steady_clock::now() < deadline) {
            example::SleepFor(std::chrono::milliseconds(50));
        }
        status_subscriber.CloseChannel();
    } catch (const std::exception & error) {
        std::cerr << error.what() << std::endl;
        return 1;
    }
    return 0;
}
