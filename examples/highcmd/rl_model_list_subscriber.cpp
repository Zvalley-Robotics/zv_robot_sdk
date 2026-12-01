#include <atomic>
#include <iostream>
#include <zv/idl/t4/RlModelList_.hpp>
#include <zv/robot/channel/channel_subscriber.hpp>
#include <zv/third_party/nlohmann_json/json.hpp>

#include "../dds_options.hpp"
#include "../example_runtime.hpp"

static constexpr const char * MODEL_LIST_TOPIC = "rt/robot/rl_manager/models";

int main(int argc, const char * const argv[])
{
    try {
        const auto options =
            example::ParseDdsArguments(argc, argv, {"topic", "timeout_ms", "transient_local", "watch"});
        if (options.help) {
            std::cout << "Usage: rlModelListSubscriber [--topic=<DDS topic>] [--timeout_ms=5000]\n"
                         " [--watch=1] [--transient_local=1] [--use_config] [--network_interface=<iface>]\n"
                      << "Default DDS topic: " << MODEL_LIST_TOPIC << '\n';
            return 0;
        }
        const std::string topic = options.values.count("topic")
                                      ? example::RequireOption(options, "topic") : MODEL_LIST_TOPIC;
        const int timeout_ms = options.values.count("timeout_ms")
                                   ? example::ParseInteger(options.values.at("timeout_ms"), 1, 60000)
                                   : 5000;
        const bool transient_local = options.values.count("transient_local") &&
                                     example::ParseInteger(options.values.at("transient_local"), 0, 1) == 1;
        const bool watch =
            options.values.count("watch") && example::ParseInteger(options.values.at("watch"), 0, 1) == 1;
        example::InstallStopHandler();
        example::InitDds(options.network_interface, options.use_config);

        using ModelList = robot_interfaces::msg::dds_::RlModelList_;
        using nlohmann::json;
        std::atomic<bool> received{false};
        zv::robot::ChannelSubscriber<ModelList> subscriber(topic);
        // 一帧即当前平台全部已注册模型的快照。
        subscriber.InitChannel(
            [&](const void * sample) {
                if (!watch && received.load()) {
                    return;
                }
                const auto & list = *static_cast<const ModelList *>(sample);
                auto models = json::array();
                for (const auto & model : list.models_()) {
                    models.push_back({
                        {"name",         model.name_()        },
                        {"alias",        model.alias_()       },
                        {"category",     model.category_()    },
                        {"backend",      model.backend_()     },
                        {"duration_sec", model.duration_sec_()},
                        {"has_duration", model.has_duration_()}
                    });
                }
                std::cout << json{{"runtime_platform", list.runtime_platform_()},
                                  {"default_model_name", list.default_model_name_()},
                                  {"all_models", models},
                                  {"source", topic}}
                                 .dump()
                          << std::endl;
                received.store(true);
            },
            1, true, transient_local);
        if (watch) {
            while (!example::StopRequested()) {
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
            }
            subscriber.CloseChannel();
            return 0;
        }
        const bool ready = example::WaitFor(std::chrono::milliseconds(timeout_ms), [&] { return received.load(); });
        subscriber.CloseChannel();
        if (!ready && !example::StopRequested()) {
            std::cerr << "Timed out waiting for the full RL model list\n";
            return 1;
        }
    } catch (const std::exception & error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
