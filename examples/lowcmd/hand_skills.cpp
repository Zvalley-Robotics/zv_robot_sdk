#include <algorithm>
#include <cmath>
#include <iostream>
#include <mutex>
#include <sstream>
#include <zv/idl/t4/ToolCmd_.hpp>
#include <zv/robot/channel/channel_subscriber.hpp>
#include <zv/robot/hand/hand_skill_client.hpp>
#include <zv/robot/hand/hand_skills.hpp>
#include <zv/third_party/nlohmann_json/json.hpp>

#include "../dds_options.hpp"
#include "../example_runtime.hpp"

namespace
{
using namespace zv::robot;
using Json = nlohmann::json;

std::string Option(const example::DdsArguments & args, const std::string & key, const std::string & fallback)
{
    auto it = args.values.find(key);
    return it == args.values.end() ? fallback : it->second;
}

template <typename T, size_t N, typename Parse>
std::array<T, N> ParseArray(const std::string & value, Parse parse)
{
    std::array<T, N> result;
    std::istringstream fields(value);
    std::string field;
    for (auto & element : result) {
        if (!std::getline(fields, field, ',')) throw std::invalid_argument("Too few comma-separated values");
        element = parse(field);
    }
    if (fields.peek() != std::char_traits<char>::eof() || value.back() == ',')
        throw std::invalid_argument("Too many comma-separated values");
    return result;
}

double ParseNumber(const std::string & text)
{
    size_t end = 0;
    double value = std::stod(text, &end);
    if (end != text.size() || !std::isfinite(value)) throw std::invalid_argument("Invalid number: " + text);
    return value;
}

// 只在 DDS 尚未发现对端时重试，成功发送后立即退出。
void WaitForDiscovery(int timeout_ms, const std::function<void()> & send)
{
    auto ready = [&] {
        try {
            send();
            return true;
        } catch (const std::runtime_error & error) {
            const std::string message = error.what();
            if (message.rfind("no matched subscriber: ", 0) != 0)
                throw;
            return false;
        }
    };
    if (!example::WaitFor(std::chrono::milliseconds(timeout_ms), ready) && !example::StopRequested())
        throw std::runtime_error("DDS discovery timed out");
}

Json HandStates(Revo2Client & client, const std::string & hand, int max_age_ms)
{
    Json states = Json::object();
    for (auto side : {HandSide::Left, HandSide::Right}) {
        const std::string name = side == HandSide::Left ? "Left" : "Right";
        if (!hand.empty() && hand != name) continue;
        try {
            states[name] = client.GetPositions(side, max_age_ms);
        } catch (const std::runtime_error &) {
            // 此侧尚无新鲜反馈，另一侧仍可读取。
        }
    }
    return states;
}

void StreamPositions(const std::function<Json()> & read, const char * timeout_error, int timeout, int count, int period)
{
    for (int i = 0; !example::StopRequested() && (count == 0 || i < count); i += count != 0) {
        Json positions;
        if (count == 0) {
            positions = read();
        } else if (!example::WaitFor(std::chrono::milliseconds(timeout), [&] {
                       positions = read();
                       return !positions.empty();
                   })) {
            if (example::StopRequested()) break;
            throw std::runtime_error(timeout_error);
        }
        std::cout << Json{{"hands", positions}}.dump() << std::endl;
        if (count == 0 || i + 1 < count) example::SleepFor(std::chrono::milliseconds(period));
    }
}

void MonitorCommands(const std::string & hand, int timeout, int count, int period)
{
    using ToolCommand = robot_interfaces::msg::dds_::ToolCmd_;
    std::mutex mutex;
    auto positions = Json::object();
    ChannelSubscriber<ToolCommand> subscriber("rt/robot/tool_control/tool_cmd");
    subscriber.InitChannel(
        [&](const void * sample) {
            const auto & command = *static_cast<const ToolCommand *>(sample);
            std::lock_guard<std::mutex> lock(mutex);
            for (const auto & target : command.cmds_()) {
                const auto & name = target.name_();
                const auto & values = target.tar_pos_();
                if ((name != "Left" && name != "Right") || (!hand.empty() && name != hand) || values.size() != 6 ||
                    std::any_of(values.begin(), values.end(), [](auto value) { return value > 1000; }))
                    continue;
                positions[name] = values;
            }
        },
        32, false);
    StreamPositions(
        [&] {
            std::lock_guard<std::mutex> lock(mutex);
            return positions;
        },
        "Hand command timed out", timeout, count, period);
    subscriber.CloseChannel();
}

int RunSkill(const example::DdsArguments & args, const std::string & command, const std::string & hand,
             HandSide side, int timeout_ms)
{
    HandSkillClient client;
    client.Init();
    const double timeout = timeout_ms / 1000.0;
    client.SetTimeout(static_cast<float>(timeout + 4));
    if (command == "ik") {
        HandPose target{ParseArray<double, 3>(example::RequireOption(args, "position"), ParseNumber),
                        ParseArray<double, 4>(example::RequireOption(args, "orientation"), ParseNumber)};
        const auto result = client.Solve(side, target, Option(args, "frame", "torso_link"), timeout);
        std::cout << Json{{"code", 0}, {"reachable", result.reachable}, {"reused_plan", result.reused_plan},
                          {"error_code", result.error_code}, {"message", result.message},
                          {"joint_names", result.joint_names}, {"positions", result.positions}}.dump() << std::endl;
        return 0;
    }

    std::string data;
    const auto arm = hand == "Left" ? "left" : hand == "Right" ? "right" : "auto";
    int32_t code;
    if (command == "grasp") {
        code = client.Grasp(arm, example::RequireOption(args, "object"), timeout, data,
                            example::ParseInteger(Option(args, "retract_pose", "1"), 1, 2));
    } else if (command == "place") {
        code = client.Place(arm, example::RequireOption(args, "place_location"), timeout, data,
                            example::ParseInteger(Option(args, "put_type", "1"), 1, 2));
    } else if (command == "seq") {
        const auto classes = Json::parse(Option(args, "target_classes", "[]")).get<std::vector<std::string>>();
        code = client.Sequence(classes, timeout, data, example::ParseInteger(Option(args, "sort_mode", "0"), 0, 3));
    } else if (command == "set_positions_rpc") {
        if (args.values.count("preset")) {
            code = client.SetPreset(arm, example::RequireOption(args, "preset"), data);
        } else {
            const auto positions = ParseArray<int, 6>(example::RequireOption(args, "positions"),
                [](const auto & field) { return example::ParseInteger(field, 0, 1000); });
            code = client.SetPositions(arm, positions, data);
        }
    } else {
        code = client.Detect(timeout, data);
    }
    auto result = Json::parse(data, nullptr, false);
    if (!result.is_object()) result = Json::object();
    result["code"] = code;
    if (code != 0 && !result.contains("error") && !result.contains("message")) {
        result["error"] = code == 11 ? "目标不可达" :
            code == -2 ? "技能执行失败" : "技能 RPC 失败";
    }
    std::cout << result.dump() << std::endl;
    return code == 0 ? 0 : 1;
}
}  // namespace

int main(int argc, const char * const argv[])
{
    try {
        const auto args = example::ParseDdsArguments(
            argc, argv,
            {"command", "hand", "positions", "preset", "position", "orientation", "frame", "object", "place_location",
             "target_frame", "source_frame", "retract_pose", "put_type", "target_classes", "sort_mode",
             "timeout_ms", "max_age_ms", "count", "period_ms"});
        if (args.help || argc == 1) {
            std::cout
                << "用法：handSkills --command=state|monitor_positions|set_positions|set_positions_rpc|grasp|place|seq|ik|detect|tf "
                   "[--use_config]\n"
                   "  state 查询实测位置 [--hand=Left|Right] [--count=1 （0 表示持续输出）] [--period_ms=200] [--max_age_ms=1000]\n"
                   "  monitor_positions 订阅指令目标 [--hand=Left|Right] [--count=1 （0 表示持续输出）] [--period_ms=200]\n"
                   "  set_positions 发送位置目标 --hand=Left|Right --positions=p1,p2,p3,p4,p5,p6   (0..1000)\n"
                   "  set_positions_rpc 通过 RPC 发送一次位置目标 --hand=Left|Right --positions=... 或 --preset=手型\n"
                   "  手型：file_open、five_close、three_open、three_close\n"
                   "  ik 求解手臂逆运动学 --hand=Left|Right --position=x,y,z --orientation=qx,qy,qz,qw [--frame=torso_link]\n"
                   "  detect 触发一次物品检测并返回结果\n"
                   "  grasp 抓取指定类别 --hand=Left|Right --object=orange [--retract_pose=1|2]\n"
                   "  place 放置 --place_location=box|blue_box|yellow_box|green_box|hand [--hand=Auto|Left|Right] [--put_type=1|2]\n"
                   "  seq 检测并排序 [--target_classes='[\"orange\",\"water\"]'] [--sort_mode=0|1|2|3]\n"
                   "  tf 查询坐标变换 --target_frame=torso_link --source_frame=camera_real_link [--max_age_ms=1000]\n"
                   "  超时：抓取 60000ms、放置 30000ms、检测和排序 5000ms，其他 3000ms，可用 --timeout_ms 覆盖\n"
                   "  DDS 参数：[--network_interface=<iface>] 或 [--use_config]\n";
            return 0;
        }
        const auto & command = example::RequireOption(args, "command");
        const auto preset_count = args.values.count("preset");
        if (preset_count && command != "set_positions_rpc")
            throw std::invalid_argument("--preset 仅适用于 set_positions_rpc");
        if (command == "set_positions_rpc" && preset_count == args.values.count("positions"))
            throw std::invalid_argument("--preset 和 --positions 必须且只能指定一个");
        const auto hand = Option(args, "hand", "");
        if (!hand.empty() && hand != "Left" && hand != "Right" && !(command == "place" && hand == "Auto"))
            throw std::invalid_argument("Use --hand=Left|Right (or Auto for place)");
        if ((command == "ik" || command == "set_positions" || command == "set_positions_rpc" ||
             command == "grasp") && hand.empty())
            throw std::invalid_argument("Missing --hand");
        const auto side = hand == "Left" ? HandSide::Left : HandSide::Right;
        const auto default_timeout = command == "grasp" ? "60000" :
            command == "place" ? "30000" : (command == "detect" || command == "seq") ? "5000" : "3000";
        const int timeout = example::ParseInteger(Option(args, "timeout_ms", default_timeout), 1, 900000);
        const int max_age = example::ParseInteger(Option(args, "max_age_ms", "1000"), 1, 60000);
        const int count = example::ParseInteger(Option(args, "count", "1"), 0, 1000000);
        const int period = example::ParseInteger(Option(args, "period_ms", "200"), 10, 60000);
        example::InstallStopHandler();
        example::InitDds(args.network_interface, args.use_config);

        if (command == "set_positions") {
            const auto positions =
                ParseArray<int, 6>(example::RequireOption(args, "positions"),
                                   [](const auto & field) { return example::ParseInteger(field, 0, 1000); });
            Revo2Client client;
            bool sent = false;
            WaitForDiscovery(timeout, [&] { sent = client.SetPositions(side, positions); });
            if (!example::StopRequested())
                std::cout << Json{{"sent", sent}}.dump() << std::endl;
        } else if (command == "state") {
            Revo2Client client;
            StreamPositions([&] { return HandStates(client, hand, max_age); }, "Hand feedback timed out", timeout,
                            count, period);
        } else if (command == "monitor_positions") {
            MonitorCommands(hand, timeout, count, period);
        } else if (command == "ik" || command == "detect" || command == "grasp" || command == "place" || command == "seq" ||
                   command == "set_positions_rpc") {
            return RunSkill(args, command, hand, side, timeout);
        } else if (command == "tf") {
            HandTransformClient client;
            const auto & target = example::RequireOption(args, "target_frame");
            const auto & source = example::RequireOption(args, "source_frame");
            HandPose transform;
            if (!example::WaitFor(std::chrono::milliseconds(timeout), [&] {
                    try {
                        transform = client.LookupTransform(target, source, max_age);
                        return true;
                    } catch (const std::runtime_error &) {
                        return false;
                    }
                })) {
                if (example::StopRequested()) return 0;
                throw std::runtime_error("TF lookup timed out");
            }
            std::cout << Json{{"target_frame", target}, {"source_frame", source},
                              {"position", transform.position}, {"orientation", transform.orientation}}.dump() << std::endl;
        } else {
            throw std::invalid_argument("Unknown --command: " + command);
        }
    } catch (const std::exception & error) {
        if (example::StopRequested()) return 0;
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
