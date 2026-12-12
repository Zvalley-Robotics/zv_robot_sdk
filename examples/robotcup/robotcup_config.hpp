#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iterator>
#include <limits>
#include <map>
#include <optional>
#include <regex>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>
#include <zv/third_party/nlohmann_json/json.hpp>

namespace robotcup
{
using Json = nlohmann::json;
using Keyword = std::optional<std::string>;
inline constexpr std::array TaskFields{"action", "object", "location"};
inline constexpr size_t MaxMessageSize = 65536;
inline constexpr size_t MaxTasks = 32;

inline std::string Text(const Json & json, const std::string & field)
{
    if (!json.is_string()) throw std::runtime_error(field + " 必须为非空字符串");
    const auto & value = json.get_ref<const std::string &>();
    const auto start = value.find_first_not_of(" \t\r\n\f\v");
    if (start == std::string::npos) throw std::runtime_error(field + " 必须为非空字符串");
    return value.substr(start, value.find_last_not_of(" \t\r\n\f\v") - start + 1);
}

inline std::string Normalize(const Json & json, const std::string & field)
{
    auto value = Text(json, field);
    for (auto & c : value) {
        if (c >= 'A' && c <= 'Z') c = static_cast<char>(c - 'A' + 'a');
    }
    return value;
}

inline std::string DdsTopic(const Json & value)
{
    static const std::regex pattern("(rt)?(/[A-Za-z0-9_]+)+");
    const auto topic = Text(value, "topic");
    if (!std::regex_match(topic, pattern)) throw std::runtime_error("无效话题：" + topic);
    return topic.front() == '/' ? "rt" + topic : topic;
}

inline std::string Arm(const Json & value)
{
    const auto arm = Text(value, "arm");
    if (arm != "left" && arm != "right") throw std::runtime_error("arm 必须为 left 或 right");
    return arm;
}


inline double Number(const Json & value, const std::string & field, double limit)
{
    if (value.is_number()) {
        const auto number = value.get<double>();
        if (std::isfinite(number) && std::abs(number) <= limit) return number;
    }
    throw std::runtime_error(field + " 数值超出范围");
}

inline double Timeout(const Json & root, const char * field, double fallback, double limit)
{
    const auto seconds = Number(root.value(field, Json(fallback)), field, limit);
    if (seconds <= 0) throw std::runtime_error(std::string(field) + " 必须大于 0");
    return seconds;
}

struct Waypoint
{
    std::string scene, navigation_model;
    double x, y, yaw;
};

struct Velocity
{
    double seconds = 0, vx = 0, vy = 0, vyaw = 0;
};

inline Velocity ReadVelocity(const Json & spec, const std::string & field)
{
    const auto seconds = Number(spec.at("seconds"), field + ".seconds", 60);
    if (seconds <= 0) throw std::runtime_error(field + ".seconds 必须大于 0");
    return {seconds, Number(spec.value("vx", Json(0)), field + ".vx", 0.6),
        Number(spec.value("vy", Json(0)), field + ".vy", 0.6),
        Number(spec.value("vyaw", Json(0)), field + ".vyaw", 1.0)};
}

inline bool IsPlaceLocation(const std::string & location)
{
    return location == "box" || location == "blue_box" || location == "yellow_box" ||
           location == "green_box" || location == "hand";
}

struct Step
{
    std::string kind, target, return_model;
    std::string grasp_model, arm;
    double wait_seconds = 0;
    Velocity velocity;
    std::vector<Velocity> retry_moves;
    double retry_settle_seconds = 0;
    bool grasp_identified = false;
    std::string place_location;
};

struct Rule
{
    std::map<std::string, std::set<Keyword>> match;
    std::vector<Step> steps;
};

struct SortSkill
{
    std::string placement, arm;
};

enum class TableSortStrategy
{
    ByBox,
    RecommendedArmFirst
};

struct TableSort
{
    std::map<std::string, SortSkill> skills;
    TableSortStrategy strategy = TableSortStrategy::ByBox;
};

struct Config
{
    std::string instruction, navigation_result, completion_voice;
    std::string intent_reliable, intent_ack;
    std::string cmd_vel_topic;
    uint8_t grasp_retract_pose = 1;
    uint8_t sort_mode = 0;
    bool allow_grasp_failure = false;
    bool receive_instruction, execute;
    std::map<std::string, std::string> result_voice;
    std::map<std::string, std::string> object_labels, object_aliases, box_arms;
    double rpc_timeout, navigation_timeout, action_timeout, detection_timeout;
    double grasp_timeout, place_timeout;
    std::map<std::string, Waypoint> waypoints;
    std::map<std::string, Json> placements;
    std::map<std::string, SortSkill> sort_skills;
    std::map<std::string, Step> sort_models;
    std::optional<TableSort> table_sort;
    std::vector<Rule> rules;
    std::vector<Step> startup_steps;
    bool needs_navigation = false;
    bool needs_finish_loop = false;
    bool needs_cmd_vel = false;
};

inline std::string ObjectClass(const Config & config, const std::string & value)
{
    const auto alias = config.object_aliases.find(value);
    return alias == config.object_aliases.end() ? value : alias->second;
}

inline const std::string & PlacementArm(const Config & config, const std::string & location,
                                        const std::string & fallback)
{
    if (location == "box" || location == "hand") return fallback;
    const auto arm = config.box_arms.find(location);
    if (arm == config.box_arms.end()) throw std::runtime_error("box_arms 未配置箱位：" + location);
    return arm->second;
}

struct Plan
{
    Json event_id;
    std::vector<Step> steps;
};

inline void ValidateOrder(const std::vector<Step> & steps, bool has_inventory)
{
    for (const auto & step : steps) {
        if (step.kind == "identify") has_inventory = true;
        if (step.kind == "sort" || step.grasp_identified) {
            if (!has_inventory) throw std::runtime_error("没有待拣清单，请先执行 identify");
            has_inventory = false;
        }
    }
}

inline std::optional<Plan> Resolve(const Json & payload, const Config & config)
{
    if (!payload.is_object()) throw std::runtime_error("任务指令必须为 JSON 对象");
    const bool envelope = payload.contains("event_type");
    if (envelope && payload.at("event_type") != "task_command") return std::nullopt;
    Plan plan;
    if (envelope || payload.contains("event_id")) {
        plan.event_id = Text(payload.at("event_id"), "event_id");
        if (plan.event_id.get_ref<const std::string &>().size() > 128)
            throw std::runtime_error("event_id 超过 128 字节");
    }
    const auto & tasks = (envelope ? payload.at("instruct") : payload).at("tasks");
    if (!tasks.is_array() || tasks.empty() || tasks.size() > MaxTasks)
        throw std::runtime_error("tasks 必须包含 1 至 32 个任务");
    for (const auto & task : tasks) {
        if (!task.is_object()) throw std::runtime_error("任务必须为 JSON 对象");
        std::map<std::string, Keyword> fields;
        for (const auto * field : TaskFields) {
            const auto value = task.value(field, Json(nullptr));
            fields[field] = value.is_null() && std::string_view(field) != "action" ?
                Keyword{} : Keyword{Normalize(value, field)};
        }
        if (auto & object = fields.at("object"); object) object = ObjectClass(config, *object);
        const Rule * best = nullptr;
        for (const auto & rule : config.rules) {
            const auto matches = std::all_of(rule.match.begin(), rule.match.end(),
                [&](const auto & filter) { return filter.second.count(fields.at(filter.first)) != 0; });
            if (matches && (!best || rule.match.size() > best->match.size())) best = &rule;
        }
        if (!best) throw std::runtime_error("任务无匹配规则：" + task.dump());
        const auto first_step = plan.steps.size();
        for (auto step : best->steps) {
            if (step.kind == "grasp" && step.target == "match") {
                const auto & object = fields.at("object");
                if (!object) throw std::runtime_error("抓取步骤需要指令提供 object：" + task.dump());
                step.target = *object;
            }
            if (step.kind == "place" || step.kind == "sort" || step.kind == "organize_table") {
                if (task.contains("place_location")) {
                    step.place_location = Normalize(task.at("place_location"), "place_location");
                    if (!IsPlaceLocation(step.place_location))
                        throw std::runtime_error("无效的 place_location：" + step.place_location);
                } else if (const auto & location = fields.at("location"); location && IsPlaceLocation(*location)) {
                    step.place_location = *location;
                }
            }
            if ((step.kind == "sort" || step.kind == "organize_table") && !step.place_location.empty()) {
                if (step.kind == "organize_table" && step.place_location == "hand")
                    throw std::runtime_error("茶几整理需要放置箱位");
                PlacementArm(config, step.place_location, step.arm);
            }
            if (step.kind == "place") {
                const auto location = step.place_location.empty() ?
                    config.placements.at(step.target).at("place_location").get<std::string>() : step.place_location;
                const auto arm = PlacementArm(config, location, step.arm);
                auto grasp = std::find_if(plan.steps.rbegin(), std::make_reverse_iterator(plan.steps.begin() + first_step),
                    [&](const auto & previous) { return previous.kind == "grasp" && previous.arm == step.arm; });
                if (grasp != std::make_reverse_iterator(plan.steps.begin() + first_step)) grasp->arm = arm;
                step.arm = arm;
            }
            plan.steps.push_back(std::move(step));
        }
    }
    return plan;
}

inline std::string SiteValue(const Json & json, const std::string & field, bool execute)
{
    const auto value = Text(json, field);
    if (execute && value.rfind("REPLACE_WITH_", 0) == 0)
        throw std::runtime_error(field + " 必须填写现场值后才能执行");
    return value;
}

inline Step ModelStep(const Json & spec, bool execute, bool require_return)
{
    const auto model = SiteValue(spec.at("model"), "model", execute);
    const auto return_model = require_return || spec.contains("return_model") ?
        SiteValue(spec.at("return_model"), "return_model", execute) : std::string{};
    if (model == return_model) throw std::runtime_error("model 与 return_model 必须不同");
    return {"model", model, return_model};
}

inline std::string Placement(const Config & config, const Json & value)
{
    const auto name = Text(value, "placement");
    if (!config.placements.count(name)) throw std::runtime_error("未知放置点：" + name);
    return name;
}

inline TableSort ReadTableSort(const Config & config, const Json & spec)
{
    TableSort table;
    const auto strategy = Normalize(spec.value("strategy", Json("by_box")), "table_sort.strategy");
    if (strategy == "recommended_arm_first") table.strategy = TableSortStrategy::RecommendedArmFirst;
    else if (strategy != "by_box") throw std::runtime_error("无效的 table_sort.strategy：" + strategy);
    const auto & bins = spec.at("bins");
    if (!bins.is_object() || bins.size() != 2 || !bins.contains("left") || !bins.contains("right"))
        throw std::runtime_error("table_sort.bins 必须包含 left 和 right");
    for (const auto & [arm, bin] : bins.items()) {
        const auto location = bin.is_array() ? std::string("box") :
            Normalize(bin.value("place_location", Json("box")), "place_location");
        if (!IsPlaceLocation(location) || location == "hand" || PlacementArm(config, location, arm) != arm)
            throw std::runtime_error("茶几箱位与手臂配置不一致：" + location + "/" + arm);
        const auto & objects = bin.is_array() ? bin : bin.at("objects");
        if (!objects.is_array()) throw std::runtime_error(arm + " 的物品类别必须是数组");
        for (const auto & object : objects) {
            if (!table.skills.emplace(ObjectClass(config, Normalize(object, "类别")), SortSkill{location, arm}).second)
                throw std::runtime_error("物品类别重复配置：" + object.dump());
        }
    }
    return table;
}

inline Json PlacePayload(const Json & spec, const std::string & name)
{
    if (!spec.is_object()) throw std::runtime_error(name + " 必须为对象");
    for (const auto & entry : spec.items()) {
        if (entry.key() != "place_location" && entry.key() != "put_type")
            throw std::runtime_error(name + " 的放置字段无效：" + entry.key());
    }
    const auto location = Normalize(spec.value("place_location", Json("box")), name + ".place_location");
    const auto type = spec.value("put_type", Json(1));
    if (!IsPlaceLocation(location) || !type.is_number_integer() || (type != 1 && type != 2))
        throw std::runtime_error(name + " 的放置位置或释放方式无效");
    return {{"place_location", location}, {"put_type", type}};
}

inline std::map<std::string, std::string> LoadResultVoice(const Json & spec)
{
    static const std::map<std::string, std::string> defaults{
        {"detect_success", "识别到{objects}"},
        {"detect_empty", "未识别到物品"},
        {"detect_failed", "物品检测失败"},
        {"grasp_success", "抓取成功：{object}"},
        {"grasp_failed", "抓取失败：{object}"},
        {"grasp_skipped", "抓取未执行，请只识别一件物品"},
    };
    if (spec.is_boolean()) return spec.get<bool>() ? defaults : std::map<std::string, std::string>{};
    if (!spec.is_object()) throw std::runtime_error("result_voice 必须为布尔值或对象");
    const auto enabled = [&spec](const char * key) {
        const auto value = spec.value(key, Json(true));
        if (!value.is_boolean())
            throw std::runtime_error(std::string("result_voice.") + key + " 必须为布尔值");
        return value.get<bool>();
    };
    const bool detect_enabled = enabled("detect_enabled");
    const bool grasp_enabled = enabled("grasp_enabled");
    std::map<std::string, std::string> messages;
    for (const auto & [key, value] : spec.items()) {
        if (key == "detect_enabled" || key == "grasp_enabled") continue;
        const auto field = "result_voice." + key;
        if (!defaults.count(key)) throw std::runtime_error("未知播报项：" + field);
        if (value.is_null()) continue;
        auto message = Text(value, field);
        if (key.rfind("detect_", 0) == 0 ? detect_enabled : grasp_enabled)
            messages.emplace(key, std::move(message));
    }
    return messages;
}

inline Config LoadConfig(const std::string & path)
{
    std::ifstream input(path);
    if (!input) throw std::runtime_error("无法读取任务配置：" + path);
    const auto root = Json::parse(input);
    Config config{};
    config.receive_instruction = root.value("receive_instruction", true);
    config.execute = root.value("execute", false);
    const auto default_arm = Text(root.value("arm", Json("right")), "arm");
    if (default_arm != "both") Arm(default_arm);
    if (root.contains("completion_voice") && !root.at("completion_voice").is_null())
        config.completion_voice = Text(root.at("completion_voice"), "completion_voice");
    config.result_voice = LoadResultVoice(root.value("result_voice", Json(false)));
    config.rpc_timeout = Timeout(root, "rpc_timeout_s", 3, 30);
    config.navigation_timeout = Timeout(root, "navigation_timeout_s", 120, 3600);
    config.action_timeout = Timeout(root, "action_timeout_s", 30, 600);
    config.detection_timeout = Timeout(root, "detection_timeout_s", 10, 60);
    config.grasp_timeout = Timeout(root, "grasp_timeout_s", 60, 900);
    config.place_timeout = Timeout(root, "place_timeout_s", 30, 900);
    const auto retract = root.value("grasp_retract_pose", Json(1));
    if (!retract.is_number_integer() || (retract != 1 && retract != 2))
        throw std::invalid_argument("grasp_retract_pose 须为 1 或 2");
    config.grasp_retract_pose = retract.get<uint8_t>();
    config.allow_grasp_failure = root.value("allow_grasp_failure", false);
    const auto sort_mode = root.value("sort_mode", Json(0));
    if (!sort_mode.is_number_integer() || sort_mode < 0 || sort_mode > 3)
        throw std::runtime_error("sort_mode 须为 0 至 3");
    config.sort_mode = sort_mode.get<uint8_t>();
    const auto labels = root.value("object_labels", Json::object());
    if (!labels.is_object()) throw std::runtime_error("object_labels 必须为对象");
    for (const auto & [key, value] : labels.items()) {
        const auto object_class = Normalize(key, "英文类别");
        const auto label = Text(value, "物品名称");
        const auto alias = Normalize(label, "物品名称");
        if (object_class != key || !config.object_labels.emplace(key, label).second ||
            !config.object_aliases.emplace(alias, key).second)
            throw std::runtime_error("物品类别或名称无效或重复：" + key);
    }
    for (const auto & [alias, object_class] : config.object_aliases) {
        if (alias != object_class && config.object_labels.count(alias))
            throw std::runtime_error("物品名称与英文类别冲突：" + alias);
    }
    const auto box_arms = root.value("box_arms", Json::object());
    if (!box_arms.is_object()) throw std::runtime_error("box_arms 必须为对象");
    for (const auto & [box, arm] : box_arms.items()) {
        if (box != "blue_box" && box != "yellow_box" && box != "green_box")
            throw std::runtime_error("box_arms 中的箱位无效：" + box);
        config.box_arms.emplace(box, Arm(arm));
    }

    const auto topics = root.value("topics", Json::object());
    if (!topics.is_object()) throw std::runtime_error("topics 必须为对象");
    if (config.receive_instruction || topics.contains("instruction"))
        config.instruction = DdsTopic(topics.at("instruction"));
    config.navigation_result = DdsTopic(topics.value("navigation_result", Json("/rpc/slam/response")));
    if (config.instruction == config.navigation_result)
        throw std::runtime_error("指令和导航结果话题须互不相同");
    config.intent_reliable = DdsTopic(topics.value("intent_reliable", Json("/robot/input/intent_reliable")));
    config.intent_ack = DdsTopic(topics.value("intent_ack", Json("/robot/input/intent_ack")));
    if (config.intent_reliable == config.intent_ack)
        throw std::runtime_error("可靠意图的请求与 ACK 话题须互不相同");
    config.cmd_vel_topic = DdsTopic(topics.value("cmd_vel", Json("/cmd_vel")));

    const auto points = root.value("waypoints", Json::object());
    if (!points.is_object()) throw std::runtime_error("waypoints 必须为对象");
    for (const auto & [name, spec] : points.items()) {
        config.waypoints.emplace(name, Waypoint{
            SiteValue(spec.at("scene_id"), name + ".scene_id", config.execute),
            SiteValue(spec.at("navigation_model"), name + ".navigation_model", config.execute),
            Number(spec.at("x"), name + ".x", 1e6), Number(spec.at("y"), name + ".y", 1e6),
            Number(spec.at("yaw"), name + ".yaw", 3.14159265358979323846)});
    }

    const auto placements = root.value("placements", Json::object());
    if (!placements.is_object()) throw std::runtime_error("placements 必须为对象");
    for (const auto & [name, spec] : placements.items()) {
        config.placements.emplace(name, PlacePayload(spec, name));
    }
    if (root.contains("table_sort")) config.table_sort = ReadTableSort(config, root.at("table_sort"));

    bool needs_sort = false;
    const auto & rules = root.at("rules");
    if (!rules.is_array() || rules.empty()) throw std::runtime_error("至少需要一条匹配规则");
    for (const auto & entry : rules) {
        Rule rule;
        const auto & filters = entry.at("match");
        if (!filters.is_object() || !filters.contains("action"))
            throw std::runtime_error("match 必须包含 action");
        for (const auto & [field, value] : filters.items()) {
            if (std::find(TaskFields.begin(), TaskFields.end(), std::string_view(field)) == TaskFields.end())
                throw std::runtime_error("未知匹配字段：" + field);
            const auto aliases = value.is_array() ? value : Json::array({value});
            if (aliases.empty()) throw std::runtime_error("关键词不能为空：" + field);
            for (const auto & alias : aliases)
                rule.match[field].insert(alias.is_null() && field != "action" ?
                    Keyword{} : Keyword{field == "object" ? ObjectClass(config, Normalize(alias, field)) :
                        Normalize(alias, field)});
        }
        for (const auto & other : config.rules) {
            if (other.match.size() != rule.match.size()) continue;
            const auto overlaps = std::all_of(rule.match.begin(), rule.match.end(), [&](const auto & field) {
                const auto same = other.match.find(field.first);
                return same == other.match.end() || std::any_of(field.second.begin(), field.second.end(),
                    [&](const auto & alias) { return same->second.count(alias) != 0; });
            });
            if (overlaps) throw std::runtime_error("匹配规则有歧义：" + filters.dump());
        }
        const auto & steps = entry.at("steps");
        if (!steps.is_array() || steps.empty()) throw std::runtime_error("匹配规则至少需要一个步骤");
        for (const auto & spec : steps) {
            const auto kind = Text(spec.at("type"), "type");
            if (kind == "navigate" && spec.size() == 2) {
                const auto name = Text(spec.at("waypoint"), "waypoint");
                if (!config.waypoints.count(name)) throw std::runtime_error("未知点位：" + name);
                rule.steps.push_back({kind, name, {}});
                config.needs_navigation = true;
            } else if (kind == "wait" && spec.size() == 2 && spec.contains("seconds")) {
                const auto seconds = Number(spec.at("seconds"), "wait.seconds", 3600);
                if (seconds < 0) throw std::runtime_error("wait.seconds 不能小于 0");
                rule.steps.push_back({kind, {}, {}, {}, {}, seconds});
            } else if (kind == "cmd_vel") {
                for (const auto & field : spec.items()) {
                    if (field.key() != "type" && field.key() != "seconds" && field.key() != "vx" &&
                        field.key() != "vy" && field.key() != "vyaw")
                        throw std::runtime_error("未知 cmd_vel 字段：" + field.key());
                }
                Step step{kind};
                step.velocity = ReadVelocity(spec, "cmd_vel");
                rule.steps.push_back(step);
                config.needs_cmd_vel = true;
            } else if (kind == "identify" && spec.size() == 2 && spec.contains("retry_on_empty")) {
                const auto & retry = spec.at("retry_on_empty");
                if (!retry.is_object() || !retry.contains("moves") ||
                    retry.size() != 1u + retry.contains("settle_seconds"))
                    throw std::runtime_error("identify.retry_on_empty 需要 moves 和可选 settle_seconds");
                const auto & moves = retry.at("moves");
                if (!moves.is_array() || moves.empty())
                    throw std::runtime_error("identify.retry_on_empty.moves 必须为非空数组");
                Step step{kind};
                step.retry_settle_seconds = Number(retry.value("settle_seconds", Json(0.5)),
                    "identify.retry_on_empty.settle_seconds", 3600);
                if (step.retry_settle_seconds < 0)
                    throw std::runtime_error("identify.retry_on_empty.settle_seconds 不能小于 0");
                for (const auto & move : moves) {
                    if (!move.is_object() || move.size() != 2 || !move.contains("vy") || !move.contains("seconds"))
                        throw std::runtime_error("identify 重试横移需要 vy 和 seconds");
                    step.retry_moves.push_back(ReadVelocity(move, "identify.retry_on_empty.moves"));
                }
                rule.steps.push_back(std::move(step));
                config.needs_cmd_vel = true;
            } else if (kind == "nav_mode" && spec.size() == 2 && spec.contains("mode")) {
                const auto mode = Text(spec.at("mode"), "nav_mode.mode");
                if (mode != "manual" && mode != "auto" && mode != "follow")
                    throw std::runtime_error("nav_mode.mode 必须为 manual、auto 或 follow");
                rule.steps.push_back({kind, mode, {}});
            } else if (kind == "finish_loop" && spec.size() == 1) {
                rule.steps.push_back({kind, {}, {}});
                config.needs_finish_loop = true;
            } else if (kind == "model" && spec.size() == (spec.contains("return_model") ? 3 : 2)) {
                rule.steps.push_back(ModelStep(spec, config.execute, false));
            } else if (kind == "grasp" && spec.size() == 2u + spec.contains("model") + spec.contains("arm")) {
                const auto arm = Arm(spec.value("arm", Json(default_arm)));
                const auto object = ObjectClass(config, SiteValue(spec.at("object"), "object", config.execute));
                const auto model = spec.contains("model") ? SiteValue(spec.at("model"), "grasp.model", config.execute) :
                    std::string{};
                Step step{kind, object, {}, model, arm};
                step.grasp_identified = object == "identified";
                rule.steps.push_back(std::move(step));
            } else if (kind == "place" && spec.size() == 2u + spec.contains("arm")) {
                const auto arm = Arm(spec.value("arm", Json(default_arm)));
                rule.steps.push_back({kind, Placement(config, spec.at("placement")), {}, {}, arm});
            } else if (kind == "organize_table" && spec.size() == 1) {
                if (!config.table_sort) throw std::runtime_error("organize_table 需要 table_sort 配置");
                rule.steps.push_back({kind, {}, {}});
            } else if ((kind == "detect" || kind == "identify" || kind == "sort") && spec.size() == 1) {
                rule.steps.push_back({kind, {}, {}});
                if (kind == "sort") needs_sort = true;
            } else {
                throw std::runtime_error("无效步骤：" + spec.dump());
            }
        }
        config.rules.push_back(std::move(rule));
    }

    const auto sort_models = root.value("sort_models", Json::object());
    if (!sort_models.is_object()) throw std::runtime_error("sort_models 必须为对象");
    for (const auto & [name, spec] : sort_models.items()) {
        if (!config.sort_models.emplace(Normalize(name, "类别"), ModelStep(spec, config.execute, true)).second)
            throw std::runtime_error("检测类别重复：" + name);
    }
    const auto sort_skills = root.value("sort_skills", Json::object());
    if (!sort_skills.is_object()) throw std::runtime_error("sort_skills 必须为对象");
    for (const auto & [name, spec] : sort_skills.items()) {
        // 旧配置可保留 object，抓取对象由视觉检测结果的 name 决定。
        if (!spec.is_object() || !spec.contains("placement") ||
            spec.size() != 1u + spec.contains("arm") + spec.contains("object"))
            throw std::runtime_error("需要 placement 和可选 arm：" + name);
        const SortSkill skill{Placement(config, spec.at("placement")), Arm(spec.value("arm", Json(default_arm)))};
        if (!config.sort_skills.emplace(ObjectClass(config, Normalize(name, "类别")), skill).second)
            throw std::runtime_error("检测类别重复：" + name);
    }
    if (!config.sort_skills.empty() && !config.sort_models.empty())
        throw std::runtime_error("sort_skills 和 sort_models 不能同时配置");
    if (needs_sort && config.sort_skills.empty() && config.sort_models.empty())
        throw std::runtime_error("sort 步骤需要配置 sort_skills 或 sort_models");
    if (!config.receive_instruction || root.contains("startup_tasks")) {
        config.startup_steps = Resolve(Json{{"tasks", root.at("startup_tasks")}}, config)->steps;
        ValidateOrder(config.startup_steps, false);
    }
    return config;
}
}  // namespace robotcup
