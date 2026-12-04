#include "robotcup_config.hpp"

#include <chrono>
#include <deque>
#include <filesystem>
#include <iostream>
#include <memory>
#include <mutex>
#include <utility>
#include <zv/idl/ros2/String_.hpp>
#include <zv/robot/audio_rk/audio_rk_client.hpp>
#include <zv/robot/channel/channel_subscriber.hpp>
#include <zv/robot/hand/hand_skill_client.hpp>
#include <zv/robot/hand/hand_skills.hpp>
#include <zv/robot/loco/loco_client.hpp>
#include <zv/robot/slam/slam_client.hpp>

#include "../dds_options.hpp"
#include "../example_runtime.hpp"
#include "../tour/navigation_result.hpp"

namespace
{
using namespace robotcup;
using namespace std::chrono_literals;
using zv::robot::ChannelSubscriber;
using zv::robot::DetectedObject;
using zv::robot::Response_;
using Instruction = std_msgs::msg::dds_::String_;

enum class SkillResultCode : int32_t { Success = 0, Unreachable = -1, Failed = -2 };

struct SortCheck
{
    std::string category;
    size_t max_remaining;
};

struct Inventory
{
    bool ready = false;
    std::deque<DetectedObject> remaining;
    std::optional<SortCheck> check;
};

void Emit(const char * status, Json fields = Json::object())
{
    fields["status"] = status;
    std::cout << fields.dump(-1, ' ', false) << std::endl;
}

void CheckRunning()
{
    if (example::StopRequested()) throw std::runtime_error("任务已中止");
}

template <class Predicate>
void Wait(double seconds, Predicate ready, const std::string & subject)
{
    const auto timeout = std::chrono::ceil<std::chrono::milliseconds>(std::chrono::duration<double>(seconds));
    if (example::WaitFor(timeout, ready, 100ms)) return;
    CheckRunning();
    throw std::runtime_error("等待超时：" + subject);
}

template <class Query>
int ReadStatus(Query query)
{
    const auto code = query();
    return code == zv::robot::RPC_ERR_CLIENT_API_TIMEOUT && !example::StopRequested() ? query() : code;
}

class RobotActions
{
public:
    explicit RobotActions(const Config & config) : config_(config)
    {
        loco_.Init();
        loco_.SetTimeout(static_cast<float>(config.rpc_timeout));
        if (config.needs_navigation) {
            slam_ = std::make_unique<zv::robot::SlamClient>();
            slam_->Init();
            slam_->SetTimeout(static_cast<float>(config.rpc_timeout));
            navigation_ = std::make_unique<ChannelSubscriber<Response_>>(config.navigation_result);
            navigation_->InitChannel([this](const void * sample) {
                results_.Push(*static_cast<const Response_ *>(sample));
            }, 64);
        }
        hand_skill_.Init();
    }

    void Grasp(const std::string & object, const std::string & arm, const std::string & model = {})
    {
        if (!model.empty() && ActiveModel() != model) Model({"model", model, {}});
        const auto code = RequestGrasp(object, arm);
        CheckCode(static_cast<int32_t>(code), "抓取 " + arm + " " + object);
    }

    void Place(const std::string & placement, const std::string & arm)
    {
        PlaceTarget(config_.placements.at(placement), arm);
    }

    void Navigate(const std::string & name)
    {
        const auto & point = config_.waypoints.at(name);
        Wait(config_.rpc_timeout, [&] { return navigation_->GetMatchedPublisherCount() > 0; }, "导航结果话题");
        std::string state, scene;
        const auto checked = ReadStatus([&] { return slam_->GetState(state, scene); });
        if ((checked != 0 && checked != 1) || state != "NAV_READY" || scene != point.scene)
            throw std::runtime_error(name + "：预期场景 " + point.scene + " 已定位，当前 " + state + "/" + scene +
                "，code=" + std::to_string(checked));
        if (ActiveModel() != point.navigation_model)
            throw std::runtime_error(name + "：当前未使用导航模型 " + point.navigation_model);

        zv::robot::NavPose target{};
        target.position.x = static_cast<float>(point.x);
        target.position.y = static_cast<float>(point.y);
        target.euler.y = static_cast<float>(point.yaw);
        std::string data;
        CheckRunning();
        results_.Reset();
        const auto code = slam_->PoseNav(false, target, data);
        if (code == 1) return;
        if (code != 0) throw std::runtime_error("PoseNav 失败：" + std::to_string(code) + " " + data);

        tour::NavigationResult terminal{};
        try {
            const auto id = Text(Json::parse(data).at("request_id"), "request_id");
            Wait(config_.navigation_timeout, [&] { return results_.Take(id, terminal); }, "到达 " + name);
        } catch (...) {
            try {
                Emit("navigation_cancel", {{"waypoint", name}, {"code", slam_->CancelNav(data)}});
            } catch (const std::exception & error) {
                Emit("navigation_cancel_failed", {{"waypoint", name}, {"error", error.what()}});
            }
            throw;
        }
        if (terminal.code != 1) throw std::runtime_error("导航失败：" + name + " " + terminal.data);
    }

    void Model(const Step & step)
    {
        ActiveModel();
        CheckRunning();
        CheckCode(loco_.SetModel(step.target), "SetModel(" + step.target + ")");
        Wait(config_.action_timeout, [&] { return ActiveModel() == step.target; }, "模型生效 " + step.target);
        if (step.return_model.empty()) return;
        CheckRunning();
        CheckCode(loco_.FinishLoop(), "FinishLoop(" + step.target + ")");
        Wait(config_.action_timeout, [&] { return ActiveModel() == step.return_model; },
            "模型恢复 " + step.return_model);
    }

    std::vector<DetectedObject> Detect()
    {
        PrepareSkillRpc(config_.detection_timeout);
        return hand_skill_.DetectObjects(config_.detection_timeout);
    }

    void OrganizeTable(const Json & event_id)
    {
        const auto & table = *config_.table_sort;
        const auto objects = Detect();
        size_t placed = 0;
        for (const auto & object : objects) {
            const auto bin = table.arm_by_object.find(Normalize(object.name, "检测类别"));
            if (bin == table.arm_by_object.end()) continue;
            const auto & arm = bin->second;
            Emit("table_item", {{"event_id", event_id}, {"object", object.name}, {"bin", arm}, {"arm", arm}});
            const auto outcome = RequestGrasp(object.name, arm);
            if (outcome == SkillResultCode::Unreachable) {
                const std::string alternate = arm == "left" ? "right" : "left";
                Emit("table_handoff", {{"event_id", event_id}, {"object", object.name},
                    {"arm", alternate}, {"placement", table.handoff_placement}});
                Grasp(object.name, alternate);
                Place(table.handoff_placement, alternate);
                if (Count(Detect(), bin->first) != 1)
                    throw std::runtime_error("中转后无法唯一识别待抓物品：" + object.name);
                Grasp(object.name, arm);
            } else if (outcome != SkillResultCode::Success) {
                throw std::runtime_error("茶几物品抓取失败：" + object.name + "，结果码 " +
                    std::to_string(static_cast<int32_t>(outcome)));
            }
            PlaceTarget(Json{{"use_default", true}}, arm);
            ++placed;
        }
        Emit("table_organized", {{"event_id", event_id}, {"detected", objects.size()}, {"placed", placed}});
    }

    void Sort(Inventory & inventory, const Json & event_id)
    {
        if (config_.sort_skills.empty()) {
            SortModels(inventory.remaining, event_id);
            return;
        }
        for (const auto & object : inventory.remaining) {
            if (!config_.sort_skills.count(Normalize(object.name, "检测类别")))
                throw std::runtime_error("缺少类别的抓放配置：" + object.name);
        }
        auto visible = Detect();
        VerifySort(inventory, visible, event_id);
        while (!inventory.remaining.empty()) {
            const auto & object = inventory.remaining.front();
            const auto key = Normalize(object.name, "检测类别");
            const auto count = Count(visible, key);
            if (count == 0) throw std::runtime_error("分拣工位未检测到待拣物品：" + object.name);
            const auto & skill = config_.sort_skills.at(key);
            Emit("sort_item", {{"event_id", event_id}, {"name", object.name},
                {"object", object.name}, {"placement", skill.placement},
                {"arm", skill.arm}});
            Grasp(object.name, skill.arm);
            Place(skill.placement, skill.arm);
            // 抓放已成功，下次重跑只复检这件物品，不重复抓放。
            inventory.check = SortCheck{key, count - 1};
            inventory.remaining.pop_front();
            visible = Detect();
            VerifySort(inventory, visible, event_id);
        }
    }

    void SortModels(const std::deque<DetectedObject> & objects, const Json & event_id)
    {
        std::vector<const Step *> steps;
        for (const auto & object : objects) {
            const auto item = config_.sort_models.find(Normalize(object.name, "检测类别"));
            if (item == config_.sort_models.end()) throw std::runtime_error("缺少类别的分拣模型：" + object.name);
            steps.push_back(&item->second);
        }
        for (size_t i = 0; i < objects.size(); ++i) {
            Emit("sort_item", {{"event_id", event_id}, {"name", objects[i].name},
                {"child_frame_id", objects[i].child_frame_id}, {"model", steps[i]->target}});
            Model(*steps[i]);
        }
    }

    void Announce(const Json & event_id)
    {
        if (config_.completion_voice.empty() || example::StopRequested()) return;
        try {
            zv::robot::AudioRkClient audio;
            audio.Init();
            audio.SetTimeout(static_cast<float>(config_.rpc_timeout));
            zv::robot::AudioRkRequestResult result;
            const auto code = audio.PublishRequest(3, config_.completion_voice, 100, false, result);
            if (code != 0 || !result.success)
                throw std::runtime_error("语音请求失败：" + std::to_string(code) + " " + result.message);
            Emit("completion_voice_accepted", {{"event_id", event_id}});
        } catch (const std::exception & error) {
            Emit("completion_voice_failed", {{"event_id", event_id}, {"error", error.what()}});
        }
    }

private:
    void PrepareSkillRpc(double timeout)
    {
        CheckRunning();
        // DDS 发现和消息往返也计入客户端等待时间。
        hand_skill_.SetTimeout(static_cast<float>(timeout + config_.rpc_timeout + 1.0));
    }

    SkillResultCode RequestGrasp(const std::string & object, const std::string & arm)
    {
        if (Normalize(object, "抓取对象") == "stop")
            throw std::runtime_error("stop 为技能停止命令");
        PrepareSkillRpc(config_.grasp_timeout);
        std::string data;
        return static_cast<SkillResultCode>(hand_skill_.Grasp(arm, object, config_.grasp_timeout, data));
    }

    void PlaceTarget(const Json & target, const std::string & arm)
    {
        PrepareSkillRpc(config_.place_timeout);
        std::string data;
        const auto code = hand_skill_.Place(arm, target, config_.place_timeout, data);
        CheckCode(code, "放置 " + arm + " " + data);
    }

    static size_t Count(const std::vector<DetectedObject> & visible, const std::string & category)
    {
        return std::count_if(visible.begin(), visible.end(), [&](const auto & object) {
            return Normalize(object.name, "检测类别") == category;
        });
    }

    static void VerifySort(Inventory & inventory, const std::vector<DetectedObject> & visible, const Json & event_id)
    {
        if (!inventory.check) return;
        const auto & check = *inventory.check;
        const auto remaining = Count(visible, check.category);
        if (remaining > check.max_remaining)
            throw std::runtime_error("分拣复检未通过，待拣区域类别数量未减少：" + check.category);
        Emit("sort_verified", {{"event_id", event_id}, {"object", check.category}, {"visible_count", remaining}});
        inventory.check.reset();
    }

    static void CheckCode(int code, const std::string & operation)
    {
        if (code != 0) throw std::runtime_error(operation + " 失败，code=" + std::to_string(code));
    }

    std::string ActiveModel()
    {
        zv::robot::LocoState state{};
        CheckCode(ReadStatus([&] { return loco_.GetRobotState(state); }), "GetRobotState");
        if (state.faultActive) throw std::runtime_error("机器人故障：" + state.faultReason);
        return state.activeModel;
    }

    const Config & config_;
    zv::robot::LocoClient loco_;
    std::unique_ptr<zv::robot::SlamClient> slam_;
    zv::robot::HandSkillClient hand_skill_;
    tour::NavigationResults results_;
    // 先销毁订阅器，再销毁回调访问的结果队列。
    std::unique_ptr<ChannelSubscriber<Response_>> navigation_;
};

void RunPlan(const Plan & plan, RobotActions * actions, Inventory & inventory, bool announce = true)
{
    ValidateOrder(plan.steps, inventory.ready);
    size_t index = 0;
    for (const auto & step : plan.steps) {
        CheckRunning();
        Json fields{{"event_id", plan.event_id}, {"index", ++index}, {"type", step.kind}, {"target", step.target}};
        if (!step.arm.empty()) fields["arm"] = step.arm;
        Emit("step", std::move(fields));
        if (!actions) {
            if (step.kind == "identify" || step.kind == "sort") inventory.ready = step.kind == "identify";
            continue;
        }
        if (step.kind == "navigate") actions->Navigate(step.target);
        else if (step.kind == "model") actions->Model(step);
        else if (step.kind == "grasp") actions->Grasp(step.target, step.arm, step.grasp_model);
        else if (step.kind == "place") actions->Place(step.target, step.arm);
        else if (step.kind == "organize_table") actions->OrganizeTable(plan.event_id);
        else if (step.kind == "detect" || step.kind == "identify") {
            if (step.kind == "identify") inventory = {};
            const auto objects = actions->Detect();
            auto detected = Json::array();
            for (const auto & object : objects)
                detected.push_back({{"name", object.name}, {"child_frame_id", object.child_frame_id}});
            Emit("detected", {{"event_id", plan.event_id}, {"objects", detected}});
            if (objects.empty()) throw std::runtime_error("未识别到物品");
            if (step.kind == "identify") {
                inventory.remaining.assign(objects.begin(), objects.end());
                inventory.ready = true;
            }
        } else {
            actions->Sort(inventory, plan.event_id);
            inventory = {};
        }
    }
    CheckRunning();
    if (actions && announce) actions->Announce(plan.event_id);
    const auto status = announce ? (actions ? "completed" : "matched") :
        (actions ? "startup_completed" : "startup_matched");
    Emit(status, {{"event_id", plan.event_id}, {"steps", index}});
}

void Listen(const Config & config, RobotActions * actions, Inventory & inventory)
{
    constexpr size_t queue_limit = 32;
    constexpr size_t history_limit = 1024;
    std::deque<std::string> inbox, history;
    std::mutex mutex;
    bool overflow = false;
    ChannelSubscriber<Instruction> subscriber(config.instruction);
    subscriber.InitChannel([&](const void * sample) {
        const auto & raw = static_cast<const Instruction *>(sample)->data_();
        std::lock_guard<std::mutex> lock(mutex);
        if (raw.size() > MaxMessageSize || inbox.size() >= queue_limit) overflow = true;
        else inbox.push_back(raw);
    }, queue_limit);
    Emit("subscribed", {{"topic", config.instruction}, {"execute", config.execute}});

    while (!example::StopRequested()) {
        std::optional<std::string> raw;
        bool dropped;
        {
            std::lock_guard<std::mutex> lock(mutex);
            dropped = std::exchange(overflow, false);
            if (!inbox.empty()) {
                raw = std::move(inbox.front());
                inbox.pop_front();
            }
        }
        if (dropped) Emit("instruction_dropped", {{"reason", "指令过长或队列已满"}});
        if (!raw) {
            example::SleepFor(50ms);
            continue;
        }
        Json event_id;
        try {
            const auto plan = Resolve(Json::parse(*raw), config);
            if (!plan) continue;
            event_id = plan->event_id;
            if (event_id.is_string()) {
                const auto id = event_id.get<std::string>();
                if (std::find(history.begin(), history.end(), id) != history.end()) {
                    Emit("duplicate", {{"event_id", event_id}});
                    continue;
                }
                if (history.size() >= history_limit) history.pop_front();
                history.push_back(id);
            }
            RunPlan(*plan, actions, inventory);
        } catch (const std::exception & error) {
            Emit("failed", {{"event_id", event_id}, {"error", error.what()}});
        }
    }
}
}  // namespace

int main(int argc, const char * const argv[])
{
    try {
        std::vector<const char *> args{argv[0]};
        bool check = false;
        for (int i = 1; i < argc; ++i) {
            if (std::string_view(argv[i]) == "--check") check = true;
            else args.push_back(argv[i]);
        }
        const auto options = example::ParseDdsArguments(static_cast<int>(args.size()), args.data(), {"config"});
        if (options.help) {
            std::cout << "用法：robotcup [--config=<任务配置>] [--check] [--use_config] [--network_interface=<网卡>]\n"
                         "  --config   指定家庭赛或工业赛配置，默认使用家庭赛\n"
                         "  --check    校验任务配置后退出\n"
                         "  --use_config          使用 examples/config/dds.json 中的 DDS 配置\n"
                         "  --network_interface   指定 DDS 网卡\n";
            return 0;
        }
        const auto path = options.values.count("config") ? example::RequireOption(options, "config") :
            (std::filesystem::path(example::DdsConfigPath()).parent_path() / "robotcup_home.json").string();
        const auto config = LoadConfig(path);
        if (check) {
            Emit("config_ok", {{"topic", config.instruction}, {"execute", config.execute},
                {"rules", config.rules.size()}, {"receive_instruction", config.receive_instruction}});
            return 0;
        }
        example::InstallStopHandler();
        if (config.receive_instruction || config.execute)
            example::InitDds(options.network_interface, options.use_config);
        std::unique_ptr<RobotActions> actions;
        if (config.execute) actions = std::make_unique<RobotActions>(config);
        Inventory inventory;
        if (!config.startup_steps.empty()) {
            Emit("startup", {{"steps", config.startup_steps.size()}});
            RunPlan({nullptr, config.startup_steps}, actions.get(), inventory, !config.receive_instruction);
        }
        if (config.receive_instruction) Listen(config, actions.get(), inventory);
        return 0;
    } catch (const std::exception & error) {
        Emit("failed", {{"error", error.what()}});
        return example::StopRequested() ? 130 : 1;
    }
}
