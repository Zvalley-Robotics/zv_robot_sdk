#include "robotcup_config.hpp"

#include <chrono>
#include <deque>
#include <filesystem>
#include <iostream>
#include <memory>
#include <mutex>
#include <random>
#include <utility>
#include <zv/idl/ros2/String_.hpp>
#include <zv/idl/ros2/Twist_.hpp>
#include <zv/robot/audio_rk/audio_rk_client.hpp>
#include <zv/robot/channel/channel_publisher.hpp>
#include <zv/robot/channel/channel_subscriber.hpp>
#include <zv/robot/hand/hand_skill_client.hpp>
#include <zv/robot/hand/hand_skills.hpp>
#include <zv/robot/loco/loco_client.hpp>
#include <zv/robot/loco/reliable_intent_client.hpp>
#include <zv/robot/slam/slam_client.hpp>

#include "../dds_options.hpp"
#include "../example_runtime.hpp"
#include "../tour/navigation_result.hpp"

namespace
{
using namespace robotcup;
using namespace std::chrono_literals;
using zv::robot::ChannelPublisher;
using zv::robot::ChannelSubscriber;
using zv::robot::HandSequenceItem;
using zv::robot::Response_;
using Instruction = std_msgs::msg::dds_::String_;
using Twist = geometry_msgs::msg::dds_::Twist_;

struct Inventory
{
    bool ready = false;
    std::vector<HandSequenceItem> identified;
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
        if (config.needs_finish_loop) {
            reliable_intent_ = std::make_unique<zv::robot::ReliableIntentClient>(config.intent_reliable, config.intent_ack);
        }
        if (config.needs_cmd_vel) {
            cmd_vel_ = std::make_unique<ChannelPublisher<Twist>>(config.cmd_vel_topic);
            cmd_vel_->InitChannel();
        }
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

    bool Grasp(const std::string & object, const std::string & arm, const Json & event_id,
               const std::string & model = {})
    {
        if (!model.empty() && ActiveModel() != model) Model({"model", model, {}});
        const auto code = RequestGrasp(object, arm);
        if (code == 0) return true;
        if (config_.allow_grasp_failure && (code == 10 || code == 11 || code == 12)) {
            Emit("grasp_failed_skipped", {{"event_id", event_id}, {"object", object}, {"arm", arm}, {"code", code}});
            return false;
        }
        CheckCode(code, "抓取 " + arm + " " + object);
        return false;
    }

    void Place(const std::string & placement, const std::string & arm, const std::string & location = {})
    {
        PlaceTarget(config_.placements.at(placement), arm, location);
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

    void CmdVel(const Velocity & velocity)
    {
        Wait(config_.rpc_timeout, [&] { return cmd_vel_->GetMatchedSubscriberCount() > 0; }, config_.cmd_vel_topic);

        Twist target;
        target.linear_().x_(velocity.vx);
        target.linear_().y_(velocity.vy);
        target.angular_().z_(velocity.vyaw);
        using Clock = std::chrono::steady_clock;
        const auto duration = std::chrono::duration<double>(velocity.seconds);
        const auto deadline = Clock::now() + std::chrono::ceil<Clock::duration>(duration);
        try {
            do {
                CheckRunning();
                cmd_vel_->Write(target);
                const auto next = std::min(deadline, Clock::now() + 100ms);
                example::SleepFor(std::chrono::ceil<std::chrono::milliseconds>(next - Clock::now()));
            } while (!example::StopRequested() && Clock::now() < deadline);
        } catch (...) {
            try { cmd_vel_->Write(Twist{}); }
            catch (const std::exception & error) { Emit("cmd_vel_stop_failed", {{"error", error.what()}}); }
            throw;
        }
        cmd_vel_->Write(Twist{});
        CheckRunning();
    }

    void NavMode(const std::string & mode)
    {
        CheckRunning();
        CheckCode(loco_.SetConfig("nav", mode), "SetConfig(nav, " + mode + ")");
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

    void FinishLoop(const Json & event_id)
    {
        using namespace robot_interfaces::msg::dds_::RobotIntentAck_Constants;
        CheckRunning();
        if (!unconfirmed_finish_loop_.empty()) {
            throw std::runtime_error("上一次 FinishLoop 的 ACK 未确认，request_id=" + unconfirmed_finish_loop_);
        }

        const auto now = std::chrono::system_clock::now().time_since_epoch();
        const auto seconds = std::chrono::duration_cast<std::chrono::seconds>(now);
        const auto request_id = "robotcup-" + std::to_string(now.count()) + "-" +
            std::to_string(std::random_device{}()) + "-" + std::to_string(++finish_loop_sequence_);
        robot_interfaces::msg::dds_::RobotIntent_ intent;
        // Match the default routing identity of the existing zv_api loco endpoint.
        intent.source_("teleop");
        intent.priority_(50);
        intent.intent_type_("model");
        intent.command_("finish_loop");
        intent.header_().stamp_().sec_(static_cast<int32_t>(seconds.count()));
        intent.header_().stamp_().nanosec_(
            static_cast<uint32_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(now - seconds).count()));

        const auto timeout = std::chrono::ceil<std::chrono::milliseconds>(
            std::chrono::duration<double>(config_.rpc_timeout));
        unconfirmed_finish_loop_ = request_id;
        const zv::robot::ReliableIntentClient::Request request(request_id, intent);
        const auto ack = reliable_intent_->Send(request, static_cast<uint32_t>(timeout.count()));
        if (!ack) throw std::runtime_error("FinishLoop ACK 超时，踏步状态未确认，request_id=" + request_id);

        Emit("finish_loop_ack", {{"event_id", event_id}, {"request_id", request_id},
                                 {"ack_status", ack->status_()}, {"detail", ack->detail_()}});
        if (ack->status_() == STATUS_RECEIVED_ || ack->status_() == STATUS_DUPLICATE_) {
            unconfirmed_finish_loop_.clear();
            return;
        }
        if (ack->status_() == STATUS_REJECTED_) unconfirmed_finish_loop_.clear();
        throw std::runtime_error("FinishLoop ACK 未接受，request_id=" + request_id + "，" + ack->detail_());
    }

    std::vector<HandSequenceItem> Detect()
    {
        std::vector<std::string> classes;
        for (const auto & item : config_.object_labels) classes.push_back(item.first);
        return Detect(classes);
    }

    std::vector<HandSequenceItem> Detect(const std::vector<std::string> & classes)
    {
        PrepareSkillRpc(config_.detection_timeout);
        return hand_skill_.SequenceObjects(config_.detection_timeout, classes, config_.sort_mode);
    }

    void OrganizeTable(const Json & event_id, const std::string & place_location)
    {
        struct BoxGroup
        {
            std::string location;
            std::string arm;
            bool deferred;
            std::vector<std::string> objects;
        };

        const auto & table = *config_.table_sort;
        const auto objects = Detect({});
        std::vector<BoxGroup> groups;
        size_t matched = 0;
        for (const auto & object : objects) {
            const auto entry = table.skills.find(Normalize(object.class_name, "检测类别"));
            if (entry == table.skills.end()) continue;
            const auto & skill = entry->second;
            const auto & location = place_location.empty() ? skill.placement : place_location;
            const auto & arm = PlacementArm(config_, location, skill.arm);
            const auto target_arm = arm == "left" ? 1 : 2;
            const bool deferred = table.strategy == TableSortStrategy::RecommendedArmFirst &&
                                  object.recommended_arm != target_arm;
            auto group = std::find_if(groups.begin(), groups.end(), [&](const auto & candidate) {
                return candidate.location == location && candidate.arm == arm && candidate.deferred == deferred;
            });
            if (group == groups.end()) groups.push_back({location, arm, deferred, {entry->first}});
            else group->objects.push_back(entry->first);
            ++matched;
        }
        std::stable_partition(groups.begin(), groups.end(), [](const auto & group) { return !group.deferred; });

        size_t placed = 0;
        size_t skipped = 0;
        for (const auto & group : groups) {
            const Json target{{"place_location", group.location}, {"put_type", 1}};
            for (const auto & object : group.objects) {
                Emit("table_item", {{"event_id", event_id}, {"object", object},
                                    {"bin", group.location}, {"arm", group.arm}, {"deferred", group.deferred}});
                if (!Grasp(object, group.arm, event_id)) {
                    ++skipped;
                    continue;
                }
                PlaceTarget(target, group.arm);
                ++placed;
            }
        }
        Emit("table_organized", {{"event_id", event_id}, {"detected", objects.size()}, {"matched", matched},
                                 {"placed", placed}, {"grasp_skipped", skipped}});
    }

    void Sort(const Inventory & inventory, const Json & event_id, const std::string & place_location)
    {
        std::set<std::string> sample_classes;
        for (const auto & sample : inventory.identified)
            sample_classes.insert(Normalize(sample.class_name, "样品类别"));
        if (sample_classes.empty()) throw std::runtime_error("未识别到待分拣的样品类别");

        const std::vector<std::string> classes(sample_classes.begin(), sample_classes.end());
        const auto visible = Detect(classes);
        std::vector<HandSequenceItem> ordered;
        for (const auto & object : visible) {
            if (sample_classes.count(Normalize(object.class_name, "检测类别")))
                ordered.push_back(object);
        }
        if (ordered.empty()) {
            Emit("sort_no_match", {{"event_id", event_id}, {"sample_classes", classes}});
            return;
        }
        if (config_.sort_skills.empty()) {
            SortModels(ordered, event_id);
            return;
        }
        for (const auto & object : ordered) {
            if (!config_.sort_skills.count(Normalize(object.class_name, "检测类别")))
                throw std::runtime_error("缺少类别的抓放配置：" + object.class_name);
        }
        for (const auto & object : ordered) {
            const auto key = Normalize(object.class_name, "检测类别");
            const auto & skill = config_.sort_skills.at(key);
            const auto & target = config_.placements.at(skill.placement);
            const auto location = place_location.empty() ? target.at("place_location").get<std::string>() : place_location;
            const auto & arm = PlacementArm(config_, location, skill.arm);
            Emit("sort_item", {{"event_id", event_id}, {"name", object.class_name},
                {"object", object.class_name}, {"placement", location}, {"arm", arm}});
            if (!Grasp(key, arm, event_id)) continue;
            PlaceTarget(target, arm, location);
        }
    }

    void SortModels(const std::vector<HandSequenceItem> & objects, const Json & event_id)
    {
        std::vector<const Step *> steps;
        for (const auto & object : objects) {
            const auto item = config_.sort_models.find(Normalize(object.class_name, "检测类别"));
            if (item == config_.sort_models.end()) throw std::runtime_error("缺少类别的分拣模型：" + object.class_name);
            steps.push_back(&item->second);
        }
        for (size_t i = 0; i < objects.size(); ++i) {
            Emit("sort_item", {{"event_id", event_id}, {"name", objects[i].class_name},
                {"child_frame_id", objects[i].instance_id}, {"model", steps[i]->target}});
            Model(*steps[i]);
        }
    }

    void Announce(const Json & event_id)
    {
        Speak(event_id, config_.completion_voice, "completion_voice");
    }

    void SpeakResult(const Json & event_id, const std::string & key,
        const std::string & placeholder = {}, const std::string & names = {})
    {
        const auto entry = config_.result_voice.find(key);
        if (entry == config_.result_voice.end()) return;
        auto text = entry->second;
        if (!placeholder.empty()) {
            for (size_t pos = 0; (pos = text.find(placeholder, pos)) != std::string::npos; pos += names.size())
                text.replace(pos, placeholder.size(), names);
        }
        Speak(event_id, text, "result_voice");
    }

    void SpeakDetectionResult(const Json & event_id, const std::vector<HandSequenceItem> & objects)
    {
        if (objects.empty()) {
            SpeakResult(event_id, "detect_empty");
            return;
        }
        if (!config_.result_voice.count("detect_success")) return;
        std::string names;
        for (size_t i = 0; i < objects.size(); ++i) {
            if (i != 0) names += "、";
            const auto label = config_.object_labels.find(objects[i].class_name);
            names += label == config_.object_labels.end() ? objects[i].class_name : label->second;
        }
        SpeakResult(event_id, "detect_success", "{objects}", names);
    }

private:
    void Speak(const Json & event_id, const std::string & text, const std::string & status)
    {
        if (text.empty() || example::StopRequested()) return;
        try {
            zv::robot::AudioRkClient audio;
            audio.Init();
            audio.SetTimeout(static_cast<float>(config_.rpc_timeout));
            zv::robot::AudioRkRequestResult result;
            const auto code = audio.PublishRequest(3, text, 100, false, result);
            if (code != 0 || !result.success)
                throw std::runtime_error("语音请求失败：" + std::to_string(code) + " " + result.message);
            Emit((status + "_accepted").c_str(), {{"event_id", event_id}});
        } catch (const std::exception & error) {
            Emit((status + "_failed").c_str(), {{"event_id", event_id}, {"error", error.what()}});
        }
    }

    void PrepareSkillRpc(double timeout)
    {
        CheckRunning();
        // DDS 发现和消息往返也计入客户端等待时间。
        hand_skill_.SetTimeout(static_cast<float>(timeout + config_.rpc_timeout + 1.0));
    }

    int32_t RequestGrasp(const std::string & object, const std::string & arm)
    {
        PrepareSkillRpc(config_.grasp_timeout);
        std::string data;
        return hand_skill_.Grasp(arm, object, config_.grasp_timeout, data, config_.grasp_retract_pose);
    }

    void PlaceTarget(const Json & target, const std::string & arm, const std::string & location = {})
    {
        PrepareSkillRpc(config_.place_timeout);
        std::string data;
        const auto place_location = location.empty() ? target.at("place_location").get<std::string>() : location;
        const auto code = hand_skill_.Place(arm, place_location, config_.place_timeout, data,
                                           target.at("put_type").get<uint8_t>());
        CheckCode(code, "放置 " + arm + " " + data);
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
    std::unique_ptr<zv::robot::ReliableIntentClient> reliable_intent_;
    std::unique_ptr<ChannelPublisher<Twist>> cmd_vel_;
    std::string unconfirmed_finish_loop_;
    uint64_t finish_loop_sequence_ = 0;
    zv::robot::HandSkillClient hand_skill_;
    tour::NavigationResults results_;
    // 先销毁订阅器，再销毁回调访问的结果队列。
    std::unique_ptr<ChannelSubscriber<Response_>> navigation_;
};

void RunPlan(const Plan & plan, RobotActions * actions, Inventory & inventory, bool announce = true)
{
    std::set<std::string> failed_grasps;
    ValidateOrder(plan.steps, inventory.ready);
    size_t index = 0;
    for (const auto & step : plan.steps) {
        CheckRunning();
        Json fields{{"event_id", plan.event_id}, {"index", ++index}, {"type", step.kind}, {"target", step.target}};
        if (!step.arm.empty()) fields["arm"] = step.arm;
        if (step.kind == "wait") fields["seconds"] = step.wait_seconds;
        if (!step.retry_moves.empty()) fields["retry_count"] = step.retry_moves.size();
        if (step.kind == "cmd_vel") {
            fields["seconds"] = step.velocity.seconds;
            fields["vx"] = step.velocity.vx;
            fields["vy"] = step.velocity.vy;
            fields["vyaw"] = step.velocity.vyaw;
        }
        Emit("step", std::move(fields));
        if (!actions) {
            if (step.kind == "identify" || step.kind == "sort" || step.grasp_identified)
                inventory.ready = step.kind == "identify";
            continue;
        }
        if (step.kind == "wait") {
            const auto duration = std::chrono::duration<double>(step.wait_seconds);
            example::SleepFor(std::chrono::ceil<std::chrono::milliseconds>(duration));
        } else if (step.kind == "navigate") actions->Navigate(step.target);
        else if (step.kind == "cmd_vel") actions->CmdVel(step.velocity);
        else if (step.kind == "nav_mode") actions->NavMode(step.target);
        else if (step.kind == "model") actions->Model(step);
        else if (step.kind == "finish_loop") actions->FinishLoop(plan.event_id);
        else if (step.kind == "grasp") {
            if (step.grasp_identified && (!inventory.ready || inventory.identified.size() != 1)) {
                actions->SpeakResult(plan.event_id, "grasp_skipped");
                throw std::runtime_error("按识别清单抓取需要恰好一件物品，当前数量：" +
                    std::to_string(inventory.identified.size()));
            }
            const auto & object = step.grasp_identified ? inventory.identified.front().class_name : step.target;
            if (step.grasp_identified)
                Emit("grasp_identified", {{"event_id", plan.event_id}, {"object", object}, {"arm", step.arm}});
            bool grasped = false;
            try {
                grasped = actions->Grasp(object, step.arm, plan.event_id, step.grasp_model);
            } catch (const std::exception &) {
                actions->SpeakResult(plan.event_id, "grasp_failed", "{object}", object);
                throw;
            }
            if (grasped) failed_grasps.erase(step.arm);
            else failed_grasps.insert(step.arm);
            actions->SpeakResult(plan.event_id, grasped ? "grasp_success" : "grasp_failed", "{object}", object);
            if (step.grasp_identified) inventory = {};
        } else if (step.kind == "place") {
            if (failed_grasps.erase(step.arm) == 0) actions->Place(step.target, step.arm, step.place_location);
            else Emit("place_skipped", {{"event_id", plan.event_id}, {"placement", step.target}, {"arm", step.arm}});
        }
        else if (step.kind == "organize_table") actions->OrganizeTable(plan.event_id, step.place_location);
        else if (step.kind == "detect" || step.kind == "identify") {
            if (step.kind == "identify") inventory = {};
            const auto detect = [&] {
                try {
                    return actions->Detect();
                } catch (const std::exception &) {
                    actions->SpeakResult(plan.event_id, "detect_failed");
                    throw;
                }
            };
            auto objects = detect();
            size_t attempt = 1;
            for (const auto & move : step.retry_moves) {
                if (!objects.empty()) break;
                Emit("identify_retry", {{"event_id", plan.event_id}, {"attempt", ++attempt},
                    {"vy", move.vy}, {"seconds", move.seconds}});
                actions->CmdVel(move);
                const auto settle = std::chrono::duration<double>(step.retry_settle_seconds);
                example::SleepFor(std::chrono::ceil<std::chrono::milliseconds>(settle));
                CheckRunning();
                objects = detect();
            }
            auto detected = Json::array();
            for (const auto & object : objects)
                detected.push_back({{"name", object.class_name}, {"child_frame_id", object.instance_id}});
            Emit("detected", {{"event_id", plan.event_id}, {"objects", detected}});
            actions->SpeakDetectionResult(plan.event_id, objects);
            if (objects.empty()) throw std::runtime_error("未识别到物品");
            if (step.kind == "identify") {
                inventory.identified = std::move(objects);
                inventory.ready = true;
            }
        } else {
            actions->Sort(inventory, plan.event_id, step.place_location);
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
