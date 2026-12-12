#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include <zv/robot/client/client.hpp>
#include <zv/robot/hand/hand_skills.hpp>
#include <zv/third_party/nlohmann_json/json.hpp>

namespace zv::robot
{
struct HandSequenceItem
{
    std::string class_name;
    std::string instance_id;
    std::optional<std::array<double, 3>> position;
    uint8_t recommended_arm;
};

class HandSkillClient : public Client
{
public:
    HandSkillClient() : Client("hand") {}

    void Init() override
    {
        SetApiVersion("1.0.0");
        RegistApi(grasp_api, 0);
        RegistApi(place_api, 0);
        RegistApi(detect_api, 0);
        RegistApi(ik_api, 0);
        RegistApi(finger_api, 0);
        RegistApi(sequence_api, 0);
    }

    int32_t Grasp(const std::string & arm, const std::string & target_class, double timeout, std::string & data,
                  uint8_t retract_pose = 1)
    {
        return Call(grasp_api, Json{{"target_arm", TaskArm(arm, false)}, {"target_class", target_class},
                    {"retract_pose", retract_pose}, {"timeout_s", timeout}}.dump(), data);
    }

    int32_t Place(const std::string & arm, const std::string & place_location, double timeout, std::string & data,
                  uint8_t put_type = 1)
    {
        return Call(place_api, Json{{"target_arm", TaskArm(arm, true)}, {"place_location", place_location},
                    {"put_type", put_type}, {"timeout_s", timeout}}.dump(), data);
    }

    int32_t Sequence(const std::vector<std::string> & target_classes, double timeout, std::string & data,
                     uint8_t sort_mode = 0)
    {
        return Call(sequence_api, Json{{"target_classes", target_classes}, {"sort_mode", sort_mode},
                    {"timeout_s", timeout}}.dump(), data);
    }

    std::vector<HandSequenceItem> SequenceObjects(double timeout = 5.0,
        const std::vector<std::string> & target_classes = {}, uint8_t sort_mode = 0)
    {
        std::string data;
        const auto code = Sequence(target_classes, timeout, data, sort_mode);
        if (code == 10) return {};  // ERR_TARGET_NOT_FOUND
        if (code != 0) ThrowRpcError("排序", code);
        const auto response = Json::parse(data);
        const auto & items = response.at("items");
        if (!items.is_array()) throw std::runtime_error("排序结果 items 应为数组");
        std::vector<HandSequenceItem> result;
        result.reserve(items.size());
        for (const auto & item : items) {
            result.push_back({item.at("class_name").get<std::string>(), item.at("instance_id").get<std::string>(),
                              item.at("position").get<std::array<double, 3>>(), item.at("recommended_arm").get<uint8_t>()});
        }
        const auto classes = response.at("sorted_classes").get<std::vector<std::string>>();
        if (!classes.empty() && !std::equal(classes.begin(), classes.end(), result.begin(), result.end(),
                [](const auto & name, const auto & item) { return name == item.class_name; })) {
            result.clear();
            for (const auto & name : classes) result.push_back({name, {}, std::nullopt, 0});
        }
        return result;
    }

    int32_t Detect(double timeout, std::string & data)
    {
        return Call(detect_api, Json{{"timeout_s", timeout}}.dump(), data);
    }

    int32_t SetPositions(const std::string & arm, const std::array<int, 6> & positions, std::string & data)
    {
        return Call(finger_api, Json{{"arm", arm}, {"positions", positions}}.dump(), data);
    }

    int32_t SetPreset(const std::string & arm, const std::string & preset, std::string & data)
    {
        return Call(finger_api, Json{{"arm", arm}, {"preset", preset}}.dump(), data);
    }

    std::vector<DetectedObject> DetectObjects(double timeout)
    {
        std::string data;
        const auto code = Detect(timeout, data);
        if (code != 0) ThrowRpcError("检测", code);
        const auto response = Json::parse(data);
        const auto & objects = response.at("objects");
        if (!objects.is_array()) throw std::runtime_error("检测结果 objects 应为数组");
        std::vector<DetectedObject> result;
        for (const auto & item : objects) {
            result.push_back({item.at("name"), item.at("frame_id"), item.at("child_frame_id"),
                {item.at("position").get<std::array<double, 3>>(),
                 item.at("orientation").get<std::array<double, 4>>()}});
        }
        return result;
    }

    ArmIkResult Solve(HandSide side, const HandPose & target, const std::string & frame, double timeout)
    {
        std::string arm;
        switch (side) {
            case HandSide::Left: arm = "left"; break;
            case HandSide::Right: arm = "right"; break;
            default: throw std::invalid_argument("无效的手臂");
        }
        std::string data;
        const auto code = Call(ik_api, Json{{"arm", arm}, {"position", target.position},
            {"orientation", target.orientation}, {"frame_id", frame}, {"timeout_s", timeout}}.dump(), data);
        if (code != 0) ThrowRpcError("逆解", code);
        const auto body = Json::parse(data);
        ArmIkResult result{body.at("reachable"), body.at("reused_plan"), body.at("error_code"),
            body.at("message"), body.at("joint_names"), body.at("positions")};
        if (result.reachable && (result.joint_names.size() != 7 || result.positions.size() != 7))
            throw std::runtime_error("逆解返回的关节数量错误");
        return result;
    }

private:
    using Json = nlohmann::json;
    static constexpr int32_t grasp_api = 7801;
    static constexpr int32_t place_api = 7802;
    static constexpr int32_t detect_api = 7803;
    static constexpr int32_t ik_api = 7804;
    static constexpr int32_t finger_api = 7805;
    static constexpr int32_t sequence_api = 7806;

    static uint8_t TaskArm(const std::string & arm, bool allow_auto)
    {
        if (arm == "left") return 1;
        if (arm == "right") return 2;
        if (allow_auto && arm == "auto") return 0;
        throw std::invalid_argument("无效的手臂");
    }

    [[noreturn]] void ThrowRpcError(const char * action, int32_t code)
    {
        throw std::runtime_error(std::string(action) + " RPC 失败，code=" + std::to_string(code) +
                                 " " + GetLastErrorMessage());
    }
};
}  // namespace zv::robot
