#pragma once

#include <zv/robot/client/client.hpp>
#include <zv/robot/hand/hand_skills.hpp>
#include <zv/third_party/nlohmann_json/json.hpp>

namespace zv::robot
{
class HandSkillClient : public Client
{
public:
    HandSkillClient() : Client("hand") {}

    void Init() override
    {
        SetApiVersion("1.0.0");
        // grasp_api / place_api 已废弃，不再注册；调用 Grasp/Place 将返回 RPC_ERR_CLIENT_API_NOT_REG。
        RegistApi(detect_api, 0);
        RegistApi(ik_api, 0);
        RegistApi(finger_api, 0);
    }

    [[deprecated("Grasp is deprecated; the grasp skill has been removed")]] int32_t Grasp(
        const std::string & arm, const std::string & object, double timeout, std::string & data,
        const std::string & dispatch_mode = "cancel_then_send")
    {
        return Call(grasp_api, Json{{"arm", arm}, {"object", object}, {"timeout_s", timeout},
            {"dispatch_mode", dispatch_mode}}.dump(), data);
    }

    [[deprecated("Place is deprecated; the place skill has been removed")]] int32_t Place(
        const std::string & arm, const nlohmann::json & target, double timeout, std::string & data,
        const std::string & dispatch_mode = "cancel_then_send")
    {
        return Call(place_api, Json{{"arm", arm}, {"target", target}, {"timeout_s", timeout},
            {"dispatch_mode", dispatch_mode}}.dump(), data);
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

    [[noreturn]] void ThrowRpcError(const char * action, int32_t code)
    {
        throw std::runtime_error(std::string(action) + " RPC 失败，code=" + std::to_string(code) +
                                 " " + GetLastErrorMessage());
    }
};
}  // namespace zv::robot
