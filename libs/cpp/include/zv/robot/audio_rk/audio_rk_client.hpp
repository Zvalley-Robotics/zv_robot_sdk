#pragma once

#include <string>
#include <zv/robot/client/client.hpp>
#include <zv/robot/internal/internal.hpp>
#include <zv/third_party/nlohmann_json/json.hpp>

#include "audio_rk_api.hpp"

namespace zv::robot
{

struct AudioRkRequestResult
{
    bool success{false};
    std::string message;
};

class AudioRkClient : public Client
{
public:
    AudioRkClient() : Client(AUDIO_RK_SERVICE_NAME) {}
    ~AudioRkClient() override = default;

    void Init() override
    {
        SetApiVersion(AUDIO_RK_API_VERSION);
        ZV_ROBOT_CLIENT_REG_API_NO_PROI(ROBOT_API_ID_AUDIO_RK_PUBLISH_REQUEST);
    }

    int32_t PublishRequest(uint8_t kind, const std::string & name, uint8_t priority, bool interrupt,
                           AudioRkRequestResult & result)
    {
        result = AudioRkRequestResult{};
        if (kind < 1 || kind > 3 || name.empty()) {
            result.message = "kind must be 1, 2 or 3 and name must not be empty";
            return RPC_ERR_SERVER_API_PARAMETER;
        }

        nlohmann::json parameters{
            {"kind",      kind     },
            {"name",      name     },
            {"priority",  priority },
            {"interrupt", interrupt}
        };
        std::string data;
        const int32_t ret = Call(ROBOT_API_ID_AUDIO_RK_PUBLISH_REQUEST, parameters.dump(), data);
        try {
            const auto response = nlohmann::json::parse(data);
            if (!response.is_object() || !response.contains("success") || !response["success"].is_boolean()) {
                return ret == RPC_OK ? RPC_ERR_CLIENT_API_DATA : ret;
            }
            result.success = response["success"].get<bool>();
            result.message = response.value("message", std::string{});
        } catch (const nlohmann::json::exception &) {
            return ret == RPC_OK ? RPC_ERR_CLIENT_API_DATA : ret;
        }
        return ret;
    }

    int32_t PublishRequest(uint8_t kind, const std::string & name, uint8_t priority = 100, bool interrupt = false)
    {
        AudioRkRequestResult result;
        return PublishRequest(kind, name, priority, interrupt, result);
    }
};

}  // namespace zv::robot
