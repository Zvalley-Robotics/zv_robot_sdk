#pragma once

#include <mutex>
#include <stdexcept>
#include <zv/common/dds/dds_factory_model.hpp>
#include <zv/third_party/nlohmann_json/json.hpp>

namespace zv::robot
{

template <typename MSG>
using Channel = zv::common::DdsTopicChannel<MSG>;

template <typename MSG>
using ChannelPtr = zv::common::DdsTopicChannelPtr<MSG>;

class ChannelFactory
{
public:
    static ChannelFactory * Instance();

    void Init(int32_t domain_id, const std::string & network_interface = "");
    void Init(const std::string & config_path);
    void Init(const char * config_path) { Init(std::string(config_path)); }
    void Init(const nlohmann::json & config);

    void Release();

    template <typename MSG>
    ChannelPtr<MSG> CreateSendChannel(const std::string & name)
    {
        if (!initialized_) {
            throw std::logic_error("Initialize ChannelFactory before creating a DDS channel");
        }
        ChannelPtr<MSG> channel_ptr = dds_factory_ptr_->CreateTopicChannel<MSG>(name);
        dds_factory_ptr_->SetWriter(channel_ptr);
        return channel_ptr;
    }

    template <typename MSG>
    ChannelPtr<MSG> CreateRecvChannel(const std::string & name, std::function<void(const void *)> callback,
                                      int32_t queue_len = 0, bool reliable = true, bool transient_local = false)
    {
        if (!initialized_) {
            throw std::logic_error("Initialize ChannelFactory before creating a DDS channel");
        }
        ChannelPtr<MSG> channel_ptr = dds_factory_ptr_->CreateTopicChannel<MSG>(name);
        dds_factory_ptr_->SetReader(channel_ptr, callback, queue_len, reliable, transient_local);
        return channel_ptr;
    }

public:
    ~ChannelFactory();

private:
    ChannelFactory();

private:
    bool initialized_ = false;
    common::DdsFactoryModelPtr dds_factory_ptr_;
    std::mutex mutex_;
};

}  // namespace zv::robot
