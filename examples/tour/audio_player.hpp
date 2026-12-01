#pragma once

#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <zv/robot/audio/audio_client.hpp>
#include <zv/robot/audio_rk/audio_rk_client.hpp>
#include <zv/robot/channel/channel_subscriber.hpp>

namespace tour
{
enum class AudioBackend { Rk, Nx };

enum class RkPlaybackState { Waiting, Playing, Paused, Finished };

class RkPlaybackStatus
{
public:
    void Reset()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        state_ = RkPlaybackState::Waiting;
    }

    void Push(const zv::robot::Response_ & event)
    {
        if (event.header_().identity_().api_id_() != 0 || event.header_().status_().code_() != 0) return;
        std::lock_guard<std::mutex> lock(mutex_);
        try {
            const auto data = nlohmann::json::parse(event.data_());
            const auto & status = data.at("status");
            const auto & queue = data.at("queue_size");
            if (!status.is_number_integer() || !queue.is_number_integer() || queue < 0 || queue > 255) return;

            const auto previous = state_;
            if (previous == RkPlaybackState::Finished) return;
            if (status == 1) {  // robot_interfaces/msg/SpeakStatus::STATE_PLAYING
                state_ = RkPlaybackState::Playing;
            } else if (previous != RkPlaybackState::Waiting) {
                if (status == 0 && queue == 0) state_ = RkPlaybackState::Finished;
                else if (status == 2 || status == 0) state_ = RkPlaybackState::Paused;
            }
        } catch (const nlohmann::json::exception &) {
            // A malformed status event must not advance the tour.
        }
    }

    RkPlaybackState Get() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return state_;
    }

private:
    mutable std::mutex mutex_;
    RkPlaybackState state_{RkPlaybackState::Waiting};
};

class AudioPlayer
{
public:
    AudioPlayer(AudioBackend backend, double audio_timeout_s, double rpc_timeout_s,
                const volatile std::sig_atomic_t & running)
        : audio_timeout_(audio_timeout_s), rpc_timeout_(std::min(audio_timeout_s, rpc_timeout_s)), running_(running)
    {
        if (backend == AudioBackend::Nx) {
            nx_ = std::make_unique<zv::robot::AudioClient>();
            nx_->Init();
            nx_->SetTimeout(static_cast<float>(audio_timeout_.count()));
        } else {
            rk_ = std::make_unique<zv::robot::AudioRkClient>();
            rk_->Init();
            subscriber_.InitChannel([this](const void * message) {
                status_.Push(*static_cast<const zv::robot::Response_ *>(message));
            }, 64);
        }
    }

    int32_t PlayWavFile(const std::string & path, zv::robot::WavPlaybackResult & result, std::atomic<bool> & playing)
    {
        if (nx_) {
            playing = true;
            const auto code = nx_->PlayWavFile(path, result);
            playing = false;
            return code;
        }

        result = {};
        result.duration_s = -1.0F;  // SpeakStatus has no media duration.
        const auto start = Clock::now();
        const auto deadline = start + audio_timeout_;
        const auto match_deadline = start + rpc_timeout_;
        while (running_ && subscriber_.GetMatchedPublisherCount() == 0 && Clock::now() < match_deadline) {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        if (!running_) return Interrupted(result);
        if (subscriber_.GetMatchedPublisherCount() == 0) {
            result.error_msg = "未匹配 RK 播放状态话题 rt/rpc/audio_rk/response";
            return zv::robot::RPC_ERR_CLIENT_RESPONSE_TOPIC_NOT_MATCHED;
        }
        const double remaining_s = std::min(
            rpc_timeout_.count(), std::chrono::duration<double>(deadline - Clock::now()).count());
        if (remaining_s <= 0.0) {
            result.error_msg = "等待 RK 播放响应超时";
            return zv::robot::RPC_ERR_CLIENT_API_TIMEOUT;
        }

        // Status can arrive before the RPC reply, so arm the subscriber before publishing.
        status_.Reset();
        rk_->SetTimeout(static_cast<float>(remaining_s));
        zv::robot::AudioRkRequestResult reply;
        constexpr uint8_t file_kind = 2;
        const auto code = rk_->PublishRequest(file_kind, path, 100, false, reply);
        if (code != zv::robot::RPC_OK || !reply.success) {
            result.error_msg = reply.message.empty() ? "RK 播放请求提交失败" : reply.message;
            return code == zv::robot::RPC_OK ? zv::robot::RPC_ERR_SERVER_INTERNAL : code;
        }

        while (running_ && Clock::now() < deadline) {
            const auto state = status_.Get();
            playing = state == RkPlaybackState::Playing;
            if (state == RkPlaybackState::Finished) {
                result.success = true;
                return zv::robot::RPC_OK;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        playing = false;
        if (!running_) return Interrupted(result);
        result.error_msg = status_.Get() == RkPlaybackState::Waiting
            ? "RK 请求已提交，未收到播放开始状态"
            : "等待 RK 播放结束超时";
        return zv::robot::RPC_ERR_CLIENT_API_TIMEOUT;
    }

private:
    using Clock = std::chrono::steady_clock;
    std::chrono::duration<double> audio_timeout_, rpc_timeout_;
    const volatile std::sig_atomic_t & running_;
    std::unique_ptr<zv::robot::AudioClient> nx_;
    std::unique_ptr<zv::robot::AudioRkClient> rk_;
    RkPlaybackStatus status_;
    zv::robot::ChannelSubscriber<zv::robot::Response_> subscriber_{"rt/rpc/audio_rk/response"};

    static int32_t Interrupted(zv::robot::WavPlaybackResult & result)
    {
        result.error_msg = "导览已中断";
        return zv::robot::RPC_ERR_UNKNOWN;
    }
};
}  // namespace tour
