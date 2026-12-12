#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <dds/dds.hpp>
#include <deque>
#include <memory>
#include <mutex>
#include <thread>
#include <zv/common/dds/dds_callback.hpp>

/*
 * dds wait sub/pub matched default time.
 * default 10000 us
 */
#define ZV_DDS_WAIT_MATCHED_TIME_MIN 10000
#define ZV_DDS_WAIT_MATCHED_TIME_MAX 1000000

namespace zv::common
{

using namespace org::eclipse::cyclonedds;

namespace detail
{
// Closing a reader from a DDS callback must not wait for that callback to finish.
class DdsCallbackScope
{
public:
    DdsCallbackScope() { ++depth_; }
    ~DdsCallbackScope() { --depth_; }

    static bool Active() { return depth_ != 0; }

private:
    inline static thread_local unsigned depth_ = 0;
};
}  // namespace detail

template <typename T>
T & getRef(const std::shared_ptr<T> & ptr)
{
    if (!ptr) {
        throw std::runtime_error("Dereferencing null shared_ptr");
    }
    return *ptr;
}

// class DdsParticipant {
// public:
//     using NATIVE_TYPE = dds::domain::DomainParticipant;

// }

// class DdsReaderListener {
// public:
//     explicit

// };

using DdsParticipantPtr = std::shared_ptr<dds::domain::DomainParticipant>;
using DdsPublisherPtr = std::shared_ptr<dds::pub::Publisher>;
using DdsSubscriberPtr = std::shared_ptr<dds::sub::Subscriber>;

template <typename MSG>
using DdsTopic = dds::topic::Topic<MSG>;

template <typename MSG>
using DdsTopicPtr = std::shared_ptr<dds::topic::Topic<MSG>>;

template <typename MSG>
using DdsWriter = dds::pub::DataWriter<MSG>;

template <typename MSG>
using DdsWriterPtr = std::shared_ptr<dds::pub::DataWriter<MSG>>;

template <typename MSG>
using DdsReader = dds::sub::DataReader<MSG>;

template <typename MSG>
using DdsReaderPtr = std::shared_ptr<dds::sub::DataReader<MSG>>;

// template<typename MSG>
// using DdsReaderListener = dds::sub::NoOpDataReaderListener<MSG>;

/*
 * @brief: DdsReaderListener
 */
template <typename MSG>
class DdsReaderListener
    : public virtual dds::sub::NoOpDataReaderListener<MSG>,
      public std::enable_shared_from_this<DdsReaderListener<MSG>>
{
public:
    using NATIVE_TYPE = ::dds::sub::DataReaderListener<MSG>;
    using MSG_PTR = std::shared_ptr<MSG>;

    explicit DdsReaderListener()
        : mMask(::dds::core::status::StatusMask::none()),
          mQuit(false),
          mQueueEnabled(false),
          mLostCount(0) {}

    ~DdsReaderListener() override { Stop(); }

    void SetCallback(const DdsReaderCallback & cb)
    {
        if (cb.HasMessageHandler()) {
            mMask |= ::dds::core::status::StatusMask::data_available();
        }

        mCallbackPtr.reset(new DdsReaderCallback(cb));
    }

    void SetQueue(int32_t len)
    {
        if (mQueueEnabled) {
            return;
        }
        if (len <= 0) {
            len = 64;
        }
        mQueueMax = static_cast<size_t>(len);
        mQueueEnabled = true;
        mDispatcher = std::make_unique<std::thread>([self = this->shared_from_this()]() { self->DispatchLoop(); });
    }

    void Stop()
    {
        if (mQuit.exchange(true)) {
            return;
        }
        {
            std::lock_guard<std::mutex> lk(mMutex);
            mCv.notify_all();
        }
        if (mDispatcher && mDispatcher->joinable()) {
            if (mDispatcher->get_id() == std::this_thread::get_id()) {
                mDispatcher->detach();
            } else {
                mDispatcher->join();
            }
        }
    }

    const ::dds::core::status::StatusMask & GetStatusMask() const { return mMask; }

    void StopCallbacks() { callbacks_enabled_.store(false); }

    // Local monotonic receive time in microseconds. Zero means no valid sample has arrived.
    int64_t GetLastDataAvailableTime() const { return last_data_available_time_.load(std::memory_order_relaxed); }

private:
    void on_data_available(::dds::sub::DataReader<MSG> & reader) override
    {
        detail::DdsCallbackScope callback_scope;
        if (!callbacks_enabled_.load()) {
            return;
        }
        ::dds::sub::LoanedSamples<MSG> samples;
        samples = reader.take();

        if (samples.length() <= 0) {
            return;
        }

        typename ::dds::sub::LoanedSamples<MSG>::const_iterator iter;
        for (iter = samples.begin(); iter < samples.end() && callbacks_enabled_.load(); ++iter) {
            const MSG & m = iter->data();
            if (iter->info().valid()) {
                const auto now = std::chrono::steady_clock::now().time_since_epoch();
                last_data_available_time_.store(std::chrono::duration_cast<std::chrono::microseconds>(now).count(),
                                                std::memory_order_relaxed);

                if (mQueueEnabled) {
                    std::lock_guard<std::mutex> lk(mMutex);
                    if (mQueue.size() >= mQueueMax) {
                        mQueue.pop_front();
                        ++mLostCount;
                    }
                    mQueue.push_back(std::make_shared<MSG>(m));
                    mCv.notify_one();
                } else if (mCallbackPtr) {
                    mCallbackPtr->OnDataAvailable((const void *)&m);
                }
            }
        }
    }

    void DispatchLoop()
    {
        while (true) {
            MSG_PTR msg;
            {
                std::unique_lock<std::mutex> lk(mMutex);
                mCv.wait(lk, [this]() { return mQuit.load() || !mQueue.empty(); });
                if (mQueue.empty()) {
                    if (mQuit.load()) {
                        return;
                    }
                    continue;
                }
                msg = std::move(mQueue.front());
                mQueue.pop_front();
            }
            if (msg && mCallbackPtr) {
                mCallbackPtr->OnDataAvailable(msg.get());
            }
        }
    }

private:
    dds::core::status::StatusMask mMask;

    DdsReaderCallbackPtr mCallbackPtr;
    std::atomic<bool> callbacks_enabled_{true};
    std::atomic<int64_t> last_data_available_time_{0};

    std::atomic<bool> mQuit;
    bool mQueueEnabled;
    size_t mQueueMax{64};
    std::atomic<uint64_t> mLostCount;
    std::mutex mMutex;
    std::condition_variable mCv;
    std::deque<MSG_PTR> mQueue;
    std::unique_ptr<std::thread> mDispatcher;
};

template <typename MSG>
using DdsReaderListenerPtr = std::shared_ptr<DdsReaderListener<MSG>>;

// template <typename MSG>
// class DdsReaderListener : public DataReaderListener {
// public:
//     DdsReaderListener() = default;
//     ~DdsReaderListener() override = default;

//     void SetCallback(const DdsReaderCallback &cb) {
//         if (!cb.HasMessageHandler()) {
//             std::cerr << "Listener Set Callback: invalid hanlder" << std::endl;
//             return;
//         }
//         cb_ = std::make_shared<DdsReaderCallback>(cb);
//     }

//     void on_data_available(DataReader *reader) override {
//         MSG st;
//         SampleInfo info;
//         if (reader->take_next_sample(&st, &info) == ReturnCode_t::RETCODE_OK) {
//             if (info.valid_data) {
//                 cb_->OnDataAvailable(&st);
//             }
//         }
//     }
// };

// template <typename MSG>
// using DdsReaderListenerPtr = std::shared_ptr<DdsReaderListener<MSG>>;
}  // namespace zv::common
