#pragma once

//#include <iostream>
#include <thread>
#include <utility>
#include <zv/common/dds/dds_entity.hpp>
#include <zv/common/dds/dds_qos.hpp>

using namespace org::eclipse::cyclonedds;

namespace zv::common
{

template <typename MSG>
class DdsTopicChannel
{
public:
    explicit DdsTopicChannel() {}

    ~DdsTopicChannel()
    {
        if (!reader_ && !listener_) {
            return;
        }

        if (listener_) {
            listener_->StopCallbacks();
            listener_->Stop();
        }

        // Keep the reader and its listener alive until Cyclone DDS drains active callbacks.
        auto close_reader = [reader = std::move(reader_), listener = std::move(listener_)]() mutable {
            try {
                if (reader) {
                    reader->close();
                }
            } catch (...) {
                // Match the DDS reader destructor's best-effort cleanup.
            }
            reader.reset();
            listener.reset();
        };
        if (detail::DdsCallbackScope::Active()) {
            std::thread(std::move(close_reader)).detach();
        } else {
            close_reader();
        }
    }

    void SetTopic(const DdsParticipantPtr & participant, const std::string & name, const DdsTopicQos & qos)
    {
        topic_ = std::make_shared<DdsTopic<MSG>>(getRef(participant), name, qos);
    }

    void SetWriter(const DdsPublisherPtr & publisher, const DdsWriterQos & qos)
    {
        writer_ = std::make_shared<DdsWriter<MSG>>(getRef(publisher), getRef(topic_), qos);
        // MicroSleep(UT_DDS_WAIT_MATCHED_TIME_MICRO_SEC);
    }

    void SetReader(const DdsSubscriberPtr & subscriber, const DdsReaderQos & qos, const DdsReaderCallback & cb,
                   int32_t queue_len)
    {
        listener_ = std::make_shared<DdsReaderListener<MSG>>();
        listener_->SetCallback(cb);
        listener_->SetQueue(queue_len);
        // Install the listener during creation: attaching it to an enabled reader
        // can synchronously deliver cached samples while CycloneDDS holds its lock.
        reader_ = std::make_shared<DdsReader<MSG>>(getRef(subscriber), getRef(topic_), qos,
                                                  listener_.get(), listener_->GetStatusMask());
    }

    DdsWriterPtr<MSG> GetWriter() const { return writer_; }

    DdsReaderPtr<MSG> GetReader() const { return reader_; }

    int32_t GetMatchedReaderCount() const
    {
        if (!writer_) {
            return 0;
        }

        return writer_->publication_matched_status().current_count();
    }

    int32_t GetMatchedWriterCount() const
    {
        if (!reader_) {
            return 0;
        }

        return reader_->subscription_matched_status().current_count();
    }

    void Write(const void * message, int64_t waitMicrosec) { Write(*(const MSG *)message, waitMicrosec); }

    void Write(const MSG & message, int64_t waitMicrosec)
    {
        if (waitMicrosec >= ZV_DDS_WAIT_MATCHED_TIME_MIN) {
            int64_t waitTime = (waitMicrosec / 2);
            if (waitTime > ZV_DDS_WAIT_MATCHED_TIME_MAX) {
                waitTime = ZV_DDS_WAIT_MATCHED_TIME_MAX;
            }

            while (waitTime > 0 && writer_->publication_matched_status().current_count() == 0) {
                std::this_thread::sleep_for(std::chrono::microseconds(ZV_DDS_WAIT_MATCHED_TIME_MIN));
                waitTime -= ZV_DDS_WAIT_MATCHED_TIME_MIN;
            }
        }

        writer_->write(message, waitMicrosec);
    }

    int64_t GetLastDataAvailableTime() const
    {
        return listener_ ? listener_->GetLastDataAvailableTime() : 0;
    }

private:
    DdsWriterPtr<MSG> writer_;
    DdsTopicPtr<MSG> topic_;
    DdsReaderPtr<MSG> reader_;
    DdsReaderListenerPtr<MSG> listener_;
};

template <typename MSG>
using DdsTopicChannelPtr = std::shared_ptr<DdsTopicChannel<MSG>>;

}  // namespace zv::common
