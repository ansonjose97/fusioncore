#pragma once

#include "IMessageBus.hpp"
#include "QosConfig.hpp"

#include <dds/dds.hpp>

#include <atomic>
#include <mutex>
#include <string>
#include <unordered_map>

namespace fusioncore::transport {

// CycloneDDS-backed publisher. Publishes samples to a named DDS topic.
template <typename T>
class DdsPublisher : public IPublisher<T> {
public:
    DdsPublisher(dds::domain::DomainParticipant& dp, const std::string& topic_name,
                 const dds::pub::qos::DataWriterQos& qos)
        : topic_(dp, topic_name), publisher_(dp), writer_(publisher_, topic_, qos) {}

    void publish(const T& sample) override { writer_.write(sample); }

private:
    dds::topic::Topic<T> topic_;
    dds::pub::Publisher publisher_;
    dds::pub::DataWriter<T> writer_;
};

// CycloneDDS-backed subscriber. Invokes a callback on each received sample.
template <typename T>
class DdsSubscriber : public ISubscriber<T> {
public:
    DdsSubscriber(dds::domain::DomainParticipant& dp, const std::string& topic_name,
                  const dds::sub::qos::DataReaderQos& qos)
        : topic_(dp, topic_name), subscriber_(dp), reader_(subscriber_, topic_, qos) {}

    void set_callback(typename ISubscriber<T>::Callback cb) override {
        callback_ = std::move(cb);
        // Use a WaitSet-less polling approach via listener
        // We'll use take() in a polling loop driven by the pipeline thread
    }

    // Called by the pipeline ingress thread to poll for new data
    void poll() {
        auto samples = reader_.take();
        for (const auto& sample : samples) {
            if (sample.info().valid() && callback_) {
                callback_(sample.data());
            }
        }
    }

    dds::sub::DataReader<T>& reader() { return reader_; }

private:
    dds::topic::Topic<T> topic_;
    dds::sub::Subscriber subscriber_;
    dds::sub::DataReader<T> reader_;
    typename ISubscriber<T>::Callback callback_;
};

// Production message bus backed by Eclipse CycloneDDS.
class DdsMessageBus : public IMessageBus {
public:
    explicit DdsMessageBus(uint32_t domain_id = 0);
    ~DdsMessageBus() override = default;

    dds::domain::DomainParticipant& participant() { return dp_; }

    // Create a typed publisher for a named topic with sensor QoS defaults
    template <typename T>
    std::unique_ptr<DdsPublisher<T>> create_publisher(const std::string& topic_name,
                                                       int history_depth = 5,
                                                       int deadline_ms = 150) {
        auto qos = QosConfig::sensor_writer_qos(dp_, history_depth, deadline_ms);
        return std::make_unique<DdsPublisher<T>>(dp_, topic_name, qos);
    }

    // Create a typed publisher with explicit QoS
    template <typename T>
    std::unique_ptr<DdsPublisher<T>> create_publisher(
        const std::string& topic_name, const dds::pub::qos::DataWriterQos& qos) {
        return std::make_unique<DdsPublisher<T>>(dp_, topic_name, qos);
    }

    // Create a typed subscriber for a named topic with sensor QoS defaults
    template <typename T>
    std::unique_ptr<DdsSubscriber<T>> create_subscriber(const std::string& topic_name,
                                                         int history_depth = 5,
                                                         int deadline_ms = 150) {
        auto qos = QosConfig::sensor_reader_qos(dp_, history_depth, deadline_ms);
        return std::make_unique<DdsSubscriber<T>>(dp_, topic_name, qos);
    }

    // Create a typed subscriber with explicit QoS
    template <typename T>
    std::unique_ptr<DdsSubscriber<T>> create_subscriber(
        const std::string& topic_name, const dds::sub::qos::DataReaderQos& qos) {
        return std::make_unique<DdsSubscriber<T>>(dp_, topic_name, qos);
    }

    // Track output publisher/subscriber with track-specific QoS
    template <typename T>
    std::unique_ptr<DdsPublisher<T>> create_track_publisher(const std::string& topic_name) {
        auto qos = QosConfig::track_writer_qos(dp_);
        return std::make_unique<DdsPublisher<T>>(dp_, topic_name, qos);
    }

    template <typename T>
    std::unique_ptr<DdsSubscriber<T>> create_track_subscriber(const std::string& topic_name) {
        auto qos = QosConfig::track_reader_qos(dp_);
        return std::make_unique<DdsSubscriber<T>>(dp_, topic_name, qos);
    }

    // IMessageBus interface (type-erased) — not used in production,
    // kept for interface compliance
    void* create_publisher_impl(const std::string& topic_name,
                                const std::string& type_id) override;
    void* create_subscriber_impl(const std::string& topic_name,
                                 const std::string& type_id) override;

private:
    dds::domain::DomainParticipant dp_;
};

}  // namespace fusioncore::transport
