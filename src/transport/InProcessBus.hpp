#pragma once

#include "IMessageBus.hpp"

#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

namespace fusioncore::transport {

// In-process message bus for unit testing — no DDS dependency.
// Publishers push to a vector of callbacks registered by subscribers on the same topic.

template <typename T>
class InProcessPublisher;

template <typename T>
class InProcessSubscriber;

class InProcessBus : public IMessageBus {
public:
    InProcessBus() = default;
    ~InProcessBus() override = default;

    template <typename T>
    std::unique_ptr<InProcessPublisher<T>> create_publisher(const std::string& topic_name);

    template <typename T>
    std::unique_ptr<InProcessSubscriber<T>> create_subscriber(const std::string& topic_name);

    // Register a callback for a topic (called by InProcessSubscriber)
    template <typename T>
    void register_callback(const std::string& topic_name, std::function<void(const T&)> cb) {
        std::lock_guard<std::mutex> lock(mutex_);
        auto& cbs = callbacks_<T>[topic_name];
        cbs.push_back(std::move(cb));
    }

    // Deliver a sample to all subscribers on a topic (called by InProcessPublisher)
    template <typename T>
    void deliver(const std::string& topic_name, const T& sample) {
        std::lock_guard<std::mutex> lock(mutex_);
        auto it = callbacks_<T>.find(topic_name);
        if (it != callbacks_<T>.end()) {
            for (auto& cb : it->second) {
                cb(sample);
            }
        }
    }

    void* create_publisher_impl(const std::string&, const std::string&) override {
        return nullptr;
    }
    void* create_subscriber_impl(const std::string&, const std::string&) override {
        return nullptr;
    }

private:
    std::mutex mutex_;

    // Per-type callback maps (C++14 variable template)
    template <typename T>
    static std::unordered_map<std::string, std::vector<std::function<void(const T&)>>> callbacks_;
};

// Static member definition
template <typename T>
std::unordered_map<std::string, std::vector<std::function<void(const T&)>>>
    InProcessBus::callbacks_;

template <typename T>
class InProcessPublisher : public IPublisher<T> {
public:
    InProcessPublisher(InProcessBus& bus, std::string topic_name)
        : bus_(bus), topic_name_(std::move(topic_name)) {}

    void publish(const T& sample) override { bus_.deliver<T>(topic_name_, sample); }

private:
    InProcessBus& bus_;
    std::string topic_name_;
};

template <typename T>
class InProcessSubscriber : public ISubscriber<T> {
public:
    InProcessSubscriber(InProcessBus& bus, std::string topic_name)
        : bus_(bus), topic_name_(std::move(topic_name)) {}

    void set_callback(typename ISubscriber<T>::Callback cb) override {
        bus_.register_callback<T>(topic_name_, std::move(cb));
    }

private:
    InProcessBus& bus_;
    std::string topic_name_;
};

template <typename T>
std::unique_ptr<InProcessPublisher<T>> InProcessBus::create_publisher(
    const std::string& topic_name) {
    return std::make_unique<InProcessPublisher<T>>(*this, topic_name);
}

template <typename T>
std::unique_ptr<InProcessSubscriber<T>> InProcessBus::create_subscriber(
    const std::string& topic_name) {
    return std::make_unique<InProcessSubscriber<T>>(*this, topic_name);
}

}  // namespace fusioncore::transport
