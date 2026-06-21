#pragma once

#include <functional>
#include <memory>
#include <string>

namespace fusioncore::transport {

// Abstract message bus interface — decouples fusion logic from DDS transport.
// The default production implementation is DdsMessageBus; tests can use InProcessBus.
template <typename T>
class IPublisher {
public:
    virtual ~IPublisher() = default;
    virtual void publish(const T& sample) = 0;
};

template <typename T>
class ISubscriber {
public:
    using Callback = std::function<void(const T&)>;
    virtual ~ISubscriber() = default;
    virtual void set_callback(Callback cb) = 0;
};

class IMessageBus {
public:
    virtual ~IMessageBus() = default;

    template <typename T>
    std::unique_ptr<IPublisher<T>> create_publisher(const std::string& topic_name);

    template <typename T>
    std::unique_ptr<ISubscriber<T>> create_subscriber(const std::string& topic_name);

    // Non-template virtual methods that implementations override
    virtual void* create_publisher_impl(const std::string& topic_name,
                                        const std::string& type_id) = 0;
    virtual void* create_subscriber_impl(const std::string& topic_name,
                                         const std::string& type_id) = 0;
};

}  // namespace fusioncore::transport
