#include "DdsMessageBus.hpp"

namespace fusioncore::transport {

DdsMessageBus::DdsMessageBus(uint32_t domain_id)
    : dp_(domain_id) {}

void* DdsMessageBus::create_publisher_impl(const std::string& /*topic_name*/,
                                            const std::string& /*type_id*/) {
    // Type-erased path is not used in production — callers use the typed template methods.
    return nullptr;
}

void* DdsMessageBus::create_subscriber_impl(const std::string& /*topic_name*/,
                                             const std::string& /*type_id*/) {
    return nullptr;
}

}  // namespace fusioncore::transport
