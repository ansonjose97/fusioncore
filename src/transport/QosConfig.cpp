#include "QosConfig.hpp"

namespace fusioncore::transport {

dds::pub::qos::DataWriterQos QosConfig::sensor_writer_qos(
    dds::domain::DomainParticipant& /*dp*/, int history_depth, int deadline_ms) {
    dds::pub::qos::DataWriterQos qos;

    // RELIABLE: defence-grade fusion cannot silently drop measurements
    qos << dds::core::policy::Reliability::Reliable(
        dds::core::Duration::from_millisecs(100));

    // KEEP_LAST(N): bounded memory, tuned per sensor rate
    qos << dds::core::policy::History::KeepLast(history_depth);

    // DEADLINE: detect sensor silence — fusion can coast tracks
    qos << dds::core::policy::Deadline(
        dds::core::Duration::from_millisecs(deadline_ms));

    return qos;
}

dds::sub::qos::DataReaderQos QosConfig::sensor_reader_qos(
    dds::domain::DomainParticipant& /*dp*/, int history_depth, int deadline_ms) {
    dds::sub::qos::DataReaderQos qos;

    qos << dds::core::policy::Reliability::Reliable(
        dds::core::Duration::from_millisecs(100));

    qos << dds::core::policy::History::KeepLast(history_depth);

    qos << dds::core::policy::Deadline(
        dds::core::Duration::from_millisecs(deadline_ms));

    return qos;
}

dds::pub::qos::DataWriterQos QosConfig::track_writer_qos(
    dds::domain::DomainParticipant& /*dp*/) {
    dds::pub::qos::DataWriterQos qos;

    qos << dds::core::policy::Reliability::Reliable(
        dds::core::Duration::from_millisecs(100));

    // Larger history for track output — downstream consumers may read in bursts
    qos << dds::core::policy::History::KeepLast(20);

    // Latency budget: allow DDS to batch up to 10ms for lower CPU on consumer side
    qos << dds::core::policy::LatencyBudget(
        dds::core::Duration::from_millisecs(10));

    return qos;
}

dds::sub::qos::DataReaderQos QosConfig::track_reader_qos(
    dds::domain::DomainParticipant& /*dp*/) {
    dds::sub::qos::DataReaderQos qos;

    qos << dds::core::policy::Reliability::Reliable(
        dds::core::Duration::from_millisecs(100));

    qos << dds::core::policy::History::KeepLast(20);

    qos << dds::core::policy::LatencyBudget(
        dds::core::Duration::from_millisecs(10));

    return qos;
}

}  // namespace fusioncore::transport
