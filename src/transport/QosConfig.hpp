#pragma once

#include <dds/dds.hpp>

namespace fusioncore::transport {

// QoS policy presets for sensor fusion domain.
// See docs/DDS_DESIGN.md for rationale on each choice.
struct QosConfig {
    // Sensor measurement topics: RELIABLE, bounded history, deadline enforcement
    static dds::pub::qos::DataWriterQos sensor_writer_qos(
        dds::domain::DomainParticipant& dp, int history_depth, int deadline_ms);

    static dds::sub::qos::DataReaderQos sensor_reader_qos(
        dds::domain::DomainParticipant& dp, int history_depth, int deadline_ms);

    // Fused track output topic: RELIABLE, larger history, latency budget
    static dds::pub::qos::DataWriterQos track_writer_qos(
        dds::domain::DomainParticipant& dp);

    static dds::sub::qos::DataReaderQos track_reader_qos(
        dds::domain::DomainParticipant& dp);
};

}  // namespace fusioncore::transport
