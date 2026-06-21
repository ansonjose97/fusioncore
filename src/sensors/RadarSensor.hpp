#pragma once

#include "SensorBase.hpp"

#include "../transport/DdsMessageBus.hpp"
#include "FusionCore.hpp"  // IDL-generated types

#include <memory>

namespace fusioncore::sensors {

// Simulated radar sensor: 20 Hz, position + velocity measurements, publishes to DDS.
class RadarSensor : public SensorBase {
public:
    RadarSensor(uint32_t sensor_id, Scenario scenario,
                transport::DdsMessageBus& bus);

    void emit_measurement(uint64_t timestamp_ns, uint32_t sensor_id, double x, double y,
                          double vx, double vy, double pos_var, double vel_var,
                          bool has_velocity) override;

private:
    std::unique_ptr<transport::DdsPublisher<fusioncore::Measurement>> publisher_;
};

}  // namespace fusioncore::sensors
