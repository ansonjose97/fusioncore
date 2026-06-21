#include "RadarSensor.hpp"

namespace fusioncore::sensors {

RadarSensor::RadarSensor(uint32_t sensor_id, Scenario scenario,
                           transport::DdsMessageBus& bus)
    : SensorBase({sensor_id, 20.0, 2.0, 0.5}, std::move(scenario)) {
    // Radar: history depth 10, deadline 75ms
    publisher_ = bus.create_publisher<fusioncore::Measurement>("fc/radar", 10, 75);
}

void RadarSensor::emit_measurement(uint64_t timestamp_ns, uint32_t sensor_id, double x, double y,
                                    double vx, double vy, double pos_var, double vel_var,
                                    bool has_velocity) {
    fusioncore::Measurement msg;
    msg.timestamp_ns(timestamp_ns);
    msg.sensor_id(sensor_id);
    msg.sensor_type(fusioncore::SensorType::RADAR);
    msg.x(x);
    msg.y(y);
    msg.vx(vx);
    msg.vy(vy);
    msg.pos_variance(pos_var);
    msg.vel_variance(vel_var);

    publisher_->publish(msg);
}

}  // namespace fusioncore::sensors
