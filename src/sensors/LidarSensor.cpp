#include "LidarSensor.hpp"

#include <cmath>

namespace fusioncore::sensors {

LidarSensor::LidarSensor(uint32_t sensor_id, Scenario scenario,
                           transport::DdsMessageBus& bus)
    : SensorBase({sensor_id, 10.0, 1.0, 0.0}, std::move(scenario)) {
    // LiDAR: history depth 5, deadline 150ms
    publisher_ = bus.create_publisher<fusioncore::Measurement>("fc/lidar", 5, 150);
}

void LidarSensor::emit_measurement(uint64_t timestamp_ns, uint32_t sensor_id, double x, double y,
                                    double /*vx*/, double /*vy*/, double pos_var,
                                    double /*vel_var*/, bool /*has_velocity*/) {
    fusioncore::Measurement msg;
    msg.timestamp_ns(timestamp_ns);
    msg.sensor_id(sensor_id);
    msg.sensor_type(fusioncore::SensorType::LIDAR);
    msg.x(x);
    msg.y(y);
    msg.vx(std::nan(""));  // LiDAR has no velocity
    msg.vy(std::nan(""));
    msg.pos_variance(pos_var);
    msg.vel_variance(0.0);

    publisher_->publish(msg);
}

}  // namespace fusioncore::sensors
