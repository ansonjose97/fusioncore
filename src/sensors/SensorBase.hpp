#pragma once

#include "Scenario.hpp"

#include <atomic>
#include <cstdint>
#include <functional>
#include <random>
#include <string>

namespace fusioncore::sensors {

// Base class for simulated sensors. Generates noisy measurements from
// ground-truth target trajectories at a configurable rate.
class SensorBase {
public:
    struct Config {
        uint32_t sensor_id = 0;
        double rate_hz = 10.0;
        double pos_noise_std = 1.0;   // meters
        double vel_noise_std = 0.5;   // m/s (radar only)
    };

    SensorBase(Config config, Scenario scenario);
    virtual ~SensorBase() = default;

    // Run the sensor simulation loop (blocking). Call stop() from another thread to exit.
    void run(std::atomic<bool>& running);

    // Override in subclass to emit the measurement (e.g., publish to DDS)
    virtual void emit_measurement(uint64_t timestamp_ns, uint32_t sensor_id, double x, double y,
                                  double vx, double vy, double pos_var, double vel_var,
                                  bool has_velocity) = 0;

    const Config& config() const { return config_; }

protected:
    Config config_;
    Scenario scenario_;
    std::mt19937 rng_;
};

}  // namespace fusioncore::sensors
