#include "SensorBase.hpp"

#include <chrono>
#include <thread>

namespace fusioncore::sensors {

SensorBase::SensorBase(Config config, Scenario scenario)
    : config_(config), scenario_(std::move(scenario)), rng_(config.sensor_id) {}

void SensorBase::run(std::atomic<bool>& running) {
    const auto interval =
        std::chrono::microseconds(static_cast<int64_t>(1'000'000.0 / config_.rate_hz));

    auto sim_start = std::chrono::steady_clock::now();
    auto next_tick = sim_start;

    std::normal_distribution<double> pos_noise(0.0, config_.pos_noise_std);
    std::normal_distribution<double> vel_noise(0.0, config_.vel_noise_std);

    bool has_velocity = (config_.vel_noise_std > 0);

    while (running.load(std::memory_order_relaxed)) {
        auto now = std::chrono::steady_clock::now();
        double t = std::chrono::duration<double>(now - sim_start).count();

        if (t > scenario_.duration_s) break;

        auto wall_ns = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count());

        // Generate a measurement for each target
        for (const auto& target : scenario_.targets) {
            double true_x = target.x(t);
            double true_y = target.y(t);

            double meas_x = true_x + pos_noise(rng_);
            double meas_y = true_y + pos_noise(rng_);

            double meas_vx = has_velocity ? (target.vel_x + vel_noise(rng_)) : 0.0;
            double meas_vy = has_velocity ? (target.vel_y + vel_noise(rng_)) : 0.0;

            double pos_var = config_.pos_noise_std * config_.pos_noise_std;
            double vel_var = config_.vel_noise_std * config_.vel_noise_std;

            emit_measurement(wall_ns, config_.sensor_id, meas_x, meas_y, meas_vx, meas_vy,
                             pos_var, vel_var, has_velocity);
        }

        next_tick += interval;
        std::this_thread::sleep_until(next_tick);
    }
}

}  // namespace fusioncore::sensors
