#pragma once

#include "Association.hpp"
#include "KalmanFilter.hpp"
#include "TimeSyncBuffer.hpp"
#include "TrackManager.hpp"

#include <cstdint>
#include <functional>
#include <vector>

namespace fusioncore::fusion {

// Output track data emitted by the fusion engine
struct FusedTrackOutput {
    uint32_t track_id;
    uint64_t timestamp_ns;
    double x, y, vx, vy;
    double cov_xx, cov_yy, cov_vxvx, cov_vyvy;
    uint32_t num_updates;
    TrackState status;
};

// Orchestrates the full fusion pipeline:
// 1. Buffer incoming measurements in the TimeSyncBuffer
// 2. When measurements are emitted (time-ordered), predict tracks forward
// 3. Associate measurements to tracks (Mahalanobis gating)
// 4. Update assigned tracks, create new tracks for unassigned measurements
// 5. Apply track lifecycle (confirm/coast/delete)
// 6. Emit fused track outputs
class FusionEngine {
public:
    using TrackCallback = std::function<void(const FusedTrackOutput&)>;

    struct Config {
        double gate_threshold = 3.0;
        uint64_t sync_window_ns = 50'000'000;  // 50ms
        double process_noise_q = 1.0;
        TrackManager::Config track_config;
    };

    explicit FusionEngine(Config config = {});

    // Process a single incoming measurement
    void process_measurement(const TimestampedMeasurement& meas);

    // Set callback for fused track output
    void set_track_callback(TrackCallback cb) { track_callback_ = std::move(cb); }

    // Flush remaining buffered measurements (call at shutdown)
    void flush();

    const TrackManager& track_manager() const { return track_mgr_; }

private:
    void process_ready_measurements(std::vector<TimestampedMeasurement>& ready);
    void emit_tracks(uint64_t timestamp_ns);

    Config config_;
    TimeSyncBuffer sync_buffer_;
    Association association_;
    TrackManager track_mgr_;
    TrackCallback track_callback_;
};

}  // namespace fusioncore::fusion
