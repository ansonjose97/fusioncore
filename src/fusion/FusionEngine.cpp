#include "FusionEngine.hpp"

#include <cmath>

namespace fusioncore::fusion {

FusionEngine::FusionEngine(Config config)
    : config_(config),
      sync_buffer_(config.sync_window_ns),
      association_(config.gate_threshold),
      track_mgr_(config.track_config) {}

void FusionEngine::process_measurement(const TimestampedMeasurement& meas) {
    auto ready = sync_buffer_.insert(meas);
    if (!ready.empty()) {
        process_ready_measurements(ready);
    }
}

void FusionEngine::flush() {
    auto remaining = sync_buffer_.flush();
    if (!remaining.empty()) {
        process_ready_measurements(remaining);
    }
}

void FusionEngine::process_ready_measurements(std::vector<TimestampedMeasurement>& ready) {
    if (ready.empty()) return;

    // Use the newest timestamp in this batch as the frame reference
    uint64_t frame_ts = ready.back().timestamp_ns;

    // Predict all existing tracks forward to the frame time
    track_mgr_.predict_all(frame_ts, config_.process_noise_q);

    // Build measurement data for association
    std::vector<MeasurementData> meas_data;
    meas_data.reserve(ready.size());
    for (const auto& m : ready) {
        meas_data.push_back({m.x, m.y, m.vx, m.vy, m.pos_variance, m.vel_variance,
                             m.has_velocity});
    }

    // Extract current track filters for association
    std::vector<KalmanFilter> filters;
    filters.reserve(track_mgr_.tracks().size());
    for (const auto& t : track_mgr_.tracks()) {
        filters.push_back(t.filter);
    }

    // Associate measurements to tracks
    auto assoc_result = association_.associate(meas_data, filters);

    // Update assigned tracks
    for (const auto& assignment : assoc_result.assignments) {
        const auto& m = ready[assignment.measurement_idx];
        auto& track = track_mgr_.tracks()[assignment.track_idx];

        if (m.has_velocity) {
            track.filter.update_position_velocity(m.x, m.y, m.vx, m.vy, m.pos_variance,
                                                   m.vel_variance);
        } else {
            track.filter.update_position(m.x, m.y, m.pos_variance);
        }
        track.last_update_ns = frame_ts;
        track_mgr_.record_hit(track.id);
    }

    // Record misses for unassigned tracks
    for (size_t t_idx : assoc_result.unassigned_tracks) {
        track_mgr_.record_miss(track_mgr_.tracks()[t_idx].id);
    }

    // Create new tentative tracks for unassigned measurements
    for (size_t m_idx : assoc_result.unassigned_measurements) {
        const auto& m = ready[m_idx];
        double vx = m.has_velocity ? m.vx : 0.0;
        double vy = m.has_velocity ? m.vy : 0.0;
        double vel_var = m.has_velocity ? m.vel_variance : config_.track_config.init_vel_var;
        track_mgr_.create_track(m.x, m.y, vx, vy, m.pos_variance, vel_var, frame_ts);
    }

    // Apply lifecycle rules
    track_mgr_.update_lifecycle();

    // Emit current track picture
    emit_tracks(frame_ts);
}

void FusionEngine::emit_tracks(uint64_t timestamp_ns) {
    if (!track_callback_) return;

    for (const auto& t : track_mgr_.tracks()) {
        FusedTrackOutput out;
        out.track_id = t.id;
        out.timestamp_ns = timestamp_ns;
        out.x = t.filter.x();
        out.y = t.filter.y();
        out.vx = t.filter.vx();
        out.vy = t.filter.vy();
        out.cov_xx = t.filter.covariance()(0, 0);
        out.cov_yy = t.filter.covariance()(1, 1);
        out.cov_vxvx = t.filter.covariance()(2, 2);
        out.cov_vyvy = t.filter.covariance()(3, 3);
        out.num_updates = t.total_updates;
        out.status = t.state;

        track_callback_(out);
    }
}

}  // namespace fusioncore::fusion
