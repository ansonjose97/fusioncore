#pragma once

#include "KalmanFilter.hpp"

#include <cstdint>
#include <vector>

namespace fusioncore::fusion {

enum class TrackState { TENTATIVE, CONFIRMED, COASTING };

struct Track {
    uint32_t id;
    KalmanFilter filter;
    TrackState state = TrackState::TENTATIVE;
    uint32_t hit_count = 0;       // consecutive measurement associations
    uint32_t miss_count = 0;      // consecutive frames with no association
    uint32_t total_updates = 0;
    uint64_t last_update_ns = 0;
};

// Probabilistic track lifecycle management.
// - Birth: unassigned measurements create TENTATIVE tracks.
// - Confirmation: after N consecutive hits, TENTATIVE -> CONFIRMED.
// - Coasting: unassigned tracks increment miss count, CONFIRMED -> COASTING.
// - Deletion: after M consecutive misses, track is deleted.
class TrackManager {
public:
    struct Config {
        uint32_t confirm_hits = 3;    // hits needed to confirm
        uint32_t delete_misses = 5;   // consecutive misses to delete
        double init_vel_var = 100.0;  // initial velocity variance for new tracks
    };

    explicit TrackManager(Config config = {});

    // Create a new tentative track from an unassigned measurement
    Track& create_track(double x, double y, double vx, double vy, double pos_var, double vel_var,
                        uint64_t timestamp_ns);

    // Mark a track as updated (got a measurement this frame)
    void record_hit(uint32_t track_id);

    // Mark a track as missed (no measurement this frame)
    void record_miss(uint32_t track_id);

    // Apply lifecycle rules: confirm tentative tracks, delete stale tracks
    void update_lifecycle();

    // Predict all tracks forward to a given timestamp
    void predict_all(uint64_t target_ns, double process_noise_q = 1.0);

    const std::vector<Track>& tracks() const { return tracks_; }
    std::vector<Track>& tracks() { return tracks_; }

    size_t active_track_count() const { return tracks_.size(); }

private:
    Config config_;
    uint32_t next_id_ = 1;
    std::vector<Track> tracks_;
};

}  // namespace fusioncore::fusion
