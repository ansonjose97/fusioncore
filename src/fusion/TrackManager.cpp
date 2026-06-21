#include "TrackManager.hpp"

#include <algorithm>

namespace fusioncore::fusion {

TrackManager::TrackManager(Config config) : config_(config) {}

Track& TrackManager::create_track(double x, double y, double vx, double vy, double pos_var,
                                   double vel_var, uint64_t timestamp_ns) {
    Track t;
    t.id = next_id_++;
    t.filter.init(x, y, vx, vy, pos_var, (vel_var > 0) ? vel_var : config_.init_vel_var);
    t.state = TrackState::TENTATIVE;
    t.hit_count = 1;
    t.miss_count = 0;
    t.total_updates = 1;
    t.last_update_ns = timestamp_ns;

    tracks_.push_back(std::move(t));
    return tracks_.back();
}

void TrackManager::record_hit(uint32_t track_id) {
    for (auto& t : tracks_) {
        if (t.id == track_id) {
            t.hit_count++;
            t.miss_count = 0;
            t.total_updates++;
            break;
        }
    }
}

void TrackManager::record_miss(uint32_t track_id) {
    for (auto& t : tracks_) {
        if (t.id == track_id) {
            t.miss_count++;
            t.hit_count = 0;
            break;
        }
    }
}

void TrackManager::update_lifecycle() {
    for (auto& t : tracks_) {
        // Confirmation: tentative track with enough consecutive hits
        if (t.state == TrackState::TENTATIVE && t.hit_count >= config_.confirm_hits) {
            t.state = TrackState::CONFIRMED;
        }

        // Coasting: confirmed track that missed
        if (t.state == TrackState::CONFIRMED && t.miss_count > 0) {
            t.state = TrackState::COASTING;
        }

        // Recovery: coasting track that gets a hit
        if (t.state == TrackState::COASTING && t.miss_count == 0) {
            t.state = TrackState::CONFIRMED;
        }
    }

    // Deletion: remove tracks with too many consecutive misses
    tracks_.erase(
        std::remove_if(tracks_.begin(), tracks_.end(),
                       [this](const Track& t) { return t.miss_count >= config_.delete_misses; }),
        tracks_.end());
}

void TrackManager::predict_all(uint64_t target_ns, double process_noise_q) {
    for (auto& t : tracks_) {
        if (target_ns > t.last_update_ns) {
            double dt = static_cast<double>(target_ns - t.last_update_ns) * 1e-9;
            t.filter.predict(dt, process_noise_q);
            t.last_update_ns = target_ns;
        }
    }
}

}  // namespace fusioncore::fusion
