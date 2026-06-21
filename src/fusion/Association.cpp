#include "Association.hpp"

#include "KalmanFilter.hpp"

#include <algorithm>
#include <limits>

namespace fusioncore::fusion {

Association::Association(double gate_threshold) : gate_threshold_(gate_threshold) {}

Association::Result Association::associate(const std::vector<MeasurementData>& measurements,
                                           const std::vector<KalmanFilter>& tracks) const {
    Result result;

    if (measurements.empty() || tracks.empty()) {
        // All measurements unassigned, all tracks unassigned
        for (size_t i = 0; i < measurements.size(); ++i) {
            result.unassigned_measurements.push_back(i);
        }
        for (size_t i = 0; i < tracks.size(); ++i) {
            result.unassigned_tracks.push_back(i);
        }
        return result;
    }

    // Build cost matrix (Mahalanobis distances)
    const size_t n_meas = measurements.size();
    const size_t n_tracks = tracks.size();
    std::vector<std::vector<double>> cost(n_meas, std::vector<double>(n_tracks));

    for (size_t m = 0; m < n_meas; ++m) {
        for (size_t t = 0; t < n_tracks; ++t) {
            const auto& meas = measurements[m];
            if (meas.has_velocity) {
                cost[m][t] = tracks[t].mahalanobis_position_velocity(
                    meas.x, meas.y, meas.vx, meas.vy, meas.pos_variance, meas.vel_variance);
            } else {
                cost[m][t] = tracks[t].mahalanobis_position(meas.x, meas.y, meas.pos_variance);
            }
        }
    }

    // Greedy nearest-neighbor assignment with gating
    std::vector<bool> meas_assigned(n_meas, false);
    std::vector<bool> track_assigned(n_tracks, false);

    // Find all valid (gated) pairs, sort by distance, assign greedily
    struct Candidate {
        size_t meas_idx;
        size_t track_idx;
        double dist;
    };
    std::vector<Candidate> candidates;
    candidates.reserve(n_meas * n_tracks);

    for (size_t m = 0; m < n_meas; ++m) {
        for (size_t t = 0; t < n_tracks; ++t) {
            if (cost[m][t] <= gate_threshold_) {
                candidates.push_back({m, t, cost[m][t]});
            }
        }
    }

    std::sort(candidates.begin(), candidates.end(),
              [](const Candidate& a, const Candidate& b) { return a.dist < b.dist; });

    for (const auto& c : candidates) {
        if (!meas_assigned[c.meas_idx] && !track_assigned[c.track_idx]) {
            result.assignments.push_back({c.meas_idx, c.track_idx, c.dist});
            meas_assigned[c.meas_idx] = true;
            track_assigned[c.track_idx] = true;
        }
    }

    for (size_t m = 0; m < n_meas; ++m) {
        if (!meas_assigned[m]) result.unassigned_measurements.push_back(m);
    }
    for (size_t t = 0; t < n_tracks; ++t) {
        if (!track_assigned[t]) result.unassigned_tracks.push_back(t);
    }

    return result;
}

}  // namespace fusioncore::fusion
