#pragma once

#include <cstdint>
#include <optional>
#include <vector>

namespace fusioncore::fusion {

class KalmanFilter;

// Measurement-to-track association using Mahalanobis distance gating
// and greedy nearest-neighbor assignment.
struct AssociationResult {
    size_t measurement_idx;
    size_t track_idx;
    double distance;
};

struct MeasurementData {
    double x;
    double y;
    double vx;
    double vy;
    double pos_variance;
    double vel_variance;
    bool has_velocity;
};

class Association {
public:
    // Gate threshold: measurements with Mahalanobis distance > gate are rejected.
    // Default 3.0 corresponds to ~99% confidence interval for chi-squared(2 dof).
    explicit Association(double gate_threshold = 3.0);

    // Associate measurements to tracks. Returns assignment pairs.
    // Unassigned measurements can be used for track initiation.
    // Unassigned tracks should be coasted.
    struct Result {
        std::vector<AssociationResult> assignments;
        std::vector<size_t> unassigned_measurements;
        std::vector<size_t> unassigned_tracks;
    };

    Result associate(const std::vector<MeasurementData>& measurements,
                     const std::vector<KalmanFilter>& tracks) const;

private:
    double gate_threshold_;
};

}  // namespace fusioncore::fusion
