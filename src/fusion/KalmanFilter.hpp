#pragma once

#include <Eigen/Dense>

namespace fusioncore::fusion {

// Constant-velocity Kalman filter for 2D tracking.
// State vector: [x, y, vx, vy]^T (position + velocity)
// Measurement: either [x, y] (lidar) or [x, y, vx, vy] (radar)
class KalmanFilter {
public:
    using StateVec = Eigen::Vector4d;
    using StateMat = Eigen::Matrix4d;
    using Meas2Vec = Eigen::Vector2d;
    using Meas4Vec = Eigen::Vector4d;

    KalmanFilter();

    // Initialize state from a first measurement
    void init(double x, double y, double vx, double vy, double pos_var, double vel_var);

    // Predict state forward by dt seconds
    void predict(double dt, double process_noise_q = 1.0);

    // Update with position-only measurement (lidar): z = [x, y]
    void update_position(double z_x, double z_y, double pos_var);

    // Update with position+velocity measurement (radar): z = [x, y, vx, vy]
    void update_position_velocity(double z_x, double z_y, double z_vx, double z_vy,
                                  double pos_var, double vel_var);

    // Compute Mahalanobis distance for a position-only measurement
    double mahalanobis_position(double z_x, double z_y, double pos_var) const;

    // Compute Mahalanobis distance for a position+velocity measurement
    double mahalanobis_position_velocity(double z_x, double z_y, double z_vx, double z_vy,
                                         double pos_var, double vel_var) const;

    const StateVec& state() const { return x_; }
    const StateMat& covariance() const { return P_; }

    double x() const { return x_(0); }
    double y() const { return x_(1); }
    double vx() const { return x_(2); }
    double vy() const { return x_(3); }

private:
    StateVec x_;  // State estimate
    StateMat P_;  // Error covariance
    bool initialized_ = false;
};

}  // namespace fusioncore::fusion
