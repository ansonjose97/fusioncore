#include "KalmanFilter.hpp"

#include <cmath>

namespace fusioncore::fusion {

KalmanFilter::KalmanFilter() : x_(StateVec::Zero()), P_(StateMat::Identity()) {}

void KalmanFilter::init(double x, double y, double vx, double vy, double pos_var,
                         double vel_var) {
    x_ << x, y, vx, vy;

    P_ = StateMat::Zero();
    P_(0, 0) = pos_var;
    P_(1, 1) = pos_var;
    P_(2, 2) = vel_var;
    P_(3, 3) = vel_var;

    initialized_ = true;
}

void KalmanFilter::predict(double dt, double process_noise_q) {
    // State transition: constant velocity model
    // F = [1 0 dt 0 ]
    //     [0 1 0  dt]
    //     [0 0 1  0 ]
    //     [0 0 0  1 ]
    StateMat F = StateMat::Identity();
    F(0, 2) = dt;
    F(1, 3) = dt;

    // Process noise: continuous white noise acceleration model
    // Q = q * [dt^3/3  0      dt^2/2  0     ]
    //         [0       dt^3/3 0       dt^2/2 ]
    //         [dt^2/2  0      dt      0      ]
    //         [0       dt^2/2 0       dt     ]
    double dt2 = dt * dt;
    double dt3 = dt2 * dt;

    StateMat Q = StateMat::Zero();
    Q(0, 0) = dt3 / 3.0;
    Q(1, 1) = dt3 / 3.0;
    Q(2, 2) = dt;
    Q(3, 3) = dt;
    Q(0, 2) = dt2 / 2.0;
    Q(2, 0) = dt2 / 2.0;
    Q(1, 3) = dt2 / 2.0;
    Q(3, 1) = dt2 / 2.0;
    Q *= process_noise_q;

    x_ = F * x_;
    P_ = F * P_ * F.transpose() + Q;
}

void KalmanFilter::update_position(double z_x, double z_y, double pos_var) {
    // H = [1 0 0 0]
    //     [0 1 0 0]
    Eigen::Matrix<double, 2, 4> H = Eigen::Matrix<double, 2, 4>::Zero();
    H(0, 0) = 1.0;
    H(1, 1) = 1.0;

    Meas2Vec z;
    z << z_x, z_y;

    Eigen::Matrix2d R = Eigen::Matrix2d::Identity() * pos_var;

    // Innovation
    Meas2Vec y = z - H * x_;

    // Innovation covariance
    Eigen::Matrix2d S = H * P_ * H.transpose() + R;

    // Kalman gain
    Eigen::Matrix<double, 4, 2> K = P_ * H.transpose() * S.inverse();

    x_ = x_ + K * y;
    P_ = (StateMat::Identity() - K * H) * P_;

    // Joseph form for numerical stability
    StateMat I_KH = StateMat::Identity() - K * H;
    P_ = I_KH * P_ * I_KH.transpose() + K * R * K.transpose();
}

void KalmanFilter::update_position_velocity(double z_x, double z_y, double z_vx, double z_vy,
                                              double pos_var, double vel_var) {
    // H = I(4x4) — full state observation
    StateMat H = StateMat::Identity();

    Meas4Vec z;
    z << z_x, z_y, z_vx, z_vy;

    StateMat R = StateMat::Zero();
    R(0, 0) = pos_var;
    R(1, 1) = pos_var;
    R(2, 2) = vel_var;
    R(3, 3) = vel_var;

    Meas4Vec y = z - H * x_;
    StateMat S = H * P_ * H.transpose() + R;
    StateMat K = P_ * H.transpose() * S.inverse();

    x_ = x_ + K * y;

    // Joseph form
    StateMat I_KH = StateMat::Identity() - K * H;
    P_ = I_KH * P_ * I_KH.transpose() + K * R * K.transpose();
}

double KalmanFilter::mahalanobis_position(double z_x, double z_y, double pos_var) const {
    Eigen::Matrix<double, 2, 4> H = Eigen::Matrix<double, 2, 4>::Zero();
    H(0, 0) = 1.0;
    H(1, 1) = 1.0;

    Meas2Vec z;
    z << z_x, z_y;

    Meas2Vec innovation = z - H * x_;
    Eigen::Matrix2d R = Eigen::Matrix2d::Identity() * pos_var;
    Eigen::Matrix2d S = H * P_ * H.transpose() + R;

    return std::sqrt(innovation.transpose() * S.inverse() * innovation);
}

double KalmanFilter::mahalanobis_position_velocity(double z_x, double z_y, double z_vx,
                                                     double z_vy, double pos_var,
                                                     double vel_var) const {
    StateMat H = StateMat::Identity();

    Meas4Vec z;
    z << z_x, z_y, z_vx, z_vy;

    Meas4Vec innovation = z - H * x_;
    StateMat R = StateMat::Zero();
    R(0, 0) = pos_var;
    R(1, 1) = pos_var;
    R(2, 2) = vel_var;
    R(3, 3) = vel_var;

    StateMat S = H * P_ * H.transpose() + R;

    return std::sqrt(innovation.transpose() * S.inverse() * innovation);
}

}  // namespace fusioncore::fusion
