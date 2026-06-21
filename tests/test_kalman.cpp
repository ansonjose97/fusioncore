#include "KalmanFilter.hpp"

#include <gtest/gtest.h>

#include <cmath>

using namespace fusioncore::fusion;

TEST(KalmanFilter, InitSetsState) {
    KalmanFilter kf;
    kf.init(10.0, 20.0, 1.0, 2.0, 1.0, 10.0);
    EXPECT_DOUBLE_EQ(kf.x(), 10.0);
    EXPECT_DOUBLE_EQ(kf.y(), 20.0);
    EXPECT_DOUBLE_EQ(kf.vx(), 1.0);
    EXPECT_DOUBLE_EQ(kf.vy(), 2.0);
}

TEST(KalmanFilter, PredictMovesStateForward) {
    KalmanFilter kf;
    kf.init(0.0, 0.0, 10.0, 5.0, 1.0, 1.0);
    kf.predict(1.0, 0.0);  // dt=1s, zero process noise for exact test
    EXPECT_NEAR(kf.x(), 10.0, 1e-9);
    EXPECT_NEAR(kf.y(), 5.0, 1e-9);
    EXPECT_NEAR(kf.vx(), 10.0, 1e-9);
    EXPECT_NEAR(kf.vy(), 5.0, 1e-9);
}

TEST(KalmanFilter, PredictHalfSecond) {
    KalmanFilter kf;
    kf.init(0.0, 0.0, 4.0, 6.0, 1.0, 1.0);
    kf.predict(0.5, 0.0);
    EXPECT_NEAR(kf.x(), 2.0, 1e-9);
    EXPECT_NEAR(kf.y(), 3.0, 1e-9);
}

TEST(KalmanFilter, UpdatePositionPullsState) {
    KalmanFilter kf;
    kf.init(0.0, 0.0, 0.0, 0.0, 100.0, 100.0);

    // High initial uncertainty, low measurement noise -> state should snap to measurement
    kf.update_position(10.0, 20.0, 1.0);
    EXPECT_NEAR(kf.x(), 10.0, 1.0);
    EXPECT_NEAR(kf.y(), 20.0, 1.0);
}

TEST(KalmanFilter, UpdatePositionVelocity) {
    KalmanFilter kf;
    kf.init(0.0, 0.0, 0.0, 0.0, 100.0, 100.0);

    kf.update_position_velocity(5.0, 10.0, 2.0, 3.0, 1.0, 1.0);
    EXPECT_NEAR(kf.x(), 5.0, 1.0);
    EXPECT_NEAR(kf.y(), 10.0, 1.0);
    EXPECT_NEAR(kf.vx(), 2.0, 1.0);
    EXPECT_NEAR(kf.vy(), 3.0, 1.0);
}

TEST(KalmanFilter, PredictUpdateCycle) {
    // Simulate a target moving at constant velocity
    KalmanFilter kf;
    kf.init(0.0, 0.0, 10.0, 0.0, 1.0, 10.0);

    for (int i = 1; i <= 10; ++i) {
        kf.predict(0.1, 1.0);
        double true_x = 10.0 * (i * 0.1);
        kf.update_position(true_x + 0.1, 0.0, 1.0);  // slight noise
    }

    // After 10 updates, the filter should be close to the true trajectory
    EXPECT_NEAR(kf.x(), 10.0, 2.0);
    EXPECT_NEAR(kf.vx(), 10.0, 3.0);
}

TEST(KalmanFilter, MahalanobisNearMeasurement) {
    KalmanFilter kf;
    kf.init(0.0, 0.0, 0.0, 0.0, 1.0, 1.0);

    // Measurement at the predicted position -> distance should be near 0
    double d = kf.mahalanobis_position(0.0, 0.0, 1.0);
    EXPECT_NEAR(d, 0.0, 1e-6);
}

TEST(KalmanFilter, MahalanobisFarMeasurement) {
    KalmanFilter kf;
    kf.init(0.0, 0.0, 0.0, 0.0, 1.0, 1.0);

    // Measurement 100m away with low noise -> large distance
    double d = kf.mahalanobis_position(100.0, 100.0, 1.0);
    EXPECT_GT(d, 10.0);
}

TEST(KalmanFilter, CovarianceGrowsDuringPredict) {
    KalmanFilter kf;
    kf.init(0.0, 0.0, 0.0, 0.0, 1.0, 1.0);

    double cov_before = kf.covariance()(0, 0);
    kf.predict(1.0, 1.0);
    double cov_after = kf.covariance()(0, 0);

    EXPECT_GT(cov_after, cov_before);
}

TEST(KalmanFilter, CovarianceShrinksDuringUpdate) {
    KalmanFilter kf;
    kf.init(0.0, 0.0, 0.0, 0.0, 100.0, 100.0);
    kf.predict(1.0, 1.0);

    double cov_before = kf.covariance()(0, 0);
    kf.update_position(0.0, 0.0, 1.0);
    double cov_after = kf.covariance()(0, 0);

    EXPECT_LT(cov_after, cov_before);
}
