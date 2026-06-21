#include "Association.hpp"
#include "KalmanFilter.hpp"

#include <gtest/gtest.h>

using namespace fusioncore::fusion;

TEST(Association, EmptyMeasurementsAllTracksUnassigned) {
    Association assoc(3.0);
    KalmanFilter kf;
    kf.init(0.0, 0.0, 0.0, 0.0, 1.0, 1.0);

    auto result = assoc.associate({}, {kf});
    EXPECT_TRUE(result.assignments.empty());
    EXPECT_TRUE(result.unassigned_measurements.empty());
    EXPECT_EQ(result.unassigned_tracks.size(), 1u);
}

TEST(Association, EmptyTracksAllMeasurementsUnassigned) {
    Association assoc(3.0);
    MeasurementData m{0.0, 0.0, 0.0, 0.0, 1.0, 1.0, false};

    auto result = assoc.associate({m}, {});
    EXPECT_TRUE(result.assignments.empty());
    EXPECT_EQ(result.unassigned_measurements.size(), 1u);
    EXPECT_TRUE(result.unassigned_tracks.empty());
}

TEST(Association, NearMeasurementAssigns) {
    Association assoc(3.0);
    KalmanFilter kf;
    kf.init(10.0, 20.0, 0.0, 0.0, 1.0, 1.0);

    // Measurement close to the track
    MeasurementData m{10.1, 20.1, 0.0, 0.0, 1.0, 1.0, false};

    auto result = assoc.associate({m}, {kf});
    EXPECT_EQ(result.assignments.size(), 1u);
    EXPECT_EQ(result.assignments[0].measurement_idx, 0u);
    EXPECT_EQ(result.assignments[0].track_idx, 0u);
    EXPECT_TRUE(result.unassigned_measurements.empty());
    EXPECT_TRUE(result.unassigned_tracks.empty());
}

TEST(Association, FarMeasurementGatedOut) {
    Association assoc(3.0);
    KalmanFilter kf;
    kf.init(0.0, 0.0, 0.0, 0.0, 1.0, 1.0);

    // Measurement far away — should be gated out
    MeasurementData m{100.0, 100.0, 0.0, 0.0, 1.0, 1.0, false};

    auto result = assoc.associate({m}, {kf});
    EXPECT_TRUE(result.assignments.empty());
    EXPECT_EQ(result.unassigned_measurements.size(), 1u);
    EXPECT_EQ(result.unassigned_tracks.size(), 1u);
}

TEST(Association, TwoMeasurementsTwoTracks) {
    Association assoc(5.0);

    KalmanFilter kf1, kf2;
    kf1.init(0.0, 0.0, 0.0, 0.0, 1.0, 1.0);
    kf2.init(50.0, 50.0, 0.0, 0.0, 1.0, 1.0);

    MeasurementData m1{0.5, 0.5, 0.0, 0.0, 1.0, 1.0, false};
    MeasurementData m2{49.5, 49.5, 0.0, 0.0, 1.0, 1.0, false};

    auto result = assoc.associate({m1, m2}, {kf1, kf2});
    EXPECT_EQ(result.assignments.size(), 2u);
    EXPECT_TRUE(result.unassigned_measurements.empty());
    EXPECT_TRUE(result.unassigned_tracks.empty());
}

TEST(Association, VelocityMeasurementAssignment) {
    Association assoc(5.0);
    KalmanFilter kf;
    kf.init(10.0, 10.0, 5.0, 5.0, 1.0, 1.0);

    MeasurementData m{10.2, 10.2, 4.8, 5.1, 1.0, 1.0, true};

    auto result = assoc.associate({m}, {kf});
    EXPECT_EQ(result.assignments.size(), 1u);
}
