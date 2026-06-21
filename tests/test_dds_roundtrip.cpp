#include "../src/transport/DdsMessageBus.hpp"
#include "FusionCore.hpp"

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <thread>

using namespace fusioncore::transport;

TEST(DdsRoundtrip, MeasurementPublishSubscribe) {
    DdsMessageBus bus(42);  // use domain 42 to isolate from other tests

    auto pub = bus.create_publisher<fusioncore::Measurement>("test/meas", 5, 500);
    auto sub = bus.create_subscriber<fusioncore::Measurement>("test/meas", 5, 500);

    std::atomic<bool> received{false};
    fusioncore::Measurement received_msg;

    sub->set_callback([&](const fusioncore::Measurement& msg) {
        received_msg = msg;
        received.store(true);
    });

    // Allow DDS discovery time
    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    // Publish a test measurement
    fusioncore::Measurement msg;
    msg.timestamp_ns(123456789);
    msg.sensor_id(1);
    msg.sensor_type(fusioncore::SensorType::LIDAR);
    msg.x(10.5);
    msg.y(20.3);
    msg.vx(0.0);
    msg.vy(0.0);
    msg.pos_variance(1.0);
    msg.vel_variance(0.0);

    pub->publish(msg);

    // Poll for arrival
    auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!received.load() && std::chrono::steady_clock::now() < deadline) {
        sub->poll();
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    ASSERT_TRUE(received.load()) << "DDS message was not received within 5 seconds";
    EXPECT_EQ(received_msg.timestamp_ns(), 123456789u);
    EXPECT_EQ(received_msg.sensor_id(), 1u);
    EXPECT_EQ(received_msg.sensor_type(), fusioncore::SensorType::LIDAR);
    EXPECT_DOUBLE_EQ(received_msg.x(), 10.5);
    EXPECT_DOUBLE_EQ(received_msg.y(), 20.3);
}

TEST(DdsRoundtrip, FusedTrackPublishSubscribe) {
    DdsMessageBus bus(43);

    auto pub = bus.create_track_publisher<fusioncore::FusedTrack>("test/tracks");
    auto sub = bus.create_track_subscriber<fusioncore::FusedTrack>("test/tracks");

    std::atomic<bool> received{false};
    fusioncore::FusedTrack received_track;

    sub->set_callback([&](const fusioncore::FusedTrack& t) {
        received_track = t;
        received.store(true);
    });

    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    fusioncore::FusedTrack track;
    track.track_id(7);
    track.timestamp_ns(999);
    track.x(1.0);
    track.y(2.0);
    track.vx(3.0);
    track.vy(4.0);
    track.cov_xx(0.1);
    track.cov_yy(0.2);
    track.cov_vxvx(0.3);
    track.cov_vyvy(0.4);
    track.num_updates(5);
    track.status(fusioncore::TrackStatus::CONFIRMED);

    pub->publish(track);

    auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!received.load() && std::chrono::steady_clock::now() < deadline) {
        sub->poll();
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    ASSERT_TRUE(received.load()) << "DDS FusedTrack was not received within 5 seconds";
    EXPECT_EQ(received_track.track_id(), 7u);
    EXPECT_EQ(received_track.status(), fusioncore::TrackStatus::CONFIRMED);
    EXPECT_DOUBLE_EQ(received_track.x(), 1.0);
}
