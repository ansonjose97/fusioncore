#include "Pipeline.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>

namespace fusioncore::pipeline {

Pipeline::Pipeline(Config config)
    : config_(config),
      bus_(config.dds_domain_id),
      ingress_queue_(config.queue_capacity),
      sync_queue_(config.queue_capacity),
      output_queue_(config.queue_capacity) {
    engine_ = std::make_unique<fusion::FusionEngine>(config.fusion_config);
}

Pipeline::~Pipeline() { stop(); }

void Pipeline::start() {
    if (running_.load()) return;
    running_.store(true);

    // Create DDS subscribers for both sensor topics
    lidar_sub_ = bus_.create_subscriber<fusioncore::Measurement>("fc/lidar", 5, 150);
    radar_sub_ = bus_.create_subscriber<fusioncore::Measurement>("fc/radar", 10, 75);

    // Create DDS publisher for fused tracks
    track_pub_ = bus_.create_track_publisher<fusioncore::FusedTrack>("fc/tracks");

    // Set up the fusion engine track callback to push to output queue
    engine_->set_track_callback([this](const fusion::FusedTrackOutput& out) {
        fusioncore::FusedTrack track;
        track.track_id(out.track_id);
        track.timestamp_ns(out.timestamp_ns);
        track.x(out.x);
        track.y(out.y);
        track.vx(out.vx);
        track.vy(out.vy);
        track.cov_xx(out.cov_xx);
        track.cov_yy(out.cov_yy);
        track.cov_vxvx(out.cov_vxvx);
        track.cov_vyvy(out.cov_vyvy);
        track.num_updates(out.num_updates);

        fusioncore::TrackStatus dds_status;
        switch (out.status) {
            case fusion::TrackState::TENTATIVE:
                dds_status = fusioncore::TrackStatus::TENTATIVE;
                break;
            case fusion::TrackState::CONFIRMED:
                dds_status = fusioncore::TrackStatus::CONFIRMED;
                break;
            case fusion::TrackState::COASTING:
                dds_status = fusioncore::TrackStatus::COASTING;
                break;
        }
        track.status(dds_status);

        output_queue_.push(std::move(track));
    });

    // Launch pipeline threads
    ingress_thread_ = std::thread(&Pipeline::ingress_loop, this);
    fusion_thread_ = std::thread(&Pipeline::fusion_loop, this);
    output_thread_ = std::thread(&Pipeline::output_loop, this);
}

void Pipeline::stop() {
    if (!running_.exchange(false)) return;

    // Close queues to unblock threads
    ingress_queue_.close();
    sync_queue_.close();
    output_queue_.close();

    if (ingress_thread_.joinable()) ingress_thread_.join();
    if (fusion_thread_.joinable()) fusion_thread_.join();
    if (output_thread_.joinable()) output_thread_.join();

    // Flush remaining data in the fusion engine
    engine_->flush();
}

void Pipeline::ingress_loop() {
    while (running_.load(std::memory_order_relaxed)) {
        // Poll both DDS subscribers
        lidar_sub_->poll();
        radar_sub_->poll();

        // Take all available samples from both readers
        auto lidar_samples = lidar_sub_->reader().take();
        for (const auto& s : lidar_samples) {
            if (s.info().valid()) {
                ingress_queue_.push(s.data());
            }
        }

        auto radar_samples = radar_sub_->reader().take();
        for (const auto& s : radar_samples) {
            if (s.info().valid()) {
                ingress_queue_.push(s.data());
            }
        }

        // Small sleep to avoid busy-spinning
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}

void Pipeline::fusion_loop() {
    while (running_.load(std::memory_order_relaxed)) {
        auto item = ingress_queue_.try_pop(std::chrono::milliseconds(10));
        if (!item) continue;

        const auto& msg = *item;

        auto start = std::chrono::steady_clock::now();

        // Convert DDS message to internal measurement
        fusion::TimestampedMeasurement meas;
        meas.timestamp_ns = msg.timestamp_ns();
        meas.x = msg.x();
        meas.y = msg.y();
        meas.vx = msg.vx();
        meas.vy = msg.vy();
        meas.pos_variance = msg.pos_variance();
        meas.vel_variance = msg.vel_variance();
        meas.has_velocity = (msg.sensor_type() == fusioncore::SensorType::RADAR);
        meas.sensor_id = msg.sensor_id();

        engine_->process_measurement(meas);

        auto end = std::chrono::steady_clock::now();
        double latency_us =
            std::chrono::duration<double, std::micro>(end - start).count();

        {
            std::lock_guard<std::mutex> lock(latency_mutex_);
            fusion_latencies_us_.push_back(latency_us);
        }
    }
}

void Pipeline::output_loop() {
    while (running_.load(std::memory_order_relaxed)) {
        auto item = output_queue_.try_pop(std::chrono::milliseconds(10));
        if (!item) continue;

        // Publish to DDS
        track_pub_->publish(*item);

        // Also call the user callback (e.g., console print)
        if (track_output_cb_) {
            track_output_cb_(*item);
        }
    }
}

LatencyStats Pipeline::fusion_latency_stats() const {
    std::lock_guard<std::mutex> lock(latency_mutex_);
    LatencyStats stats;
    stats.sample_count = fusion_latencies_us_.size();

    if (stats.sample_count == 0) return stats;

    auto sorted = fusion_latencies_us_;
    std::sort(sorted.begin(), sorted.end());

    stats.median_us = sorted[sorted.size() / 2];
    size_t p99_idx = static_cast<size_t>(sorted.size() * 0.99);
    if (p99_idx >= sorted.size()) p99_idx = sorted.size() - 1;
    stats.p99_us = sorted[p99_idx];

    return stats;
}

}  // namespace fusioncore::pipeline
