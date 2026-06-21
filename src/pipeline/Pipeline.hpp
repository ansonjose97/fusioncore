#pragma once

#include "BoundedQueue.hpp"
#include "PipelineStage.hpp"

#include "../fusion/FusionEngine.hpp"
#include "../fusion/TimeSyncBuffer.hpp"
#include "../transport/DdsMessageBus.hpp"
#include "FusionCore.hpp"

#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <thread>
#include <vector>

namespace fusioncore::pipeline {

// Latency statistics collected during pipeline operation
struct LatencyStats {
    double median_us = 0;
    double p99_us = 0;
    uint64_t sample_count = 0;
};

// Full multithreaded fusion pipeline:
//   DDS Ingress → TimeSyncStage → FusionStage → OutputStage (DDS publish)
class Pipeline {
public:
    struct Config {
        size_t queue_capacity = 256;
        fusion::FusionEngine::Config fusion_config;
        uint32_t dds_domain_id = 0;
    };

    explicit Pipeline(Config config = {});
    ~Pipeline();

    // Start all pipeline threads and DDS subscribers
    void start();

    // Stop all threads and clean up (also called by SIGINT handler)
    void stop();

    // Set a callback for tracks output (e.g., print to console)
    using TrackOutputCallback = std::function<void(const fusioncore::FusedTrack&)>;
    void set_track_output_callback(TrackOutputCallback cb) {
        track_output_cb_ = std::move(cb);
    }

    bool is_running() const { return running_.load(std::memory_order_relaxed); }

    LatencyStats fusion_latency_stats() const;

    transport::DdsMessageBus& bus() { return bus_; }

private:
    void ingress_loop();
    void fusion_loop();
    void output_loop();

    Config config_;
    std::atomic<bool> running_{false};

    transport::DdsMessageBus bus_;

    // DDS subscribers for sensor data
    std::unique_ptr<transport::DdsSubscriber<fusioncore::Measurement>> lidar_sub_;
    std::unique_ptr<transport::DdsSubscriber<fusioncore::Measurement>> radar_sub_;

    // DDS publisher for fused tracks
    std::unique_ptr<transport::DdsPublisher<fusioncore::FusedTrack>> track_pub_;

    // Inter-stage queues
    BoundedQueue<fusioncore::Measurement> ingress_queue_;
    BoundedQueue<fusion::TimestampedMeasurement> sync_queue_;
    BoundedQueue<fusioncore::FusedTrack> output_queue_;

    // Fusion engine
    std::unique_ptr<fusion::FusionEngine> engine_;

    // Threads
    std::thread ingress_thread_;
    std::thread fusion_thread_;
    std::thread output_thread_;

    TrackOutputCallback track_output_cb_;

    // Latency tracking
    mutable std::mutex latency_mutex_;
    std::vector<double> fusion_latencies_us_;
};

}  // namespace fusioncore::pipeline
