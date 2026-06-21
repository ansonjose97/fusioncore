#include "../pipeline/Pipeline.hpp"
#include "../sensors/LidarSensor.hpp"
#include "../sensors/RadarSensor.hpp"
#include "../sensors/Scenario.hpp"
#include "FusionCore.hpp"

#include <atomic>
#include <csignal>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <thread>

static std::atomic<bool> g_running{true};

void signal_handler(int /*sig*/) { g_running.store(false); }

void print_usage() {
    std::cout << "FusionCore — Real-time Multi-Sensor Data Fusion Pipeline\n\n"
              << "Usage:\n"
              << "  fusioncore run --scenario <name>    Run a fusion scenario\n"
              << "  fusioncore help                     Show this help\n\n"
              << "Scenarios:\n"
              << "  crossing   Two targets on crossing paths (default)\n"
              << "  parallel   Two targets moving in parallel\n"
              << "  single     Single target for validation\n";
}

std::string track_status_str(fusioncore::TrackStatus s) {
    switch (s) {
        case fusioncore::TrackStatus::TENTATIVE: return "TENT";
        case fusioncore::TrackStatus::CONFIRMED: return "CONF";
        case fusioncore::TrackStatus::COASTING:  return "COST";
        default: return "????";
    }
}

int main(int argc, char* argv[]) {
    std::string scenario_name = "crossing";
    bool run_mode = false;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "run") {
            run_mode = true;
        } else if (arg == "--scenario" && i + 1 < argc) {
            scenario_name = argv[++i];
        } else if (arg == "help" || arg == "--help" || arg == "-h") {
            print_usage();
            return 0;
        }
    }

    if (!run_mode) {
        print_usage();
        return 0;
    }

    // Install signal handler for clean shutdown
    std::signal(SIGINT, signal_handler);
#ifdef SIGTERM
    std::signal(SIGTERM, signal_handler);
#endif

    auto scenario = fusioncore::sensors::Scenario::from_name(scenario_name);

    std::cout << "=== FusionCore ===\n"
              << "Scenario: " << scenario.name << " (" << scenario.targets.size()
              << " targets, " << scenario.duration_s << "s)\n"
              << "Press Ctrl+C to stop\n\n";

    // Set up the pipeline
    fusioncore::pipeline::Pipeline::Config pipe_cfg;
    fusioncore::pipeline::Pipeline pipeline(pipe_cfg);

    // Track output callback: print fused tracks to console
    std::atomic<uint64_t> track_count{0};
    pipeline.set_track_output_callback([&](const fusioncore::FusedTrack& t) {
        track_count.fetch_add(1, std::memory_order_relaxed);

        std::ostringstream oss;
        oss << std::fixed << std::setprecision(2);
        oss << "[Track " << std::setw(3) << t.track_id() << "] "
            << track_status_str(t.status()) << " | "
            << "pos=(" << std::setw(8) << t.x() << ", " << std::setw(8) << t.y() << ") | "
            << "vel=(" << std::setw(7) << t.vx() << ", " << std::setw(7) << t.vy() << ") | "
            << "updates=" << t.num_updates() << " | "
            << "cov_diag=(" << std::setw(6) << t.cov_xx() << ", " << std::setw(6) << t.cov_yy()
            << ")";
        std::cout << oss.str() << "\n";
    });

    // Start the fusion pipeline (DDS subscribers + processing threads)
    pipeline.start();

    // Create and run sensor simulators in separate threads
    fusioncore::sensors::LidarSensor lidar(1, scenario, pipeline.bus());
    fusioncore::sensors::RadarSensor radar(2, scenario, pipeline.bus());

    std::thread lidar_thread([&]() { lidar.run(g_running); });
    std::thread radar_thread([&]() { radar.run(g_running); });

    // Wait for scenario to complete or user interrupt
    auto start = std::chrono::steady_clock::now();
    while (g_running.load()) {
        auto elapsed = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - start).count();
        if (elapsed >= scenario.duration_s) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    // Shutdown
    g_running.store(false);
    std::cout << "\nShutting down...\n";

    lidar_thread.join();
    radar_thread.join();

    // Give pipeline a moment to drain remaining data
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    pipeline.stop();

    // Print latency stats
    auto stats = pipeline.fusion_latency_stats();
    std::cout << "\n=== Performance ===\n"
              << "Fusion latency (per measurement):\n"
              << "  Median: " << std::fixed << std::setprecision(1) << stats.median_us << " us\n"
              << "  P99:    " << stats.p99_us << " us\n"
              << "  Samples: " << stats.sample_count << "\n"
              << "  Tracks output: " << track_count.load() << "\n";

    return 0;
}
