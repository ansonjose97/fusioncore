#pragma once

#include <cstdint>
#include <functional>
#include <queue>
#include <vector>

namespace fusioncore::fusion {

// Reorder buffer that accumulates out-of-order measurements and emits them
// in timestamp order once we're confident no older measurements will arrive.
// Uses a fixed latency window: measurements older than (newest - window) are flushed.
struct TimestampedMeasurement {
    uint64_t timestamp_ns;
    double x;
    double y;
    double vx;
    double vy;
    double pos_variance;
    double vel_variance;
    bool has_velocity;
    uint32_t sensor_id;
};

class TimeSyncBuffer {
public:
    // window_ns: how long to wait for out-of-order arrivals (default 50ms)
    explicit TimeSyncBuffer(uint64_t window_ns = 50'000'000);

    // Insert a measurement. Returns measurements that are now ready to emit
    // (their timestamps are older than newest - window).
    std::vector<TimestampedMeasurement> insert(TimestampedMeasurement meas);

    // Flush all remaining buffered measurements (call at shutdown)
    std::vector<TimestampedMeasurement> flush();

    size_t buffered_count() const { return buffer_.size(); }

private:
    uint64_t window_ns_;
    uint64_t newest_ts_ = 0;

    // Min-heap ordered by timestamp
    struct TsCompare {
        bool operator()(const TimestampedMeasurement& a,
                        const TimestampedMeasurement& b) const {
            return a.timestamp_ns > b.timestamp_ns;  // min-heap
        }
    };

    std::priority_queue<TimestampedMeasurement, std::vector<TimestampedMeasurement>, TsCompare>
        buffer_;
};

}  // namespace fusioncore::fusion
