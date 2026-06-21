#include "TimeSyncBuffer.hpp"

namespace fusioncore::fusion {

TimeSyncBuffer::TimeSyncBuffer(uint64_t window_ns) : window_ns_(window_ns) {}

std::vector<TimestampedMeasurement> TimeSyncBuffer::insert(TimestampedMeasurement meas) {
    if (meas.timestamp_ns > newest_ts_) {
        newest_ts_ = meas.timestamp_ns;
    }
    buffer_.push(std::move(meas));

    // Emit all measurements whose timestamp is old enough
    std::vector<TimestampedMeasurement> ready;
    uint64_t cutoff = (newest_ts_ > window_ns_) ? (newest_ts_ - window_ns_) : 0;

    while (!buffer_.empty() && buffer_.top().timestamp_ns <= cutoff) {
        ready.push_back(buffer_.top());
        buffer_.pop();
    }

    return ready;
}

std::vector<TimestampedMeasurement> TimeSyncBuffer::flush() {
    std::vector<TimestampedMeasurement> all;
    while (!buffer_.empty()) {
        all.push_back(buffer_.top());
        buffer_.pop();
    }
    return all;
}

}  // namespace fusioncore::fusion
