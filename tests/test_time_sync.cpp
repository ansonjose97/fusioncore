#include "TimeSyncBuffer.hpp"

#include <gtest/gtest.h>

using namespace fusioncore::fusion;

static TimestampedMeasurement make_meas(uint64_t ts) {
    return {ts, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, false, 0};
}

TEST(TimeSyncBuffer, InOrderEmission) {
    TimeSyncBuffer buf(100);  // 100ns window

    auto r1 = buf.insert(make_meas(50));
    EXPECT_TRUE(r1.empty());  // nothing old enough yet

    auto r2 = buf.insert(make_meas(200));
    // Now cutoff = 200 - 100 = 100, so ts=50 should be emitted
    EXPECT_EQ(r2.size(), 1u);
    EXPECT_EQ(r2[0].timestamp_ns, 50u);
}

TEST(TimeSyncBuffer, OutOfOrderReordering) {
    TimeSyncBuffer buf(100);

    // Accumulate all ready items across inserts
    std::vector<TimestampedMeasurement> all_ready;
    auto r1 = buf.insert(make_meas(300));
    all_ready.insert(all_ready.end(), r1.begin(), r1.end());
    auto r2 = buf.insert(make_meas(100));  // arrives late
    all_ready.insert(all_ready.end(), r2.begin(), r2.end());
    auto r3 = buf.insert(make_meas(200));  // arrives late
    all_ready.insert(all_ready.end(), r3.begin(), r3.end());

    // Insert something far enough ahead to flush everything old
    auto r4 = buf.insert(make_meas(500));
    all_ready.insert(all_ready.end(), r4.begin(), r4.end());

    // Should get ts=100, 200, 300 in order
    ASSERT_EQ(all_ready.size(), 3u);
    EXPECT_EQ(all_ready[0].timestamp_ns, 100u);
    EXPECT_EQ(all_ready[1].timestamp_ns, 200u);
    EXPECT_EQ(all_ready[2].timestamp_ns, 300u);
}

TEST(TimeSyncBuffer, FlushEmitsAll) {
    TimeSyncBuffer buf(1'000'000);  // large window

    buf.insert(make_meas(100));
    buf.insert(make_meas(200));
    buf.insert(make_meas(150));

    auto flushed = buf.flush();
    ASSERT_EQ(flushed.size(), 3u);
    // Should be in timestamp order
    EXPECT_EQ(flushed[0].timestamp_ns, 100u);
    EXPECT_EQ(flushed[1].timestamp_ns, 150u);
    EXPECT_EQ(flushed[2].timestamp_ns, 200u);
}

TEST(TimeSyncBuffer, EmptyBufferFlush) {
    TimeSyncBuffer buf;
    auto flushed = buf.flush();
    EXPECT_TRUE(flushed.empty());
}

TEST(TimeSyncBuffer, WindowRespected) {
    TimeSyncBuffer buf(50);

    buf.insert(make_meas(10));
    buf.insert(make_meas(20));
    auto ready = buf.insert(make_meas(30));

    // cutoff = 30 - 50 = 0 (underflow clamped to 0)
    // No measurement has ts <= 0, so nothing emitted
    EXPECT_TRUE(ready.empty());
    EXPECT_EQ(buf.buffered_count(), 3u);
}
