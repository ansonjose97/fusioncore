#include "BoundedQueue.hpp"

#include <gtest/gtest.h>

#include <thread>
#include <vector>

using namespace fusioncore::pipeline;

TEST(BoundedQueue, PushPopBasic) {
    BoundedQueue<int> q(10);
    EXPECT_TRUE(q.push(42));
    auto val = q.pop();
    ASSERT_TRUE(val.has_value());
    EXPECT_EQ(*val, 42);
}

TEST(BoundedQueue, FIFO) {
    BoundedQueue<int> q(10);
    q.push(1);
    q.push(2);
    q.push(3);

    EXPECT_EQ(*q.pop(), 1);
    EXPECT_EQ(*q.pop(), 2);
    EXPECT_EQ(*q.pop(), 3);
}

TEST(BoundedQueue, CloseUnblocksPop) {
    BoundedQueue<int> q(10);

    std::thread t([&]() {
        auto val = q.pop();
        EXPECT_FALSE(val.has_value());
    });

    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    q.close();
    t.join();
}

TEST(BoundedQueue, CloseUnblocksPush) {
    BoundedQueue<int> q(1);
    q.push(1);  // fill the queue

    std::thread t([&]() {
        bool result = q.push(2);
        EXPECT_FALSE(result);  // should fail because queue is closed
    });

    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    q.close();
    t.join();
}

TEST(BoundedQueue, TryPopTimeout) {
    BoundedQueue<int> q(10);
    auto val = q.try_pop(std::chrono::milliseconds(10));
    EXPECT_FALSE(val.has_value());
}

TEST(BoundedQueue, ConcurrentProducerConsumer) {
    BoundedQueue<int> q(16);
    const int n = 1000;

    std::thread producer([&]() {
        for (int i = 0; i < n; ++i) {
            q.push(i);
        }
        q.close();
    });

    std::vector<int> received;
    std::thread consumer([&]() {
        while (true) {
            auto val = q.pop();
            if (!val) break;
            received.push_back(*val);
        }
    });

    producer.join();
    consumer.join();

    EXPECT_EQ(received.size(), static_cast<size_t>(n));
    for (int i = 0; i < n; ++i) {
        EXPECT_EQ(received[i], i);
    }
}

TEST(BoundedQueue, BackpressureWorks) {
    BoundedQueue<int> q(2);
    q.push(1);
    q.push(2);
    // Queue is full — next push should block

    bool push_completed = false;
    std::thread producer([&]() {
        q.push(3);
        push_completed = true;
    });

    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    EXPECT_FALSE(push_completed);  // should still be blocked

    q.pop();  // free a slot
    producer.join();
    EXPECT_TRUE(push_completed);
}
