# DDS Design

## Overview

FusionCore uses Eclipse CycloneDDS as the publish/subscribe transport. This document covers the topic structure, QoS policies, and design rationale.

## Topic Structure

```
DDS Domain (default: 0)
├── fc/lidar     [Measurement]   LiDAR sensor → Fusion node
├── fc/radar     [Measurement]   Radar sensor → Fusion node
└── fc/tracks    [FusedTrack]    Fusion node → Consumer
```

Each topic carries one of two IDL-defined types. The `fc/` prefix namespaces all FusionCore topics.

## IDL Types

### Measurement
```idl
struct Measurement {
    unsigned long long timestamp_ns;  // Wall-clock nanoseconds
    unsigned long sensor_id;          // Unique sensor identifier
    SensorType sensor_type;           // LIDAR or RADAR
    double x, y;                      // Position (meters)
    double vx, vy;                    // Velocity (m/s), NaN for lidar
    double pos_variance;              // Position measurement noise (m^2)
    double vel_variance;              // Velocity measurement noise (m/s)^2
};
```

### FusedTrack
```idl
struct FusedTrack {
    unsigned long track_id;
    unsigned long long timestamp_ns;
    double x, y, vx, vy;             // Estimated state
    double cov_xx, cov_yy;           // Position covariance diagonal
    double cov_vxvx, cov_vyvy;       // Velocity covariance diagonal
    unsigned long num_updates;
    TrackStatus status;               // TENTATIVE, CONFIRMED, COASTING
};
```

## QoS Policies

### fc/lidar (LiDAR Measurements)

| Policy | Value | Rationale |
|--------|-------|-----------|
| Reliability | RELIABLE | Defence-grade fusion cannot silently drop measurements. Missing data corrupts the track picture. |
| History | KEEP_LAST(5) | LiDAR at 10 Hz: depth 5 = 500ms buffer. Prevents unbounded memory growth while allowing for transient processing delays. |
| Deadline | 150ms | LiDAR cadence is 100ms (10 Hz). A 150ms deadline detects sensor failure with 50% margin. Triggers a deadline-missed callback so the fusion node can coast tracks. |

### fc/radar (Radar Measurements)

| Policy | Value | Rationale |
|--------|-------|-----------|
| Reliability | RELIABLE | Same as LiDAR: no silent drops. |
| History | KEEP_LAST(10) | Radar at 20 Hz: depth 10 = 500ms buffer. Higher rate needs proportionally deeper history. |
| Deadline | 75ms | Radar cadence is 50ms (20 Hz). 75ms deadline = 50% margin for failure detection. |

### fc/tracks (Fused Track Output)

| Policy | Value | Rationale |
|--------|-------|-----------|
| Reliability | RELIABLE | Track output is the system product, must not be lost. |
| History | KEEP_LAST(20) | Larger buffer for downstream consumers that may read in bursts (e.g., a GUI refreshing at 1 Hz). |
| Latency Budget | 10ms | Hints to DDS that batching up to 10ms is acceptable. Trades a small latency increase for lower CPU overhead when the consumer does not need sub-millisecond updates. |

## Why RELIABLE Over BEST_EFFORT

In a defence-grade sensor fusion system, every measurement contributes to the statistical estimate of target state. Dropping measurements:
- Increases estimation error
- Can cause false track deletion (too many "misses")
- Prevents proper Mahalanobis gating (outdated covariance)

The added cost of RELIABLE (ACK/retransmit overhead) is negligible for the data rates involved (30 messages/second total across all sensors).

## DDS Discovery

CycloneDDS uses the DDSI-RTPS protocol for participant discovery. In the default configuration (domain 0, multicast on loopback), discovery takes 100-500ms. The pipeline accounts for this by sleeping briefly after creating subscribers before publishing.

For multi-machine deployments, a CycloneDDS XML configuration file can specify unicast peer addresses. This is not needed for the single-machine demo.

## Transport Abstraction

The `IMessageBus` interface decouples the fusion and pipeline layers from DDS:

```cpp
class IMessageBus {
    virtual void* create_publisher_impl(...) = 0;
    virtual void* create_subscriber_impl(...) = 0;
};
```

Production: `DdsMessageBus` -- full CycloneDDS with typed publishers/subscribers.
Testing: `InProcessBus` -- synchronous in-memory delivery, no DDS overhead.

This allows unit tests for fusion algorithms to run without DDS infrastructure, while the DDS round-trip integration test validates the real transport path separately.
