# Performance

## Measurement Methodology

FusionCore measures end-to-end fusion latency at two granularities:

### Per-Measurement Fusion Latency
Measured inside the fusion thread: from the moment a measurement is popped off the ingress queue to the moment fused track outputs are pushed to the output queue. This captures:
- Time-sync buffer insertion
- Kalman filter prediction
- Mahalanobis gating and association
- Kalman filter update
- Track lifecycle management

### DDS Transport Latency
Not directly measured in the pipeline (would require synchronized clocks between publisher and subscriber processes). For single-machine deployments via shared memory, CycloneDDS transport latency is typically under 100 microseconds.

## Expected Performance Characteristics

### Fusion Latency (Single Measurement)
With 2 targets and around 5 active tracks:
- **Median**: 5-20 microseconds (Eigen4x4 operations are extremely fast)
- **P99**: 50-100 microseconds (occasional cache misses, OS scheduling jitter)

### Throughput
- Combined sensor rate: 10 Hz (LiDAR) + 20 Hz (radar) = 30 measurements/second
- Each measurement generates detections for each target, so effective input rate = 30 * N_targets
- For 2 targets: 60 measurements/second, well within single-thread capacity

### Memory
- BoundedQueue capacity: 256 items per queue, 3 queues
- Track storage: linear in active track count (typically under 20)
- TimeSyncBuffer: bounded by reorder window (50ms at 60 msg/s = around 3 buffered)

## Bottleneck Analysis

1. **DDS polling interval** (1ms): Sets the floor for ingress latency. Could be reduced but increases CPU usage.
2. **TimeSyncBuffer window** (50ms): Adds 50ms of latency to ensure correct ordering. This is the dominant latency source by design.
3. **Kalman math**: Negligible. 4x4 matrix operations complete in nanoseconds with Eigen.
4. **Association**: O(n*m*log(n*m)) for n measurements and m tracks. With small n and m, this is effectively constant time.

## Optimization Opportunities

- **Adaptive sync window**: Reduce the reorder window when sensors are delivering in-order, increase when jitter is detected.
- **Batch processing**: Group measurements by frame time and process them as a batch rather than one-by-one.
- **Lock-free queues**: Replace `BoundedQueue` (mutex + condvar) with a lock-free SPSC ring buffer for lower latency.
- **SIMD Kalman**: Use Eigen's SIMD backend (AVX2/NEON) for parallel track updates.
- **DDS shared memory**: CycloneDDS supports shared-memory transport (iceoryx) for zero-copy delivery when all nodes are on the same machine.

## Benchmark Mode

The CLI reports median and P99 fusion latency at shutdown:

```
=== Performance ===
Fusion latency (per measurement):
  Median: 12.3 us
  P99:    67.8 us
  Samples: 1847
  Tracks output: 4521
```
