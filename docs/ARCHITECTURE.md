# Architecture

## System Overview

FusionCore is a multi-sensor data-fusion pipeline that combines LiDAR and radar detections into a single track picture. The system is organized into five layers with strict dependency direction (lower layers know nothing about higher layers).

```
┌─────────────────────────────────────────────┐
│                  App (CLI)                  │
├─────────────────────────────────────────────┤
│              Pipeline (Threading)           │
├──────────────────────┬──────────────────────┤
│    Sensors           │     Fusion           │
│  (Simulators)        │   (Algorithms)       │
├──────────────────────┴──────────────────────┤
│              Transport (DDS)                │
├─────────────────────────────────────────────┤
│           IDL (Generated Types)             │
└─────────────────────────────────────────────┘
```

## Layer Responsibilities

### IDL Layer (`idl/`)
Defines the wire-format data types in OMG IDL. CycloneDDS idlcxx generates C++ classes at build time. Two types:
- `Measurement`: sensor reading (position, optional velocity, noise, timestamp)
- `FusedTrack`: filter output (estimated state, covariance, lifecycle status)

### Transport Layer (`src/transport/`)
Wraps CycloneDDS behind an `IMessageBus` interface. Production code uses `DdsMessageBus` which manages the DDS DomainParticipant, creates typed publishers/subscribers, and applies QoS policies. `InProcessBus` provides a zero-overhead in-memory alternative for unit tests.

### Fusion Layer (`src/fusion/`)
Pure algorithmic code with no transport dependency:
- `KalmanFilter`: constant-velocity state estimation
- `Association`: Mahalanobis-gated measurement-to-track assignment
- `TimeSyncBuffer`: priority-queue reorder buffer
- `TrackManager`: track birth/confirm/coast/delete lifecycle
- `FusionEngine`: orchestrates the above into a coherent processing step

### Sensor Layer (`src/sensors/`)
Simulated sensor nodes. `SensorBase` generates timestamped measurements from ground-truth trajectories with configurable Gaussian noise. `LidarSensor` (10 Hz, position-only) and `RadarSensor` (20 Hz, position+velocity) publish to DDS topics.

### Pipeline Layer (`src/pipeline/`)
Multithreaded orchestration:
- `BoundedQueue<T>`: thread-safe queue with backpressure and graceful shutdown
- `Pipeline`: wires DDS ingress, fusion processing, and DDS output into three threads connected by bounded queues

### App Layer (`src/app/`)
CLI entry point. Parses arguments, sets up the DDS graph, runs sensor simulators in background threads, and prints fused tracks to the console.

## Threading Model

```
Thread 1: Ingress          Thread 2: Fusion           Thread 3: Output
┌─────────────────┐        ┌─────────────────┐        ┌─────────────────┐
│ Poll DDS readers │        │ Pop from ingress │        │ Pop from output │
│ for lidar+radar  │───Q───→│ Time-sync buffer │───Q───→│ Publish to DDS  │
│ Push to queue    │        │ KF predict/update│        │ Call user CB    │
└─────────────────┘        │ Association      │        └─────────────────┘
                           │ Track management │
                           └─────────────────┘
```

- Queues are `BoundedQueue<T>` with capacity 256. When full, the producer blocks (backpressure).
- Shutdown: `std::atomic<bool> running` set to false by SIGINT handler. All queues are closed, threads drain and join.
- Each thread has a single responsibility, minimizing lock contention.

## Data Flow

1. Sensor simulators generate noisy measurements from ground-truth trajectories
2. Measurements are published on DDS topics (`fc/lidar`, `fc/radar`)
3. Ingress thread polls both DDS readers, pushes raw measurements into the ingress queue
4. Fusion thread pops measurements, feeds them through the TimeSyncBuffer
5. Time-ordered measurements are associated to existing tracks (Mahalanobis gating)
6. Assigned tracks are updated (Kalman update); unassigned measurements create new tracks
7. Track lifecycle rules are applied (confirm/coast/delete)
8. Fused track outputs are pushed to the output queue
9. Output thread publishes FusedTrack to `fc/tracks` topic and calls the user callback
