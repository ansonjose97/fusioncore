# FusionCore

Real-time multi-sensor data-fusion pipeline in C++17. Fuses asynchronous LiDAR and radar detections into a unified track picture using Kalman filtering, distributed over Eclipse CycloneDDS publish/subscribe transport, running in a multithreaded low-latency pipeline.

## Architecture

```
 Sensors (DDS Publishers)          Fusion Pipeline (DDS Subscriber)       Output (DDS Publisher)
 ┌──────────────┐                  ┌──────────────────────────────────┐    ┌──────────────┐
 │ LiDAR 10 Hz  │──┐              │  Ingress    Time-Sync   Fusion   │    │  Consumer /  │
 │  fc/lidar    │  │   DDS        │  Thread  →  Thread   →  Thread   │──→ │  CLI print   │
 └──────────────┘  ├─────────────→│                                  │    │  fc/tracks   │
 ┌──────────────┐  │              │  BoundedQueue between each stage │    └──────────────┘
 │ Radar 20 Hz  │──┘              └──────────────────────────────────┘
 │  fc/radar    │
 └──────────────┘
```

### Layers

| Layer | Directory | Purpose |
|-------|-----------|---------|
| **IDL** | `idl/` | DDS type definitions (Measurement, FusedTrack) |
| **Transport** | `src/transport/` | DDS wrappers + IMessageBus abstraction |
| **Fusion** | `src/fusion/` | Kalman filter, association, time-sync, track management |
| **Sensors** | `src/sensors/` | Simulated LiDAR and radar DDS publishers |
| **Pipeline** | `src/pipeline/` | Multithreaded orchestration with bounded queues |
| **App** | `src/app/` | CLI entry point |

## Fusion Algorithms

### Kalman Filter (Constant-Velocity Model)

State vector: `[x, y, vx, vy]` -- position and velocity in 2D.

- **Predict**: Propagates state forward using `x' = F * x` with constant-velocity transition matrix and continuous white-noise acceleration process noise.
- **Update**: Incorporates measurements using the standard Kalman gain `K = P * H' * S^-1`. Supports position-only (LiDAR: H is 2x4) and position+velocity (radar: H is 4x4). Uses the Joseph form for numerical stability.

### Measurement-to-Track Association

Greedy nearest-neighbor assignment with **Mahalanobis distance gating**. The Mahalanobis distance accounts for both measurement noise and state uncertainty, computed as `d = sqrt((z - H*x)' * S^-1 * (z - H*x))`. Candidates exceeding the gate threshold (default 3.0, corresponding to around 99% chi-squared confidence) are rejected.

### Time Synchronization

A priority-queue reorder buffer absorbs out-of-order measurements from multiple asynchronous sensors. Measurements are held for a configurable window (default 50ms) and emitted in timestamp order once we are confident no older measurements will arrive.

### Track Lifecycle

- **Birth**: Unassigned measurements create TENTATIVE tracks.
- **Confirmation**: After N consecutive hits (default 3), a track becomes CONFIRMED.
- **Coasting**: A CONFIRMED track with no measurement in a frame transitions to COASTING.
- **Deletion**: After M consecutive misses (default 5), the track is removed.

## DDS Design

Eclipse CycloneDDS with C++ bindings. Three topics:

| Topic | Type | QoS |
|-------|------|-----|
| `fc/lidar` | Measurement | RELIABLE, KEEP_LAST(5), deadline=150ms |
| `fc/radar` | Measurement | RELIABLE, KEEP_LAST(10), deadline=75ms |
| `fc/tracks` | FusedTrack | RELIABLE, KEEP_LAST(20), latency_budget=10ms |

See [docs/DDS_DESIGN.md](docs/DDS_DESIGN.md) for the full QoS rationale.

## Building

### Prerequisites

- CMake 3.16+
- C++17 compiler (GCC 9+, Clang 10+, MSVC 2019+)
- Git (for cloning dependencies)

### Step 1: Install CycloneDDS

CycloneDDS and its C++ bindings are built and installed locally via the provided script:

```bash
bash scripts/install_cyclonedds.sh
```

This clones, builds, and installs CycloneDDS + CycloneDDS-CXX into `deps/install/`. Only needs to run once.

### Step 2: Build FusionCore

Eigen3 and GoogleTest are fetched automatically by CMake.

```bash
cmake -B build -DCYCLONEDDS_PREFIX=deps/install
cmake --build build --config Release
```

On Windows with Visual Studio:

```bash
cmake -B build -G "Visual Studio 17 2022" -A x64 -DCYCLONEDDS_PREFIX=deps/install
cmake --build build --config Release
```

### Step 3: Run tests

```bash
ctest --test-dir build --config Release --output-on-failure
```

**Note (Windows):** Copy the CycloneDDS DLLs (`ddsc.dll`, `ddscxx.dll`) from `deps/install/bin/` into the executable directories (`build/src/app/Release/` and `build/tests/Release/`) before running.

## Running

```bash
# Linux / macOS
./build/src/app/fusioncore run --scenario crossing

# Windows
build\src\app\Release\fusioncore.exe run --scenario crossing
```

Available scenarios:
- `crossing` -- Two targets on crossing paths (default)
- `parallel` -- Two targets moving in parallel
- `single` -- Single target for validation

## Testing

```bash
ctest --test-dir build --output-on-failure
```

Tests cover:
- Kalman filter math (predict, update, Mahalanobis distance, covariance behavior)
- Measurement-to-track association (gating, assignment, edge cases)
- Time synchronization buffer (reordering, window, flush)
- Track manager lifecycle (birth, confirmation, coasting, deletion)
- Bounded queue (FIFO, backpressure, concurrent producer/consumer, shutdown)
- DDS round-trip integration (publish measurement, receive on subscriber)

## Documentation

- [Architecture](docs/ARCHITECTURE.md) -- System design and threading model
- [Performance](docs/PERFORMANCE.md) -- Latency measurement and optimization
- [DDS Design](docs/DDS_DESIGN.md) -- Topic structure and QoS rationale

## Trade-offs

- **Greedy vs. optimal assignment**: Uses greedy nearest-neighbor instead of Hungarian algorithm. Simpler, O(n*m*log(n*m)) vs O(n^3), sufficient for moderate target counts. Optimal assignment could be added for dense scenarios.
- **Polling vs. listener**: DDS data is polled at 1ms intervals rather than using asynchronous listeners. This gives the pipeline thread full control over timing and avoids callback reentrancy issues.
- **In-process test bus**: Unit tests for fusion logic use an InProcessBus to avoid DDS startup cost. The DDS round-trip test validates real transport separately.
- **Fixed-window time sync**: The 50ms reorder window adds latency but ensures correct ordering. Adaptive windowing could reduce latency when sensors are well-synchronized.
