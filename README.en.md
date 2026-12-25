# DriveIPC

A Linux / C++ zero-copy multi-process communication, sensor replay, and observability platform for multi-sensor workloads, built on **iceoryx Classic 2.0.8**.

![Platform](https://img.shields.io/badge/Platform-Linux%20(Ubuntu%2024.04)-2F6FEB)
![C++](https://img.shields.io/badge/C%2B%2B-14%20%2F%2017-00599C)
![IPC](https://img.shields.io/badge/IPC-iceoryx%20Classic%202.0.8-1F883D)
![UI](https://img.shields.io/badge/UI-Qt%206%20Widgets-41CD52)
![Build](https://img.shields.io/badge/Build-CMake%203.16%2B-064F8C)
[![Release](https://img.shields.io/badge/Release-v3.4.0-orange)](https://github.com/lwh20216/DriveIPC/releases/tag/v3.4.0)
[![License](https://img.shields.io/badge/License-MIT-blue)](LICENSE)

[中文](README.md) · [Live Demo](#live-demo) · [Key Features](#key-features) · [Architecture](#architecture-and-core-design) · [Benchmarks](#benchmarks-and-key-findings) · [Quick Start](#quick-start) · [Documentation](#repository-layout-and-documentation) · [Releases](#release-history)

---

## Live Demo

![DriveIPC live multi-sensor replay and zero-copy monitoring demo](docs/assets/demo.gif)

> Live 1× multi-process replay of **Boreas Route A** in the light Qt 6 workbench (`indexed` + `batch=8`). Left: synchronized raw input previews. Right: measured BEV LiDAR points, radar intensity peaks, camera FOV, 3D tracks, and NanoDet RGB detections. Center: starts with the 10-topic **IPC topology DAG** (green edges denote multi-reader same-chunk matches verified by segment, offset, size, and CRC32), then switches to **shared memory pool utilization, peak markers, and live chunk fanout rows** (`2 / 0x...` segment/offset and release state).

<details>
<summary>High-resolution screenshots (workbench / shared memory / single-frame chunk timeline)</summary>

| Live Topology & Sensor Fusion | Shared Memory Pools & Chunk Fanout | Single-Frame Zero-Copy Timeline (LiDAR #196) |
| :---: | :---: | :---: |
| ![Workbench](docs/assets/workbench.png) | ![Shared Memory & Chunks](docs/assets/shared-memory.png) | ![Chunk Gantt Timeline](docs/screenshots/chunk-timeline.png) |

</details>

---

## Key Features

- **Multi-process sensor replay & processing pipeline**: Replays Boreas drives (Route A urban / Route B snow) or local `capture.drive` recordings across 4 publishers, 4 sensor processors (camera / LiDAR / radar / vehicle state), fusion/tracking, offline rules, scene snapshots, monitoring, and optional recording (**10 topics, 10 publisher ports, 24 subscriber ports** with recording enabled).
- **Zero-copy shared memory IPC with per-frame audit**: Uses iceoryx Classic 2.0.8 Untyped ports, RAII `Loan`/`Received` wrappers, and `BaseRelativePointer` offsets; cross-verifies multi-reader delivery by topic, sequence, segment, offset, payload size, acquisition timestamp, and CRC32.
- **Configurable sync policies, bounded batching & optional prefetch**: Supports `strict`, `indexed` (offline timestamp pre-matching), and `adaptive` (80/115/130 ms parallel wait budgets); bounded `WaitSet` draining (`--batch 1..8`) on the rule evaluator; optional two-slot LiDAR background prefetch (`--prefetch on|off`).
- **Backpressure, slow-consumer isolation & crash recovery**: Supports `drop` and `block` QoS policies, pool-exhaustion recovery tests, and RouDi cleanup with address reuse after a subscriber is `SIGKILL`ed while holding a chunk.
- **Light Qt 6 engineering workbench & policy comparison**: Decoupled GUI driven via `QProcess` with interactive BEV, RGB detection preview, IPC topology DAG, memory pool bars, chunk lifetime Gantt charts, `/dev/shm` + PSS/CPU trends, and side-by-side `result.json` replay comparison.
- **Capture verification & 4-way Linux IPC benchmark**: Atomic raw recording verified by `tests/verify_capture.py --pipeline`, plus fair comparisons across `pipe`, `uds` (`AF_UNIX`), POSIX `shm`, and `iceoryx` under both synchronized and continuous non-blocking workloads.

---

## Architecture and Core Design

```mermaid
flowchart TD
    files["Boreas A / B or capture.drive"] --> pub["4 Publishers\npub-camera / pub-lidar / pub-radar / pub-state"]
    roudi["iox-roudi daemon\nconfig/roudi.toml"] -. "UDS registration / discovery / cleanup" .-> pub
    pub -->|camera ~10 Hz| vision["vision\ndecode / RGB preview / NanoDet"]
    pub -->|lidar ~9.6 Hz| cloud["cloud\nground / cluster / 4096 pts"]
    pub -->|radar ~4 Hz| radar["radar\nNavtech intensity peaks"]
    pub -->|state ~200 Hz| vehicle["vehicle\ndistance / yaw rate"]
    pub -->|4 raw streams| monitor["monitor\ndelivery audit"]
    pub -->|4 raw streams| record["record (optional)\natomic capture.drive"]
    vision -->|vision| fusion["fusion\nstrict / indexed / adaptive"]
    cloud -->|cloud| fusion
    radar -->|radar_summary| fusion
    vehicle -->|pose ~200 Hz| fusion
    fusion -->|tracks| planning["planning\noffline rules (batch 1..8)"]
    planning -->|decision| monitor
    vision & cloud & radar & vehicle & fusion & planning --> scene["scene\nbounded history + aligned snapshots"]
    scene -->|scene.json + history index| qt["Qt 6 Workbench\ndrive-console"]
    inspect["inspect\niceoryx introspection + /proc"] -->|ports / pools / maps / resources TSV| qt
    sup["tools/run.py\nPython supervisor"] -. "lifecycle / clock / flags / audit" .-> pub
    sup -. "async QProcess" .-> qt
```

1. **Memory pools & zero-copy boundary**: [`config/roudi.toml`](config/roudi.toml) preallocates 5 fixed pools (4 KiB×192, 128 KiB×40, 2 MiB×32, 8 MiB×22, 16 MiB×4; ~**373 MiB** total). `Loan` writes payloads into shared chunks once and `Received` grants read-only access across processes without copying payloads on fanout. Metadata is captured before `publish()`, and ownership transfer clears local pointers. **Zero-copy covers IPC payload handoff only**; file I/O, image decoding/inference, derived packing, recording, and rendering still copy data (see [Architecture](docs/ARCHITECTURE.md) and [LiDAR #196 trace](docs/lidar-196.tsv)).
2. **Optional iceoryx Classic patch**: Default builds use upstream v2.0.8. [`patches/iceoryx-2.0.8-chunk.patch`](patches/iceoryx-2.0.8-chunk.patch) moves `SharedChunk` along single-owner handoffs (keeping independent references per subscriber queue), skips the distributor lock when history capacity is zero, and fixes `iceoryx_meta` versioned include path drift on reconfigure (see [Patch notes](patches/README.md)).
3. **Fusion sync, bounded batching & optional prefetch**:
   - `tools/run.py` defaults to **`--sync strict`**; Qt starts new runs with **`indexed`**; both default to **`--batch 8`** and **`--prefetch off`**. Saved runs restore original settings (legacy runs without `batch` display as `1`).
   - | Policy | Behavior | Typical use |
     | --- | --- | --- |
     | `strict` | Wait for streams to reach reference timestamps before nearest-neighbor matching (camera ±70 ms, radar ±55 ms) | Deterministic baseline |
     | `indexed` | Pre-index manifest/capture timestamps to skip unnecessary waits; **actual outputs still arrive via iceoryx** | Offline replay & regression |
     | `adaptive` | Parallel wait budgets of 80 ms (radar), 115 ms (vision), and 130 ms (pose) from cloud arrival, with explicit timeout/reuse/degraded flags | Online bounded-latency reference |
   - Only the single-input `planning` consumer drains up to 8 queued messages per wakeup (releasing each chunk immediately via scoped RAII), while multi-input nodes stay round-robin so ~200 Hz `pose` never starves slower sensors.
4. **Backpressure, pool exhaustion & crash recovery**: `WAIT_FOR_CONSUMER` applies backpressure when queues fill; blocking replay retries `RUNNING_OUT_OF_CHUNKS` in 5 ms steps up to 500 ms. High-rate `state`/`pose` receive dedicated larger queue capacities. When a subscriber is `SIGKILL`ed mid-hold, RouDi removes the dead runtime, cleans its `UsedChunkList`, and subsequent frames reuse the same shared-segment offset.
5. **Decoupled Qt workbench**: `scene` throttles atomic `schema 4` snapshots (`points_f32le` + `jpeg_b64`) at 100–150 ms while briefly deferring mismatched `Tracks`/`Decision` pairs. Qt never maps or holds business chunks directly; it monitors runs via `QProcess`, `FileStamp`, and a bounded 160 KB `TraceIndex`, separating fused ego speed from the latest raw `pose` speed (see [Qt Console](docs/CONSOLE.md)).

---

## Benchmarks and Key Findings

> All numbers come from verified repository artifacts and release notes, keeping **IPC mechanism comparisons**, **pipeline scheduling optimizations**, and **middleware microbenchmarks** strictly separated.

### 1. Four-way Linux IPC comparison

Ubuntu 24.04 x86-64 VM (4 vCPUs, GCC 13.3, Release, upstream iceoryx 2.0.8). Randomized order per round, median of 3 rounds, from [`docs/results/comparison.csv`](docs/results/comparison.csv). One-way latency excludes disk I/O, preparation, receiver CRC, and rendering.

| Workload × readers | Mechanism | P50 (µs) | P95 (µs) | P99 (µs) | MiB/s | CPU (%) | PSS (MiB) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 64 KiB × 1 | `pipe` | 210.4 | 2,179.4 | 2,665.6 | 6.25 | 5.73 | 0.90 |
| 64 KiB × 1 | `uds` | 112.3 | 705.6 | 1,209.4 | 6.25 | 3.13 | 0.88 |
| 64 KiB × 1 | `shm` | 72.6 | 119.8 | 184.6 | 6.25 | 1.84 | 0.76 |
| 64 KiB × 1 | `iceoryx` | 77.4 | 119.3 | 208.0 | 6.25 | 2.08 | 3.08 |
| **LiDAR × 2** | `pipe` | 1,978.7 | 3,417.5 | 3,922.9 | 91.81 | 12.59 | 72.03 |
| **LiDAR × 2** | `uds` | 691.3 | 1,461.9 | 1,942.9 | 91.81 | 9.47 | 72.00 |
| **LiDAR × 2** | `shm` | 96.5 | **151.6** | 338.1 | 91.81 | **5.13** | 68.88 |
| **LiDAR × 2** | `iceoryx` | 99.7 | 353.7 | 400.2 | 91.81 | 5.22 | 75.87 |
| **1 MiB × 4** | `pipe` | 3,786.3 | 6,442.3 | 8,342.7 | 399.96 | 48.49 | 6.09 |
| **1 MiB × 4** | `uds` | 1,091.6 | 1,963.1 | 2,324.7 | 399.95 | 30.38 | 6.05 |
| **1 MiB × 4** | `shm` | 95.3 | 344.9 | 431.6 | 399.93 | **14.96** | 2.01 |
| **1 MiB × 4** | `iceoryx` | 87.4 | 354.9 | 428.1 | 399.96 | 15.50 | 6.90 |

> **Takeaway**: For large multi-reader payloads, shared memory uses substantially less CPU than per-reader kernel copies (`pipe` / `uds`). Single-slot `shm` achieves lower tail latency with a fixed topology and all-reader ACK barrier, whereas `iceoryx` adds ~**0.11–0.12% CPU** and ~**374–375 MiB PSS** for `RouDi` (preallocated pools) in exchange for dynamic discovery, lock-free queues, slow-consumer isolation, and crash cleanup.

### 2. End-to-end replay pipeline optimization (v3.4.0)

4-vCPU VM, Release, first 30 s of Boreas A/B, 1× speed, warmed cache, NanoDet enabled, queue 8, `block` policy, prefetch and recording off; 2 reversed rounds pooled across 576 LiDAR frames. **Latency is LiDAR publication → rule output (includes fusion wait & processing; excludes disk I/O & Qt rendering)**, per [v3.4.0 release notes](https://github.com/lwh20216/DriveIPC/releases/tag/v3.4.0).

| Route & policy | Fusion → Rule P95 (ms) | E2E P50 (ms) | **E2E P95 (ms)** | P99 (ms) | Max (ms) | Mean CPU (%) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| A strict single (baseline) | 50.46 | 153.99 | 254.57 | 265.79 | 282.77 | 69.35 |
| A strict batch (`batch=8`) | **0.24** | 144.12 | 252.12 | 267.61 | 306.76 | 64.57 |
| **A indexed batch (`indexed + batch=8`)** | **0.25** | **40.77** | **78.18** (-69.3%) | **92.72** | **116.76** | 67.88 |
| B strict single (baseline) | 50.47 | 156.76 | 256.84 | 267.41 | 294.36 | 71.56 |
| B strict batch (`batch=8`) | **0.28** | 146.63 | 255.18 | 262.55 | 270.67 | 67.29 |
| **B indexed batch (`indexed + batch=8`)** | **0.22** | **45.75** | **79.67** (-69.0%) | **84.72** | **92.43** | 68.87 |

- Across the 30-second runs, all **7,285 business messages** per route and run matched baseline sequence, timestamp, size, and CRC32 across all 6 topics with zero drops or timeouts.
- In a separate Round-1 comparison, `adaptive` cut Route A E2E P95 from 253.62 to **121.41 ms** (-52.1%, with explicit timeout/degraded flags and higher CPU); `--prefetch on` reduced cold-cache publication jitter P95 from 6.05 to **1.52 ms** (-74.9%) but stayed off by default due to higher CPU/RSS and slower E2E P95.
- **Scope**: The ~69% E2E reduction comes from eliminating unnecessary waits for 4 Hz radar in the fusion pipeline—**not** from iceoryx IPC latency itself—and applies to indexed offline replay rather than unknown live vehicle inputs.

### 3. Optional iceoryx patch microbenchmark (in-process handle handoff)

Single-threaded, 8 B payload, 5,000 warmup, 100,000 measured messages, median across 10 pinned alternating rounds ([`docs/benchmark-chunks.csv`](docs/benchmark-chunks.csv), [`docs/chunk-ref-counts.csv`](docs/chunk-ref-counts.csv)):

| Readers | History | Upstream (ns/msg) | Patched (ns/msg) | Reduction |
| ---: | ---: | ---: | ---: | ---: |
| 1 | 0 | 367.0 | 324.9 | -11.5% |
| 3 | 0 | 699.3 | 650.9 | -6.9% |
| 8 | 0 | 1,538.8 | 1,445.2 | -6.1% |
| 1 | 4 | 522.6 | 508.0 | -2.8% |
| 3 | 4 | 865.0 | 822.5 | -4.9% |
| 8 | 4 | 1,708.0 | 1,634.0 | -4.3% |

Separate `gcov` instrumentation over 630,000 sends confirmed total `fetch_add` dropped from `21,419,997` to `3,464,997` (**−17,955,000**), while `freeChunk()` stayed unchanged at **315,003**. This microbenchmark isolates handle ownership overhead and does not represent end-to-end replay speedup.

### 4. Full-route replay & fault recovery

- **Full routes** ([`docs/results/replay.json`](docs/results/replay.json)): Route A (169.31 s) delivered 78,978 publishes / 195,818 paired take-releases; Route B (368.01 s) delivered 171,664 publishes / 425,623 paired take-releases — zero gaps, zero mismatches, zero loan failures.
- **Stress & recovery** ([`docs/results/faults.json`](docs/results/faults.json)): At 80 Hz / 256 KiB / 30 ms slow reader, `drop` delivered 200/200 fast and 86/200 slow (`publish` P95 `36.35 µs`), while `block` delivered 200/200 to both (`publish` P95 `32.00 ms`). Pool exhaustion recovered cleanly on reuse; after `SIGKILL`ing `dynamic-1` mid-hold, RouDi reclaimed the chunk and sequence 76 reused offset `12330208` with 360/360 fast deliveries intact. See [`docs/EXPERIMENTS.md`](docs/EXPERIMENTS.md).

---

## Quick Start

- **OS**: Linux (tested on Ubuntu 24.04 x86-64).
- **Shared memory**: Default pools use ~373 MiB; reserve **≥ 512 MiB** free in `/dev/shm` (`--shm-size=1g` in containers).
- **First build**: `tools/build.sh` fetches iceoryx Classic v2.0.8, ONNX Runtime CPU SDK, and the NanoDet model.

### 1. Install dependencies, build & test

```bash
sudo apt-get update
sudo apt-get install -y build-essential git cmake curl libacl1-dev libpng-dev \
  libjpeg-dev zlib1g-dev qt6-base-dev python3 python3-numpy python3-pil python3-requests

# Full build (Qt 6 workbench + NanoDet inference)
DRIVE_QT=ON JOBS=2 tools/build.sh

# Headless minimal build (no Qt / no ONNX Runtime)
# DRIVE_QT=OFF DRIVE_VISION=OFF JOBS=2 tools/build.sh

# Unit, offscreen Qt, and real multi-process IPC integration tests
ctest --test-dir build --output-on-failure
```

### 2. Try immediately without downloading Boreas

```bash
# Inspect the real multi-process timeline of LiDAR frame #196 (no RouDi needed)
build/drive-console --trace docs/lidar-196.tsv --stream lidar --seq 196

# Run the 4-way IPC benchmark (1 MiB × 2 consumers, 50 Hz)
python3 tools/bench.py --bytes 1048576 --consumers 2 --hz 50 --seconds 3 --repeat 3
```

### 3. Download Boreas routes & run replays / A/B benchmarks

Route A covers 169 s (~13 GiB download, ~2.9 GiB adapted); Route B covers 368 s (~31.5 GiB download, ~6.4 GiB adapted).

```bash
# Download and verify Route A (use --route B for Route B)
python3 tools/boreas.py --route A
python3 tools/boreas.py --route A --verify

# Launch the light Qt workbench (defaults: indexed + batch=8 + prefetch=off)
DRIVE_ROUTE=A tools/demo.sh --qt

# Headless replay with full 10-topic pipeline verification
A=data/boreas/boreas-2024-12-04-14-44/manifest.tsv
python3 tools/run.py --manifest "$A" --sync indexed --batch 8 --qos block --queue 16 --output runs/route-a
python3 tests/verify_capture.py runs/route-a/capture.drive "$A" --pipeline
build/drive-console --open-run runs/route-a

# Reproduce A/B policy benchmarks (use a fresh output directory each time)
python3 tools/replay_ab.py runs/compare-indexed --indexed --seconds 30 --repeats 2
python3 tools/replay_ab.py runs/compare-prefetch --seconds 30 --repeats 2
```

---

## Repository Layout and Documentation

```text
DriveIPC/
├── config/roudi.toml       # Shared segment and 5 fixed chunk pools
├── include/drive/          # Protocol headers, RAII wrappers, prefetch, fusion & replay range
├── src/                    # C++ nodes, 4-way IPC benchmarks, and Qt 6 workbench
├── patches/                # Optional iceoryx Classic v2.0.8 refcount patch & microbenchmark notes
├── tools/                  # Build, Boreas importer, supervisor, A/B & regression scripts
├── tests/                  # C++ unit, offscreen Qt, IPC integration & capture verification
├── docs/                   # Architecture, deployment, workbench, experiments & demo assets
├── CMakeLists.txt
├── THIRD_PARTY.md          # Boreas attribution and third-party notices
└── LICENSE                 # MIT
```

| Document | Contents |
| --- | --- |
| [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md) | Process topology, time/coordinate contracts, schema 4 snapshots, chunk ownership & audit limits |
| [`docs/DATASETS.md`](docs/DATASETS.md) | Boreas A/B import, adaptation format, deployment & headless CLI flags |
| [`docs/CONSOLE.md`](docs/CONSOLE.md) | Qt 6 workbench panels, interactions, topology/chunk monitoring & cache cleanup |
| [`docs/EXPERIMENTS.md`](docs/EXPERIMENTS.md) | Full replays, 4-way IPC benchmarks, continuous load, fault recovery & regression |
| [`patches/README.md`](patches/README.md) | Building and benchmarking the optional iceoryx Classic v2.0.8 patch |
| [`docs/lidar-196.tsv`](docs/lidar-196.tsv) | Real multi-process trace excerpt for Boreas Route A LiDAR frame #196 |

### Validation Scope

DriveIPC is designed for single-host offline replay and Linux IPC engineering verification. It loads no ground-truth object annotations and exposes no vehicle control interface. Point clouds show measured returns, radar panels show raw polar intensity, and camera boxes come from optional NanoDet CPU inference.

---

## Release History

- [**v3.4.0**](https://github.com/lwh20216/DriveIPC/releases/tag/v3.4.0) — Indexed offline replay (`indexed`), bounded parallel wait budgets (`adaptive`), rule batch draining (`--batch`), optional two-slot LiDAR prefetch (`--prefetch`), aligned ego speed display, and Qt policy comparison.
- [**v3.3.1**](https://github.com/lwh20216/DriveIPC/releases/tag/v3.3.1) — Light Qt 6 workbench redesign, incremental canvas rendering, and on-demand tab refresh.
- [**v3.3.0**](https://github.com/lwh20216/DriveIPC/tree/v3.3.0) — Interactive BEV, RGB vision detections, live IPC topology DAG, and chunk Gantt monitoring.
- [**v3.2.0**](https://github.com/lwh20216/DriveIPC/releases/tag/v3.2.0) — Single-frame shared memory timeline, incremental log index, and optional iceoryx refcount patch.

[MIT](LICENSE) · [Third-party software & Boreas attribution](THIRD_PARTY.md) · [Contributing](CONTRIBUTING.md)
