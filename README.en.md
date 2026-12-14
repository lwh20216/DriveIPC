# DriveIPC

[简体中文](README.md) · [Releases](https://github.com/lwh20216/DriveIPC/releases) · [Issues](https://github.com/lwh20216/DriveIPC/issues)

[Architecture](docs/ARCHITECTURE.md) · [Qt workbench](docs/CONSOLE.md) · [Benchmarks](docs/EXPERIMENTS.md) · [Optional iceoryx patch](patches/README.md) (Chinese)

[![Linux build and IPC tests](https://github.com/lwh20216/DriveIPC/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/lwh20216/DriveIPC/actions/workflows/ci.yml?query=branch%3Amain)
[![GitHub release](https://img.shields.io/github/v/release/lwh20216/DriveIPC)](https://github.com/lwh20216/DriveIPC/releases/latest)
[![MIT License](https://img.shields.io/github/license/lwh20216/DriveIPC)](LICENSE)

DriveIPC is a **Linux multi-process IPC testbed** modeled on an assisted-driving domain controller. It feeds recorded camera, LiDAR, radar and vehicle-state data to independent perception, fusion, recording and monitoring processes on one host. It gives developers a workload for studying large-payload fan-out, tail latency, slow consumers and shared-memory recovery. The Qt workbench and headless CLI run the same C++ backend.

DriveIPC implements dataset adapters, replay clocks, application nodes, instrumentation, capture and playback, fault experiments and the workbench. **Upstream iceoryx Classic v2.0.8** provides the shared-memory pools, reference-counted chunks, publish/subscribe transport and discovery. ONNX Runtime executes the third-party NanoDet model on the CPU. The sensor data comes from real Boreas and MAN TruckScenes drives. Use the project for IPC comparisons, multi-process integration, replay regression and offline algorithm workloads. Its planner emits offline risk diagnostics.

- [Workbench](#workbench) · [Quick start](#quick-start) · [Datasets](#datasets)
- [Architecture](#architecture) · [Zero-copy evidence](#zero-copy-evidence) · [Capture and experiments](#capture-and-experiments)
- [Four-transport measurements](#four-transport-measurements) · [Stack and source layout](#stack-and-source-layout) · [Testing and troubleshooting](#testing-and-troubleshooting) · [License and contributing](#license-and-contributing)

## Workbench

![DriveIPC Qt workbench. Recorded sensors on the left, measured SR on the right, IPC topology below.](docs/screenshots/workbench.png)

The workbench is browsing an **actual full Boreas run**. The publishers pane shows camera, overhead point cloud, Navtech radar intensity and ego trajectory. The subscriber pane renders the 3D surroundings (SR) produced by the processing pipeline. The lower pane shows an IPC snapshot taken during that run. The archived sensor cursor and IPC snapshot have independent time semantics. UTIAS ASRL supplied the Boreas camera, LiDAR and radar data. These screenshots show it adapted and visualized by DriveIPC. [Dataset and screenshot attribution](THIRD_PARTY.md#boreas-screenshot-attribution)

<details>
<summary>Shared-memory pools, structured raw telemetry and the four-transport experiment</summary>

![Qt memory-pool capacities, usage and shared-chunk evidence](docs/screenshots/chunk-pools.png)

![Qt raw process samples with aligned PID, threads, CPU, RSS and PSS columns](docs/screenshots/process-samples.png)

![Qt benchmark pane showing P95 for three trials per transport with recorded TruckScenes LiDAR payloads](docs/screenshots/ipc-benchmark.png)

</details>

## Quick start

The tested platform is **Ubuntu 24.04 x86-64**. Allow four logical cores, at least 512 MiB of available `/dev/shm` and several GiB of disk space. Docker's default 64 MiB shared-memory mount is too small for the supplied RouDi configuration. Dependency and dataset setup require network access. CPU inference runs in an ordinary Linux VM.

### Build and launch Qt

```bash
git clone https://github.com/lwh20216/DriveIPC.git
cd DriveIPC
sudo apt-get update
sudo apt-get install -y build-essential cmake curl git libacl1-dev libpng-dev libjpeg-dev zlib1g-dev python3
sudo apt-get install -y qt6-base-dev redis-server redis-tools
DRIVE_QT=ON JOBS=2 tools/build.sh
ctest --test-dir build --output-on-failure
tools/demo.sh --qt
```

Qt requires **6.4 or newer** and a C++17 compiler. The core IPC targets use C++14. The build script installs the pinned iceoryx version to a local prefix and verifies the CPU ONNX Runtime SDK and model downloads. Set `ICEORYX_PREFIX` to reuse an existing installation. For a separately installed Qt, add its CMake prefix via `DRIVE_EXTRA_PREFIX`. Runs and experiments launched by Qt request Redis history. Keep `redis-server` and `redis-cli` on `PATH` so the supervisor can start its private Unix-socket instance.

For a local Classic v2.0.8 checkout, use a separate build directory. Qt and the CLI will use the matching RouDi binary. The [optional patch](patches/README.md) includes build instructions and benchmark results.

```bash
ICEORYX_SOURCE="$PWD/../iceoryx-classic" DRIVE_BUILD=build-source DRIVE_QT=ON JOBS=2 tools/build.sh
DRIVE_BUILD=build-source tools/demo.sh --qt
```

To inspect an actual message without starting the pipeline or preparing a dataset, run `./build/drive-console --trace docs/lidar-196.tsv --stream lidar --seq 196` after building. It reads the bundled application trace.

On first use, `tools/demo.sh --qt` prepares the TruckScenes urban excerpt and then opens the workbench. Click **运行场景** (Run scene). Once publishers and downstream processes report activity, you can float any dock.

| Pane | Controls | Data displayed |
| --- | --- | --- |
| Publishers | Select a manifest or recording from **数据场景** (Data scene). Use the shared timeline, pause, speed and loop controls | Four raw sensor streams, playback progress, observed acquisition rates |
| Subscribers · SR | Rotate or zoom the 3D SR. Open the overhead view, fused-target table or raw subscription snapshots | Six application outputs and match time gaps. Datasets with annotations can expose a separate official reference layer |
| IPC monitoring | Inspect topology, shared memory and chunks, or system resources. Sort or page through the raw tables and open complete rows | RouDi ports, queues, pools, Linux /proc and application lifecycle traces |
| Performance | Open the pane from **视图** (View). Select source, rate, sample count and consumers. Start a four-transport comparison, sustained load or recovery check | P95 charts, results by trial and CSV/JSON in the run directory |
| History and logs | Open a run directory or refresh Redis history | Redis summaries, supervisor output, process logs and Redis server logs |

Use **View → Float and dock** or `Ctrl+Alt+1…5` to toggle individual windows. Normal shutdown saves the layout. Restore the default layout through the same menu. Undocking leaves the backend running. Seeking during playback starts a new process session from the chosen source time. [Detailed Qt operations and Qt Creator setup (Chinese)](docs/CONSOLE.md)

In **共享内存与 Chunk** (Shared memory and chunks), filter by topic and double-click a matched sample. The [timeline for frame 196](docs/screenshots/chunk-timeline.png) shows when each process took and released its own reference.

### Run without Qt

A Qt build can also run the following recording commands. For a headless-only build, use the base packages and replace the build line with `DRIVE_QT=OFF JOBS=2 tools/build.sh`.

```bash
tools/demo.sh --qos block --queue 24 --output runs/first-scene
python3 tests/verify_capture.py runs/first-scene/capture.drive data/truckscenes/city-mixed/manifest.tsv
python3 tools/run.py --capture runs/first-scene/capture.drive --qos block --queue 24 --output runs/first-replay
```

Choose an empty output directory for each run. The supervisor starts RouDi, waits for subscriptions, opens a synchronized start gate, drains EOS and saves `result.json` plus node logs. Start RouDi manually when running individual `driveipc` roles in your own terminal. The CLI can run without Redis or use `--redis runs/redis` to persist history. To build without ONNX Runtime, pass `DRIVE_VISION=OFF` to the build script and `--model off` to `tools/run.py` for scene playback. The visual node then emits decoded image summaries. Pool and queue stress scenarios can run without a dataset.

## Datasets

| Source | Channels used by DriveIPC | Imported representation |
| --- | --- | --- |
| [Boreas](https://registry.opendata.aws/boreas/) | One forward 5 MP camera, 128-beam Velodyne, 360° Navtech and post-processed Applanix GNSS/INS state. The default complete sequence lasts 169.31 s at about 10 / 9.6 / 4 / 200 Hz | Camera converted to 1224×1024 JPEG, LiDAR aligned to the ego axes and cropped/subsampled, original polar radar PNG and packed native-rate state. Radar yields intensity and position |
| [MAN TruckScenes v1.2-mini](https://registry.opendata.aws/man-truckscenes/) | Front-left camera, three roof LiDARs, six radar channels, chassis state and nearby official ego poses. The urban preset lasts about 19.5 s at about 10 / 10 / 19.5 / 100 Hz | Official JPEG, combined ego-coordinate LiDAR, DCR1 radar points with relative radial velocity and a local trajectory. Official annotations are available as a separate reference layer |

```bash
# The demo also prepares this TruckScenes preset on demand (about 285 MiB over the network).
python3 tools/truckscenes.py data/truckscenes/city-mixed --preset city-mixed
# Other presets are city-snow and highway-rain. Use a fresh destination for a new import.
# The default complete Boreas sequence used 12.90 GiB of network data and stored ~2.83 GiB of payload.
sudo apt-get install -y python3-numpy python3-pil python3-requests
boreas=data/boreas/boreas-2024-12-04-14-44
python3 tools/boreas.py "$boreas" --sequence boreas-2024-12-04-14-44 --workers 4
./build/drive-console --manifest "$boreas/manifest.tsv"
```

Rerun the same Boreas command to reuse converted frames. Supply `--offset` and `--seconds` with a new destination to import a continuous excerpt. Looping repeats the selected source range. Complete-sequence playback uses the official capture timeline. For a slower host, lower playback speed or disable recording. To add a source, write an adapter that exports a **headerless TSV** with `utc_us stream relative_path [offset length]`, compatible payloads and `calibration.txt`. Open the manifest in Qt or pass `--manifest` to the CLI. LiDAR records are six float32 values per point with XYZ and intensity first. State is five float64 values (XYZ, speed and heading). [Protocol and coordinate conventions (Chinese)](docs/ARCHITECTURE.md)

## Architecture

```mermaid
flowchart LR
    RAW["Official sensor recordings"] --> IMPORT["Python download and adaptation"]
    IMPORT --> SRC["manifest.tsv / local payloads"]
    CAP["capture.drive"] --> PUBS["Four C++ publisher processes"]
    SRC --> PUBS
    QT["Qt Widgets workbench"] --> SUP["Python supervisor / CLI"]
    CLI["Terminal"] --> SUP
    SUP -.-> RD["RouDi"]
    SUP -.-> PUBS
    SUP -.-> SUBS["Eight C++ application processes"]
    SUP -.-> INS["inspect"]
    RD -.-> IPC["iceoryx shared memory and ports"]
    PUBS --> IPC --> SUBS
    SUBS --> CAP
    SUBS --> OUT["SR snapshots, traces, result.json"]
    RD -.-> INS
    PROC["Linux /proc"] --> INS
    INS --> OUT --> QT
    SUP --> REDIS["Redis history, enabled by Qt"]
```

Solid arrows show runtime data or files. Dashed arrows show supervision, management or introspection. Benchmark and stress modes have their own process graphs. Qt invokes the supervisor via `QProcess`. Publisher previews locate local sensor files via published frame records. The SR pane reads snapshots produced by an application subscriber.

### Process communication topology

```mermaid
flowchart LR
    P1["pub-camera"] -->|camera| V["vision"]
    P2["pub-lidar"] -->|lidar| C["cloud"]
    P3["pub-radar"] -->|radar| R["radar"]
    P4["pub-state"] -->|state| F["fusion"]
    V -->|vision| F
    C -->|cloud| F
    R -->|radar_summary| F
    F -->|tracks| D["planning"]
    F -->|pose / tracks| S["scene"]
    V -->|vision| S
    C -->|cloud| S
    R -->|radar_summary| S
    D -->|decision| S
    D -->|decision| M["monitor"]
    P1 --> A["Four raw topics"]
    P2 --> A
    P3 --> A
    P4 --> A
    A --> REC["record"]
    A --> M
```

Each role runs as a distinct instance of the `driveipc` executable. The grouped raw-topic arrows represent subscriptions to each corresponding iceoryx topic. The pipeline has ten raw and derived topics in total. Recording can be disabled. The subscription table lives in [src/node.cpp](src/node.cpp#L332-L355).

### Sensor data flow

```mermaid
flowchart LR
    IMG["JPEG"] --> DET["Decode and filter NanoDet CPU detections"]
    PC["XYZ / intensity"] --> CL["Estimate ground and cluster points into 3D boxes"]
    RP["DCR1 points / polar PNG"] --> RR["Transform radar returns with velocity or intensity"]
    EGO["XYZ, speed, heading"] --> PO["Interpolate nearby poses and heading"]
    DET --> SY["LiDAR UTC anchor, time windows and motion compensation"]
    CL --> SY
    RR --> SY
    PO --> SY
    SY --> TR["Project, associate and track in world coordinates"]
    TR --> DE["Forward corridor range and TTC when available"]
    TR --> SR["Qt projected 3D SR"]
    DE --> SR
```

LiDAR clusters supply current obstacle geometry. Fusion aligns camera, radar and ego timestamps, then uses calibration and ego motion to attach camera labels and radar observations to LiDAR boxes. Tracking maintains IDs and estimates velocities in world coordinates. The planning role evaluates confirmed objects in a forward corridor. Boreas PNG processing yields radar intensity observations. TruckScenes supplies measured relative radial velocity fields. Planning is limited to offline diagnostics. Vehicle control, safety certification and detection accuracy validation are outside the implemented scope. [Processing details (Chinese)](docs/ARCHITECTURE.md)

## Zero-copy evidence

```mermaid
sequenceDiagram
    participant P as Publisher
    participant M as Shared MemoryPool
    participant A as Subscriber A
    participant B as Subscriber B
    P->>M: loan(Header + payload)
    M-->>P: Shared Chunk
    Note over P,M: Read source data into the loaned payload
    P->>A: Enqueue a reference to the same Chunk
    P->>B: Enqueue a reference to the same Chunk
    A->>M: Read shared mapping after take
    B->>M: Read shared mapping after take
    A-->>M: Received destructor releases local reference
    B-->>M: Received destructor releases local reference
    Note over M: Return to pool after the last reference is dropped
```

- `Loan` wraps a borrowed block from a fixed-size pool using RAII. Multiple subscriber FIFOs can hold a reference to the same block. `WaitSet` drives sample intake. Virtual addresses can differ between processes. iceoryx manages pointer resolution, reference counts and pool reclamation.
- `Trace::event` records topic, sequence, shared segment ID and relative offset. The supervisor matches publisher events with `take` events from at least two subscribers. The full Boreas run at 1× produced **45,115** raw and processed samples with matching chunk evidence. [Run parameters and results (Chinese)](docs/EXPERIMENTS.md#boreas-完整序列与-qt-监控)
- `release` ends a local hold. Other subscribers, queues or publishers can still own references. Use pool counters and a later loan at the same location to observe reuse. Introspection is sampled, and the workbench exposes observed events and aggregates. It has no live view of each internal reference count.
- Zero-copy applies to **post-publication fan-out of the filled payload on one host**. Disk reads, image decoding, application structures, capture writes and Qt rendering have their own copying or computation costs.

## Capture and experiments

```bash
# Use one capture for regression and for all four transport comparisons.
python3 tools/regression.py --capture runs/first-scene/capture.drive --output runs/first-regression
python3 tools/bench.py --capture runs/first-scene/capture.drive --stream lidar --hz 60 --consumers 2 --output runs/capture-bench
# Compare POSIX shm and iceoryx with independently paced producers.
python3 tools/continuous.py --manifest data/truckscenes/city-mixed/manifest.tsv \
  --rates native,120 --readers 4 --seconds 4 --queue 4 --chunks 8 --slow-ms 45 --output runs/continuous
python3 tools/run.py --scenario pool --output runs/pool
python3 tools/run.py --scenario recovery --hz 45 --bytes 262144 --output runs/recovery
```

| Feature | Evidence to inspect |
| --- | --- |
| Capture and direct playback | DRVLOG02 `capture.drive` embeds calibration, raw payloads, sequence, capture time and CRC32. Playback also reads DRVLOG01. Verify with `driveipc source-info --capture … --verify 1` |
| Two-run regression | Compares raw payload fingerprints plus the sequence, capture time and CRCs of six application outputs. Use `--baseline` to compare against an earlier `semantic.json` |
| Queues and slow consumers | `drop` evicts the oldest queued sample. `block` allows backpressure. Compare actual received sequence numbers and per-consumer `missing_sequences`. Overflow observations have a separate count |
| Exhaustion and recovery | Holds four chunks from the 16 MiB pool with 12 MiB loans. The fifth loan fails. Logs and pool samples show release and reuse of an observed shared location |
| Dynamic subscription and abnormal exit | Recovery check kills an experiment consumer while it holds a sample, observes RouDi remove its runtime and confirms that a replacement PID receives and releases data |

## Four-transport measurements

**v3.1.0, recorded TruckScenes LiDAR, Ubuntu 24.04.3 under VMware.** The guest had four AMD Ryzen 5 7640HS vCPUs and 5.7 GiB RAM. Release binaries and RouDi used two allowed CPUs. The four transports cycled through the same 64 recorded frames with 180 sends per trial, a 60 Hz target, one producer and two consumers. The producer waited for both ACKs per frame. All twelve trials delivered exactly 360 messages and 557,269,440 bytes with signature `4f6aecdc79e2260c`. Values are medians of three trials, except maximum latency uses the worst observed value. CPU is relative to one fully busy logical core. Each trial's group PSS peak is the highest simultaneous sum across its producer and two consumers.

| Transport | Mean ms | P95 ms | P99 ms | Max ms | Delivered MiB/s | CPU % | Peak group PSS MiB |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Pipe | 3.850 | 9.354 | 13.704 | 27.410 | 177.507 | 21.43 | 102.28 |
| Unix Domain Socket | 1.904 | 4.855 | 6.703 | 13.636 | 177.835 | 14.55 | 102.35 |
| POSIX shm | 0.375 | 1.405 | 2.293 | 3.590 | 177.963 | 7.94 | 103.79 |
| iceoryx | 0.410 | 1.570 | 3.262 | 5.394 | 177.723 | 8.68 | 103.35 |

Latency runs from the end of send preparation to the start of receiver verification. Delivery throughput counts bytes reaching both consumers. In this paced ACK trial both shared-memory transports had lower tail latency than the stream transports. Single-slot POSIX shm had slightly lower P95 and CPU usage than iceoryx. All four approached the target rate. Saturation bandwidth requires a separate test. The sampled CPU and PSS exclude RouDi, the supervisor and kernel buffers. PSS includes the in-memory source working set.

```bash
python3 tools/bench.py --manifest data/truckscenes/city-mixed/manifest.tsv --stream lidar \
  --hz 60 --samples 180 --consumers 2 --repeat 3 --cpu-cores 2 --output runs/v31-lidar-bench
```

[Per-trial CSV](docs/benchmark-v3.1-lidar.csv) · [CPU/RSS/PSS samples by trial](docs/benchmark-v3.1-resources.csv) · [Sampling method, historical comparisons and sustained load (Chinese)](docs/EXPERIMENTS.md)

## Stack and source layout

| Technology | Responsibility |
| --- | --- |
| C++14, STL and RAII | IPC protocol, chunk ownership, files, process roles, tracking and transport benchmarks |
| iceoryx Classic 2.0.8 | RouDi, shared pools, registration and discovery, untyped publish/subscribe, WaitSet and introspection |
| Linux POSIX APIs and /proc | pipe/socketpair, shm_open/mmap, signals, clocks, CPU/RSS/PSS and mappings |
| C++17 and Qt6 Widgets | QProcess, timer-driven refresh, QDockWidget, raw table models and QPainter-based 3D SR projection |
| ONNX Runtime and NanoDet | CPU execution and public pretrained weights. DriveIPC handles image pre- and post-processing |
| libpng, libjpeg and zlib | PNG/JPEG decoding and payload CRC32 |
| Python 3, shell, CMake and CTest | Official-data adapters and orchestration, dependency bootstrap, build targets and test registration |
| Redis | Run summaries and history. Sensor traffic uses the IPC transport. Detailed logs and captures live on disk |
| GitHub Actions | Ubuntu build, unit test and multi-process fixture. A manually dispatched job can verify real TruckScenes data |

```text
DriveIPC/
├── CMakeLists.txt      # Static libraries, four application targets and tests
├── config/            # RouDi pool tiers and TruckScenes presets
├── include/drive/     # Protocol, dataset and processing interfaces
├── src/               # C++ processes, transport benchmarks and Qt workbench
├── tools/             # Build, data import, supervisor, benchmarks and regression
├── tests/             # C++ unit test, Python integration and independent capture verification
├── docs/              # Architecture, operator notes, experiment data and screenshots
├── patches/           # Optional Classic patch, build instructions and license
└── .github/           # CI and contribution entry points
```

| Source | Responsibility |
| --- | --- |
| [core.cpp](src/core.cpp), [capture.cpp](src/capture.cpp), [workload.cpp](src/workload.cpp) | `drive-core`, protocol, dataset access, IPC RAII, capture and bounded benchmark payloads |
| [node.cpp](src/node.cpp), [inspect.cpp](src/inspect.cpp) | `driveipc` role dispatch, publishers, subscribers, business logic, introspection and /proc |
| [camera.cpp](src/camera.cpp), [vision.cpp](src/vision.cpp), [processing.cpp](src/processing.cpp), [fusion.cpp](src/fusion.cpp), [scene.cpp](src/scene.cpp) | Decoding and detection, LiDAR and radar, time alignment and tracking, diagnosis and SR snapshots |
| [bench.cpp](src/bench.cpp), [continuous.cpp](src/continuous.cpp) | `drive-bench` four-transport ACK comparison and `drive-continuous` independently paced load |
| [console.cpp](src/console.cpp), [console_views.cpp](src/console_views.cpp), [trace_index.cpp](src/trace_index.cpp), [sr_view.cpp](src/sr_view.cpp), [telemetry_table.cpp](src/telemetry_table.cpp) | `drive-console` docks, display panes, SR rendering and raw tables |
| [run.py](tools/run.py), [truckscenes.py](tools/truckscenes.py), [boreas.py](tools/boreas.py) | Backend lifecycle, replay control and results, plus real-data adapters |

## Testing and troubleshooting

```bash
ctest --test-dir build --output-on-failure
ctest --test-dir build -N
python3 tests/integration.py --bin build --roudi "$(cat build/roudi-path.txt)" \
  --manifest "$PWD/data/truckscenes/city-mixed/manifest.tsv"
```

The scripted build registers `drive-unit` and `drive-ipc-integration`. With `DRIVE_QT=ON`, it also runs `drive-qt-trace` offscreen. With a custom CMake directory, pass `-DDRIVE_TEST_ROUDI=/path/to/iox-roudi` to register integration. The integration script can also take a real manifest. Inspect `result.json` first, followed by `roudi.log`, per-role logs and `trace-*.tsv`.

| Symptom | Check |
| --- | --- |
| RouDi fails to start or readiness times out | Check for another run under your user, `df -h /dev/shm` and `roudi.log`. Stop the existing session normally |
| Qt is unavailable or Redis history fails at the end of a run | Check Qt 6.4+, `DRIVE_QT=ON`, `DRIVE_EXTRA_PREFIX` and both Redis commands. Backend artifacts remain in the run directory |
| Boreas lacks Python packages or a download was interrupted | Install NumPy, Pillow and Requests, reduce `--workers` and retry with the same destination and parameters |
| Playback reports `degraded` | Check loan failures, subscription gaps and downstream output counts. Try a lower speed, block policy and a suitable queue |
| SR target lacks a class or speed | Check calibration, timestamps and associations. Unclassified LiDAR obstacles remain visible; unavailable measurements are represented as empty values |

**Known limits.** The project runs offline on a single host. Linux scheduling and VM load affect tails and deadline behavior. There are no vehicle-level real-time or safety guarantees. Semantics come from one forward camera and geometry and synchronization use lightweight heuristics. Accuracy, track stability and difficult weather require separate validation. A new dataset requires payload and calibration adaptation. Possible next steps include portable measurement environments, repeat-run confidence intervals, a unified telemetry timeline and more adapters.

## License and contributing

DriveIPC code is [MIT](LICENSE). The optional Classic patch is covered by [Apache-2.0](patches/LICENSE). Dependencies, weights and datasets retain their individual terms. Boreas is CC BY 4.0. MAN TruckScenes is CC BY-NC-SA 4.0. Original and converted data and captures are prepared locally using the official sources and repository tools. [Third-party notices](THIRD_PARTY.md)

Contributions to reproducible IPC measurements, dataset adapters and bug fixes are welcome. Include a version, platform and build parameters with redacted logs when reporting a problem. Changes are reviewed through pull requests. [Contribution guide](CONTRIBUTING.md) · [GitHub Issues](https://github.com/lwh20216/DriveIPC/issues)
