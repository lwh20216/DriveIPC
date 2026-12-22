# DriveIPC

[中文](README.md) · [Architecture](docs/ARCHITECTURE.md) · [Data and deployment](docs/DATASETS.md) · [Qt](docs/CONSOLE.md) · [Experiments](docs/EXPERIMENTS.md)

[**v3.4.0 release notes**](https://github.com/lwh20216/DriveIPC/releases/tag/v3.4.0) · Compare replay runs in Qt, select indexed or deadline-based synchronization, drain rule inputs in batches, and optionally prefetch LiDAR files.

DriveIPC is a Linux/C++ multi-process sensor replay and processing platform built on iceoryx Classic 2.0.8. Four publishers replay a Boreas drive using acquisition timestamps. Independent subscribers process images, LiDAR returns, radar power and vehicle state, then publish results to a timestamp synchronizer, tracker, offline rule evaluator and observer.

## Quick start

On Ubuntu 24.04, from the repository root, allow at least 512 MiB of free shared memory under `/dev/shm`. The build downloads Classic, ONNX Runtime and the model. Tests generate local inputs and exercise real IPC.

```bash
sudo apt-get update
sudo apt-get install -y build-essential git cmake curl libacl1-dev libpng-dev \
  libjpeg-dev zlib1g-dev qt6-base-dev python3 python3-numpy python3-pil python3-requests
DRIVE_QT=ON JOBS=2 tools/build.sh
ctest --test-dir build --output-on-failure
python3 tools/bench.py --bytes 1048576 --consumers 2 --hz 50 --seconds 3 --repeat 3
```

## Replay

```bash
python3 tools/boreas.py --route A
python3 tools/boreas.py --route A --verify
DRIVE_ROUTE=A tools/demo.sh --qt
```

Select 运行场景 to start. Use `B` for the second route. A covers 169 s and downloads about 13 GiB. B covers 368 s and downloads about 31.5 GiB. Rerun an interrupted import to resume. The importer streams and adapts the files locally. It retains sensor timestamps and radar PNGs, resizes the camera images, transforms and subsamples LiDAR returns, and packs post-processed Applanix states.

```bash
A=data/boreas/boreas-2024-12-04-14-44/manifest.tsv
python3 tools/run.py --manifest "$A" --qos block --queue 16 --output runs/route-a
python3 tests/verify_capture.py runs/route-a/capture.drive "$A" --pipeline
build/drive-console --open-run runs/route-a
```

Use an empty output directory for each run. The supervisor owns RouDi. Run one experiment at a time. For a headless, model-free build use `DRIVE_VISION=OFF tools/build.sh` and pass `--model off` to the replay command.

## Replay policies and measurements

Qt starts new sessions with **indexed** synchronization. The headless runner defaults to **strict**. Both default to a batch limit of eight with prefetch off. Opening a saved run restores its settings. Older runs without a batch setting are shown as single-sample runs.

| `--sync` | Behavior |
| --- | --- |
| `strict` | Wait for the sensor streams to reach the reference timestamps before choosing the nearest eligible samples. |
| `indexed` | Use manifest or capture timestamps to skip unnecessary waits. Fusion still consumes actual processing results over iceoryx. |
| `adaptive` | Apply parallel wait budgets of 80 ms for radar, 115 ms for vision and 130 ms for pose from cloud arrival. Report timeouts, radar reuse and degraded output. |

`--batch 1` restores single-sample dispatch. With `--batch 8`, the rule evaluator can process up to eight queued samples per wakeup. `--prefetch on` reads LiDAR files in a background thread and adds a copy into the shared Chunk. This can reduce publication jitter at the cost of more CPU and memory.

Select 策略对比 in Qt to compare two successful runs. To reproduce the experiments with route A, use a fresh output directory for each command.

```bash
# Replay 30 seconds with the Qt defaults
python3 tools/run.py --sync indexed --batch 8 --prefetch off --duration 30 --no-record

# Compare strict single, strict batch and indexed batch. Check all six output streams.
python3 tools/replay_ab.py runs/compare-indexed --indexed --seconds 30 --repeats 2

# Measure adaptive synchronization and prefetch under different cache conditions
python3 tools/replay_ab.py runs/compare-prefetch --seconds 30 --repeats 2
```

On a 4-vCPU VM, switching from strict single-sample dispatch to indexed batches reduced **P95 latency from LiDAR publication to rule output** from 254.57 to 78.18 ms on route A and from 256.84 to 79.67 ms on B. Each case used two warmed 30-second runs from the start of each route at 1× with NanoDet enabled, recording and prefetch off. This includes fusion waits and processing. File reads before publication and Qt rendering are excluded. [Results and limitations](https://github.com/lwh20216/DriveIPC/releases/tag/v3.4.0).

## Validation scope

The [trace sample](docs/lidar-196.tsv) joins loan, publication, take and release by topic, sequence, shared segment, offset, size, sensor timestamp and CRC32. Zero-copy covers the IPC payload handoff. File I/O, decoding, processing, recording and rendering can copy data. The viewer separates input previews from measured points, radar intensity, detections, estimates and simulated warnings. No dataset labels or actuator commands are used.

[MIT](LICENSE) · [Boreas attribution and third-party software](THIRD_PARTY.md) · [Optional Classic patch](patches/README.md) · [Contributing](CONTRIBUTING.md)
