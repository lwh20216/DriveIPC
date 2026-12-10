# DriveIPC

[中文](README.md)

DriveIPC runs a Linux multi-process pipeline for assisted-driving IPC experiments. Four independent sensor publishers play real MAN TruckScenes or Boreas camera, LiDAR, radar and vehicle state over **iceoryx Classic v2.0.8**. The Qt Widgets workbench can show publisher, subscriber and IPC panels simultaneously. The same programs run from the command line.

## Build and run

    sudo apt-get install build-essential cmake curl git libacl1-dev libpng-dev libjpeg-dev zlib1g-dev python3
    sudo apt-get install qt6-base-dev redis-server redis-tools
    DRIVE_QT=ON tools/build.sh
    tools/demo.sh --qt
    ctest --test-dir build --output-on-failure

The build resolves a pinned ONNX Runtime CPU SDK and NanoDet weights with SHA-256 verification. The platform needs at least 512 MiB of free shared memory for the default RouDi configuration. Qt and Redis are optional for headless experiments. The package names above apply to Ubuntu 24.04.

In Qt, select a scene and run it. The downloader prepares city, snowy urban or rainy highway presets from the official archive. Sensor data and local recordings are excluded from Git. [MAN TruckScenes](https://registry.opendata.aws/man-truckscenes/)

For longer monitoring, select the complete Boreas `boreas-2024-12-04-14-44` sequence. It spans 169.31 seconds and keeps all sensor frame timestamps, using smaller camera images and LiDAR packets for local storage. The Qt workbench has a shared timeline, pause, resume, speed control, seek and explicit looping. Dock layouts persist across launches, and raw IPC views offer sortable columns and complete record details. [Boreas AWS registry](https://registry.opendata.aws/boreas/)

## Data path

Camera JPEGs feed CPU inference. LiDAR uses local ground estimation and voxel clustering. Fusion aligns camera and radar against each LiDAR capture timestamp, interpolates ego poses, projects measured obstacles with camera calibration, associates radar returns and tracks targets over time. A downstream process publishes corridor risk, target ID, range and TTC where available.

The default 3D SR pane renders measured targets. The target table shows ID, position, velocity and contributing sensors. An explicit reference layer can display the official dataset annotations. Zero-copy applies to shared chunk fan-out. Reading, decoding, inference, rendering and writing have their own costs.

## Capture and compare

    tools/demo.sh --output runs/city-record
    python3 tools/run.py --capture runs/city-record/capture.drive --output runs/city-playback
    python3 tools/regression.py --capture runs/city-record/capture.drive --output runs/city-regression
    python3 tools/bench.py --capture runs/city-record/capture.drive --stream lidar --output runs/city-bench
    python3 tools/run.py --scenario recovery --output runs/ipc-recovery

Direct playback supports DRVLOG01 and DRVLOG02. New recordings embed camera calibration and preserve payload, capture time and first-pass frame IDs. Replay creates fresh send timestamps. The regression tool compares complete frame fingerprints and six business outputs. Four-transport experiments compare Pipe, Unix Domain Socket, POSIX shared memory and iceoryx over the same payloads. Sustained load, memory pool recovery and slow-subscriber isolation are measured separately.

See [architecture](docs/ARCHITECTURE.md), [Qt and deployment](docs/LEARN.md), [experiments](docs/EXPERIMENTS.md), and [third-party terms](THIRD_PARTY.md). The planner emits offline diagnostics. Model accuracy and vehicle-level deadlines require separate evaluation.
