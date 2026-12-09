# DriveIPC

[简体中文](README.md)

DriveIPC is an offline, multi-process driving domain controller communication lab for Linux. C++14 nodes exchange real camera, lidar, millimeter-wave radar, and vehicle state data through iceoryx Classic **v2.0.8**. The C++17 Qt 6 console shows source frames, an interactive 3D view and an overhead view driven by subscriber output, and readable and raw views of topology, shared memory, and Linux process metrics. Redis stores experiment history and configuration.

![DriveIPC topology view](docs/driveipc.png)

```bash
sudo apt-get install build-essential cmake ninja-build git libacl1-dev libpng-dev libjpeg-dev zlib1g-dev python3
sudo apt-get install qt6-base-dev redis-server redis-tools
DRIVE_QT=ON tools/build.sh
tools/demo.sh --redis runs/redis
tools/demo.sh --qt
ctest --test-dir build --output-on-failure
```

The default preset is mixed urban traffic from MAN TruckScenes mini. Snowy urban and rainy highway presets are available in the scene menu and through `DRIVE_SCENE=city-snow` or `DRIVE_SCENE=highway-rain`. Playback uses original sensor timestamps, three roof lidar streams, six radar streams, front-left camera, and chassis state at roughly 100 Hz. Use `ICEORYX_PREFIX` for an existing iceoryx install or `DRIVE_EXTRA_PREFIX` for a separate Qt SDK. [MAN TruckScenes](https://registry.opendata.aws/man-truckscenes/)

The subscriber view combines camera edges, lidar height clusters, Doppler radar points, smoothed vehicle state, and an offline decision rule. Qt renders an interactive CPU-only 3D scene. Traffic models drawn from official 3D annotations can be inspected separately from sensor-derived obstacle volumes. The benchmark compares pipes, Unix stream sockets, POSIX shared memory and iceoryx with the same recorded frame sequence and receiver workload. CPU affinity can be constrained. Redis server logs and per-process run logs are available in the console. The continuous-load test uses recorded lidar sweeps and bounded subscriber queues to compare POSIX shared memory with iceoryx. Application traces identify each chunk by segment and relative offset. RouDi introspection supplies pool and topology data. [Architecture](docs/ARCHITECTURE.md) · [Workbench guide](docs/LEARN.md) · [Results](docs/EXPERIMENTS.md) · [License notices](THIRD_PARTY.md)

Project code is MIT licensed. MAN TruckScenes data is under CC BY-NC-SA 4.0. Raw sensor data and recordings are downloaded or generated locally. [MAN TruckScenes](https://registry.opendata.aws/man-truckscenes/)
