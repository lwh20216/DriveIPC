# DriveIPC

[简体中文](README.md)

DriveIPC is an offline, multi-process driving domain controller communication lab for Linux. C++14 nodes exchange real camera, lidar, millimeter-wave radar, and vehicle state data through iceoryx Classic **v2.0.8**. The C++17 Qt 6 console shows source frames, a bird’s-eye view of actual subscriber results, and readable and raw views of topology, shared memory, and Linux process metrics. Redis stores experiment history and configuration.

![DriveIPC topology view](docs/driveipc.png)

```bash
sudo apt-get install build-essential cmake ninja-build git libacl1-dev libpng-dev libjpeg-dev zlib1g-dev python3
sudo apt-get install qt6-base-dev redis-server redis-tools
DRIVE_QT=ON tools/build.sh
tools/demo.sh --redis runs/redis
tools/demo.sh --qt
ctest --test-dir build --output-on-failure
```

By default, the downloader prepares a 19.5-second urban turn from MAN TruckScenes mini. HTTP range requests fetch about 118 MiB of sensor ZIP data plus about 13 MiB of metadata. `DRIVE_DATASET=boreas tools/demo.sh --qt` prepares and opens the older Boreas preset. Use `ICEORYX_PREFIX` for an existing iceoryx install or `DRIVE_EXTRA_PREFIX` for a separate Qt SDK. Headless operation and benchmarks use the same native core. [MAN TruckScenes](https://registry.opendata.aws/man-truckscenes/)

The subscriber view combines a native camera edge preview, lidar grid occupancy, radar points with signed relative radial speed, smoothed vehicle state, and an offline diagnostic rule. Official 3D annotations are available as a toggleable reference overlay. The benchmark compares pipes, Unix stream sockets, POSIX shared memory and iceoryx with the same payload and receiver workload. Application traces identify each chunk by segment and relative offset. RouDi introspection supplies pool and topology data. [Architecture](docs/ARCHITECTURE.md) · [Workbench guide](docs/LEARN.md) · [Results](docs/EXPERIMENTS.md) · [License notices](THIRD_PARTY.md)

Project code is MIT licensed. MAN TruckScenes data is under CC BY-NC-SA 4.0 and Boreas data is under CC BY 4.0. Raw sensor data and recordings are downloaded or generated locally. [MAN TruckScenes](https://registry.opendata.aws/man-truckscenes/) · [Boreas](https://registry.opendata.aws/boreas/)
