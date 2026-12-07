# DriveIPC

[简体中文](README.md)

DriveIPC is an offline, multi-process AD domain-controller communication lab for Linux. Native C++14 nodes exchange real camera, lidar, millimeter-wave radar and motion data from Boreas through iceoryx Classic **v2.0.8**. The optional C++17 Qt 6 console provides process controls, real device previews, discovery and pool snapshots, and IPC benchmark plots. Experiment configuration and history go to Redis; large sensor packets use shared memory.

![DriveIPC sensor view](docs/driveipc.png)

```bash
sudo apt-get install build-essential cmake ninja-build git libacl1-dev libpng-dev zlib1g-dev python3
sudo apt-get install qt6-base-dev redis-server redis-tools
DRIVE_QT=ON tools/build.sh
tools/demo.sh --redis runs/redis
tools/demo.sh --qt
ctest --test-dir build --output-on-failure
```

The downloader uses the public Boreas object store and prepares a synchronized six-second slice of the original journey. Plan for about 505 MiB of dataset downloads and additional disk space for sensor recordings. The build script can reuse an installed SDK through `ICEORYX_PREFIX`. Set `DRIVE_EXTRA_PREFIX` for a separate Qt SDK. Headless operation and benchmarks use the same native core.

The implemented data processing consists of image statistics, a lidar-sector summary, polar radar intensity statistics, kinematic smoothing of published Applanix poses, and a downstream offline decision demonstration. The comparison covers pipes, Unix stream sockets, mmap'd POSIX shared memory and iceoryx using the same bytes and receiver workload. Application traces identify a chunk by segment plus offset; actual RouDi introspection supplies pool and topology data. See the [architecture](docs/ARCHITECTURE.md), [workbench and source guide](docs/LEARN.md), [results](docs/EXPERIMENTS.md), and [license notices](THIRD_PARTY.md).

Source code is MIT licensed. Boreas data and dataset imagery are attributed to UTIAS ASRL and licensed CC BY 4.0. [Boreas dataset](https://registry.opendata.aws/boreas/)
