# DriveIPC

[English](README.en.md)

DriveIPC 在 Linux 虚拟机上复现辅助驾驶域控制器内部的数据链路。四个独立进程以采集时间回放 Boreas 或 MAN TruckScenes 的相机、激光雷达、毫米波雷达和车辆状态。**iceoryx Classic v2.0.8** 在业务进程间分发共享内存 Chunk。检测、融合、跟踪、离线风险判断、录制及 IPC 实验都可以脱离 Qt 运行。

## 快速运行

Ubuntu 24.04。建议分配至少 4 个 vCPU、5 GiB 内存、512 MiB 可用的 /dev/shm 和 4 GiB 可用磁盘。完整实车片段和多轮录制需要更多磁盘。

    sudo apt-get install build-essential cmake curl git libacl1-dev libpng-dev libjpeg-dev zlib1g-dev python3
    sudo apt-get install qt6-base-dev redis-server redis-tools
    DRIVE_QT=ON tools/build.sh
    tools/demo.sh --qt

构建脚本准备上游 iceoryx、ONNX Runtime 1.22.0 CPU SDK 和 NanoDet 416 权重，后二者按 SHA-256 校验。支持 Linux x86-64 和 aarch64 的官方 SDK。可以用 ICEORYX_PREFIX 指定已安装的 iceoryx，或用 DRIVE_EXTRA_PREFIX 指定独立 Qt SDK。仅运行 IPC 实验时可省略 Qt 和 Redis，也可用 DRIVE_VISION=OFF 构建。停用推理的实车回放须显式传 --model off。

工作台中选择「数据场景 → 城市混合交通」并点击「运行场景」。首次运行会从官方 ZIP 提取对应传感器文件。另有雪天城区和雨天高速。前左相机与三路车顶 LiDAR 的参考流约 10 Hz，六雷达的参考流约 20 Hz，底盘状态约 100 Hz。旧的场景清单可用 --refresh-calibration 补齐标定，无需重新下载传感器载荷。 [TruckScenes 官方数据](https://registry.opendata.aws/man-truckscenes/)

需要长时间观测时，在「数据场景 → Boreas 完整驾驶序列」选择 `boreas-2024-12-04-14-44`。该官方序列实采 **2 分 49.31 秒**，相机约 10 Hz、LiDAR 约 9.61 Hz、Navtech 雷达约 4 Hz、Applanix 约 200 Hz。完整下载流量约 12.90 GiB，本地适配后约 2.83 GiB；启用录制时再为 `capture.drive` 预留约 3 GiB。也可以仅启用监看。 [Boreas 官方数据](https://registry.opendata.aws/boreas/)

    sudo apt-get install python3-numpy python3-pil python3-requests
    python3 tools/boreas.py data/boreas/boreas-2024-12-04-14-44
    ./build/drive-console --manifest data/boreas/boreas-2024-12-04-14-44/manifest.tsv

## 感知、融合与 SR

- CPU 上运行 NanoDet 目标检测，发布真实 2D 检测框、类别和得分。点云进程基于局部地面高度去地面，再用体素聚类和方向拟合提取三维障碍物。
- 以 LiDAR 采集时刻为基准同步底盘、相机检测和雷达。使用官方相机内外参投影障碍物，将图像类别和实测雷达径向速度关联到 LiDAR 提供的三维位置。跨帧跟踪提供 ID 与运动估计。
- 用融合目标计算前向走廊风险，输出距离、目标 ID 和可用的 TTC。Qt 显示同帧风险提示、检测框、三维场景和目标明细。官方标注可在单独的参考模式查看。
- 零拷贝指已经借出的 iceoryx Chunk 由多个进程共享。磁盘读取、图像解码、模型输入、结果序列化和 Qt 渲染各有生产或计算开销。

```mermaid
flowchart LR
    A[清单或 capture.drive] --> C[相机发布]
    A --> L[LiDAR 发布]
    A --> R[毫米波雷达发布]
    A --> S[底盘状态发布]
    C --> V[CPU 视觉检测]
    L --> P[点云去地面与聚类]
    R --> M[雷达回波过滤]
    V & P & M & S --> F[同步融合与目标跟踪]
    F --> D[离线风险判断]
    V & P & M & F & D --> E[SR 订阅进程]
    C & L & R & S --> W[CRC 录制]
    C & L & R & S & D --> O[IPC 监控]
    K[RouDi] --> I[内省进程]
    E & O & I --> Q[Qt 工作台]
    Q --> H[Redis 实验历史]
```

## 录制直放与实验

    tools/demo.sh --output runs/city-record
    python3 tools/run.py --capture runs/city-record/capture.drive --output runs/city-playback
    python3 tools/regression.py --capture runs/city-record/capture.drive --output runs/city-regression
    python3 tools/bench.py --capture runs/city-record/capture.drive --stream lidar --output runs/city-bench
    python3 tools/run.py --scenario recovery --output runs/ipc-recovery
    ctest --test-dir build --output-on-failure

Qt 可在「数据场景」打开录制，然后回放、做两轮回归或用录制载荷比较四种 IPC。「IPC 监控」保留通信拓扑、内存池、Chunk 和 Linux 进程资源。「性能实验」同时提供持续负载、动态订阅、慢端隔离、内存池耗尽和故障自检。运行目录含归档和统计文件。

发布端、订阅端和 IPC 监控默认同屏。用面板标题栏拖拽或通过「视图 → 浮动与停靠」调整位置，正常关闭时保存布局。顶栏提供统一的进度、暂停、继续、倍速与循环。IPC 原始页可按列排序、翻页和双击查看完整原始行。 [Qt 工作台操作](docs/LEARN.md)

项目运行在单机离线环境。融合覆盖单个前向相机、可用 LiDAR 几何和雷达，检测精度和实车实时保证需要独立评估。决策输出用于展示走廊诊断。

- [运行方式与 Qt 操作](docs/LEARN.md)
- [进程架构、协议与时间同步](docs/ARCHITECTURE.md)
- [本机实测结果与复现](docs/EXPERIMENTS.md)
- [简历与面试](docs/INTERVIEW.md)
- [项目许可](LICENSE) · [第三方声明](THIRD_PARTY.md)
