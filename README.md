# DriveIPC

[English](README.en.md)

DriveIPC 是一个智能驾驶域控制器通信实验工程。四个独立的 Linux 发布进程回放真实相机、激光雷达、毫米波雷达和车辆状态。感知、定位、记录、监控和离线决策在各自的进程中通过 **iceoryx Classic v2.0.8** 消费共享内存中的数据。录制、IPC 基准和资源监控都可脱离 Qt 运行。

![DriveIPC 通信拓扑](docs/driveipc.png)

## 快速运行

运行环境为 Ubuntu x86-64，建议为示例、编译产物和重录文件预留 4 GiB 磁盘空间。在 Ubuntu 安装所需依赖，Qt 和 Redis 可按使用方式选择。

```bash
sudo apt-get install build-essential cmake ninja-build git libacl1-dev libpng-dev libjpeg-dev zlib1g-dev python3
# 使用工作台和历史功能时安装如下依赖
sudo apt-get install qt6-base-dev redis-server redis-tools
DRIVE_QT=ON tools/build.sh
tools/demo.sh --redis runs/redis
tools/demo.sh --qt
```

默认场景是 MAN TruckScenes mini 的城市转弯片段，时长约 19.5 秒。下载工具按字节范围读取官方 ZIP，传感器范围约 118 MiB，另有约 13 MiB 元数据。Qt 打开后点击「运行场景」，切换「订阅端 · SR」看处理结果。兼容 Boreas，可从数据场景菜单切换已准备的清单，或运行 `DRIVE_DATASET=boreas tools/demo.sh --qt`。已有 iceoryx 时可设置 `ICEORYX_PREFIX`，独立 Qt SDK 用 `DRIVE_EXTRA_PREFIX` 指定。 [从零学习与 Qt 手册](docs/LEARN.md) · [TruckScenes 官方数据](https://registry.opendata.aws/man-truckscenes/)

## 项目能力

- **实车四路数据**。前左相机 JPEG、前上方激光雷达点云、前方左右两颗毫米波雷达的回波和相对径向速度，以及车辆位姿和速度。回放按各路采集时间调度。
- **发布端与订阅端可视化**。发布端有原图、点云、雷达和轨迹。独立 SR 进程订阅边缘图、点云占用、区域雷达回波、定位和诊断码，Qt 支持回看记录。官方 3D 标注是可关闭的参考层。
- **内核与中间件实测**。通信拓扑、共享内存和系统资源各自提供易读视图及原始记录。以主题、序号、共享段 ID 和相对偏移核对多个进程消费同一 Chunk。
- **拥塞和恢复**：合成压力工具、多发布者、慢消费者、动态加入退出、SIGKILL 和重新订阅、内存池申请失败与释放后恢复。
- **四种 IPC 基准**：Pipe、Unix socket stream、POSIX shm、iceoryx。统一消息和消费者逻辑，导出逐次实际测量，支持指定真实文件作为对照载荷。
- **原生 Qt 6 与 Redis**。在性能页配置实验与异常测试，从 Redis 读取历史并恢复参数。

```mermaid
flowchart LR
    C[相机进程] --> V[视觉进程]
    L[激光进程] --> P[点云进程]
    R[雷达进程] --> M[雷达摘要进程]
    S[车辆状态进程] --> F[定位进程]
    M --> F
    V --> D[离线决策进程]
    P --> D
    F --> D
    C & L & R & S --> W[录制进程]
    C & L & R & S & D --> O[监控进程]
    K[RouDi] --> I[内省进程]
    V & P & M & F & D --> X[SR 订阅进程]
    X & O & I --> Q[Qt 控制台]
    Q --> H[Redis 实验历史]
```

## 文档

- [架构、协议与 iceoryx 源码带读](docs/ARCHITECTURE.md)
- [从零部署、GDB、Qt 操作与动手实验](docs/LEARN.md)
- [可复现实验和本机实际结果](docs/EXPERIMENTS.md)
- [简历与面试](docs/INTERVIEW.md)
- [项目许可](LICENSE)及[第三方声明](THIRD_PARTY.md)

该工程用单台 PC 演示域控制器的同机通信。离线决策主题只输出诊断码。代码采用 MIT 许可，TruckScenes 数据采用 CC BY-NC-SA 4.0，Boreas 数据采用 CC BY 4.0。下载数据和录制文件保存在本地。 [TruckScenes 官方数据与许可](https://registry.opendata.aws/man-truckscenes/) · [Boreas 官方数据与许可](https://registry.opendata.aws/boreas/)
