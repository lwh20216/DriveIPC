# DriveIPC

[English](README.en.md)

DriveIPC 是一个智能驾驶域控制器通信实验工程。四个独立 Linux 发布进程回放真实相机、128 线激光雷达、毫米波雷达和车辆状态。感知、定位、记录、监控和离线决策在各自进程中消费数据，并通过 **iceoryx Classic v2.0.8** 共享同一个 Chunk。录制、IPC 基准和资源监控都可脱离 Qt 运行。

![DriveIPC 真实数据页面](docs/driveipc.png)

## 快速运行

运行环境为 Ubuntu x86-64，建议为示例、编译产物和重录文件预留 4 GiB 磁盘空间。在 Ubuntu 安装所需依赖，Qt 和 Redis 可按使用方式选择。

```bash
sudo apt-get install build-essential cmake ninja-build git libacl1-dev libpng-dev zlib1g-dev python3
# 使用工作台和历史功能时安装如下依赖
sudo apt-get install qt6-base-dev redis-server redis-tools
DRIVE_QT=ON tools/build.sh
tools/demo.sh --redis runs/redis
tools/demo.sh --qt
```

首次下载默认车辆片段约 505 MiB。已有正确版本时可设置 `ICEORYX_PREFIX`。已有 Qt SDK 时用 `DRIVE_EXTRA_PREFIX` 指向 Qt 安装前缀。已有另一个 RouDi 的工作进程时，请先结束此前的 PoSh 工程，再启动 DriveIPC。完整部署、故障定位和操作见[从零学习与 Qt 手册](docs/LEARN.md)。

## 项目能力

- **真实四路传感器**：Boreas Blackfly 5MP PNG、128 线 Velodyne 原始点云、Navtech 毫米波 扫描强度、Applanix 后处理车辆状态。接口按时间戳调度，支持不同频率。
- **多进程业务链路**：亮度和边缘统计、点云前向区域摘要、雷达强度统计、运动先验平滑、基于数据新鲜度的离线策略演示。业务结果通过独立主题发布。
- **内核与中间件实测**：RouDi 内存池、端口、队列、服务发现和 `/proc`；用段 ID、相对偏移、消息序号和进程分辨真正共享的 Chunk。
- **拥塞和恢复**：合成压力工具、多发布者、慢消费者、动态加入退出、SIGKILL 和重新订阅、内存池申请失败与释放后恢复。
- **四种 IPC 基准**：Pipe、Unix socket stream、POSIX shm、iceoryx。统一消息和消费者逻辑，导出逐次实际测量，支持指定真实文件作为对照载荷。
- **原生 Qt 6 与 Redis**：实时看实际数据、通信关系和系统计数；配置并运行实验；从 Redis 读取历史并恢复参数。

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
    O & I --> Q[Qt 控制台]
    Q --> H[Redis 实验历史]
```

## 文档

- [架构、协议与 iceoryx 源码带读](docs/ARCHITECTURE.md)
- [从零部署、GDB、Qt 操作与动手实验](docs/LEARN.md)
- [可复现实验和本机实际结果](docs/EXPERIMENTS.md)
- [简历与面试](docs/INTERVIEW.md)
- [项目许可](LICENSE)及[第三方声明](THIRD_PARTY.md)

使用单一 PC 的同机 IPC 模型演示智能驾驶域控制器的运行模式。决策主题只输出文本/数值等价的诊断事件。案例数据来自 Boreas，许可 CC BY 4.0，代码许可为 MIT。 [Boreas 官方数据与许可](https://registry.opendata.aws/boreas/) · [AUTOSAR Adaptive 设计背景](https://www.autosar.org/standards/adaptive-platform/)
