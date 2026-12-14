# DriveIPC

[English](README.en.md) · [版本发布](https://github.com/lwh20216/DriveIPC/releases) · [问题反馈](https://github.com/lwh20216/DriveIPC/issues)

[架构与协议](docs/ARCHITECTURE.md) · [Qt 工作台](docs/CONSOLE.md) · [性能测试](docs/EXPERIMENTS.md) · [可选 iceoryx 补丁](patches/README.md)

[![Linux build and IPC tests](https://github.com/lwh20216/DriveIPC/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/lwh20216/DriveIPC/actions/workflows/ci.yml?query=branch%3Amain)
[![GitHub release](https://img.shields.io/github/v/release/lwh20216/DriveIPC)](https://github.com/lwh20216/DriveIPC/releases/latest)
[![MIT License](https://img.shields.io/github/license/lwh20216/DriveIPC)](LICENSE)

DriveIPC 是面向智能驾驶域控制器场景的 **Linux 多进程 IPC 实验工程**。它把同一台机器上的实录相机、LiDAR、雷达和车辆状态送到独立的感知、融合、录制和监控进程，用真实业务负载研究大载荷扇出、尾延迟、慢消费者和共享内存回收。Qt 工作台与无界面 CLI 使用同一套 C++ 后端。

DriveIPC 实现数据适配与时钟、业务进程、采样证据、录放、故障实验和 Qt 控制台。内存池、共享 Chunk、引用计数、发布订阅和服务发现由 **上游 iceoryx Classic v2.0.8** 提供。图像检测使用第三方 NanoDet 模型及 ONNX Runtime CPU SDK。数据来自 Boreas 和 MAN TruckScenes 的实车采集。工程适用于 IPC 选型、进程联调、录制回归和离线算法负载测试。部署范围为单机 Linux 离线回放，决策输出为风险诊断。

- [运行界面](#运行界面) · [快速上手](#快速上手) · [数据集](#数据集)
- [系统架构](#系统架构) · [零拷贝与观测证据](#零拷贝与观测证据) · [录放与实验](#录放与实验)
- [四种 IPC 实测](#四种-ipc-实测) · [技术栈与源码](#技术栈与源码) · [测试与排障](#测试与排障) · [许可与贡献](#许可与贡献)

## 运行界面

![DriveIPC Qt 三面板，左侧实录传感器，右侧实测融合 SR，下方 IPC 拓扑](docs/screenshots/workbench.png)

Qt 工作台打开 **Boreas 完整序列的实际运行归档**。左侧查看相机、点云俯视、Navtech 雷达强度及车辆轨迹。右侧为订阅端生成的 3D SR。下方为运行中保存的 IPC 拓扑快照，时间与上方的归档浏览位置各有自己的含义。相机、LiDAR 和雷达素材由 UTIAS ASRL 发布，截图包含 DriveIPC 适配与可视化后的内容。[Boreas 数据与署名](THIRD_PARTY.md#boreas-screenshot-attribution)

<details>
<summary>共享内存与 Chunk、结构化原始监控表、四种 IPC 性能面板</summary>

![Qt 内存池已用块和同 Chunk 观测证据](docs/screenshots/chunk-pools.png)

![Qt 原始系统采样表，显示 PID、线程、CPU、RSS 和 PSS](docs/screenshots/process-samples.png)

![Qt 四种 IPC 对照，显示 TruckScenes 实录 LiDAR 的三轮 P95](docs/screenshots/ipc-benchmark.png)

</details>

## 快速上手

验证环境为 **Ubuntu 24.04 x86-64**。建议 4 个逻辑核、至少 512 MiB 可用 `/dev/shm` 和数 GiB 磁盘空间。Docker 默认的 64 MiB 共享内存不足以承载默认 RouDi 池。依赖下载和数据准备需要网络。CPU 推理可在普通虚拟机中运行。

### 构建并启动 Qt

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

Qt 需要 **6.4 或更新版本**及 C++17 编译器，核心 IPC 目标使用 C++14。构建脚本安装固定版本的 iceoryx 到本地前缀，校验下载的 CPU ONNX Runtime SDK 和模型。已有独立安装可设置 `ICEORYX_PREFIX`。Qt 在线安装包可通过 `DRIVE_EXTRA_PREFIX` 传入 CMake 前缀。Qt 的运行与实验默认写入 Redis 历史，请确保 `redis-server`、`redis-cli` 在 `PATH`。监督器按需启动自己的 Unix socket 实例。

如需使用本地 Classic v2.0.8 源码，可指定独立的构建目录。Qt 和 CLI 会启动该版本配套的 RouDi。补丁应用和对照测试见 [可选 iceoryx 补丁](patches/README.md)。

```bash
ICEORYX_SOURCE="$PWD/../iceoryx-classic" DRIVE_BUILD=build-source DRIVE_QT=ON JOBS=2 tools/build.sh
DRIVE_BUILD=build-source tools/demo.sh --qt
```

如果只想看一条真实消息，构建后可直接执行 `./build/drive-console --trace docs/lidar-196.tsv --stream lidar --seq 196`。这个入口使用仓库内的事件摘录，不启动业务进程，也无需准备数据集。

首次运行 `tools/demo.sh --qt` 会准备 TruckScenes 城市片段，然后打开工作台。点击「运行场景」，看到发布、感知和 IPC 状态后，可浮动任一停靠面板。

| 面板 | 常用操作 | 观察的数据 |
| --- | --- | --- |
| 发布端 | 从「数据场景」选清单或录制。使用共享时间轴、暂停、倍速、循环 | 四路原始传感器、发布进度、采集频率 |
| 订阅端 · SR | 旋转或缩放 3D SR。切换二维俯视、融合目标明细、原始订阅快照 | 六路业务输出和匹配时差。带标注的清单可切换官方参考层 |
| IPC 监控 | 查看通信拓扑、共享内存与 Chunk、系统资源。原始页可排序、分页和查看完整行 | RouDi 端口、队列、池和 /proc，以及应用生命周期埋点 |
| 性能实验 | 在「视图」打开面板，配置载荷来源、频率、样本数和消费者。选择四种 IPC 对照、持续负载或故障自检 | P95 曲线、逐轮结果和运行目录中的 CSV/JSON |
| 历史与日志 | 从历史打开运行目录或刷新 Redis 记录 | Redis 摘要、监督器输出、各进程日志及 Redis 服务日志 |

「视图 → 浮动与停靠」和 `Ctrl+Alt+1…5` 切换独立窗口。正常退出保存布局，亦可恢复默认布局。拆分面板期间后台继续运行。回放期间定位会从目标源时间启动一个新进程会话。[详细操作与 Qt Creator](docs/CONSOLE.md)

在「共享内存与 Chunk」按主题筛选，双击样本即可看到各进程何时取得和释放本地引用。[查看第 196 帧的收发时间线](docs/screenshots/chunk-timeline.png)

### 不依赖 Qt 的运行方式

已经构建 Qt 版本时，可直接执行以下录制命令。仅命令行构建时，用 `DRIVE_QT=OFF JOBS=2 tools/build.sh` 替换构建行，只需基础依赖。

```bash
tools/demo.sh --qos block --queue 24 --output runs/first-scene
python3 tests/verify_capture.py runs/first-scene/capture.drive data/truckscenes/city-mixed/manifest.tsv
python3 tools/run.py --capture runs/first-scene/capture.drive --qos block --queue 24 --output runs/first-replay
```

每次使用空的运行目录。监督器启动 RouDi、等待节点订阅就绪、打开同步起跑门，再收齐 EOS、保存 `result.json` 和进程日志。直接运行 `driveipc` 单个角色时才需要自己启动 RouDi。CLI 默认省略 Redis，可用 `--redis runs/redis` 记录历史。纯 IPC 构建可用 `DRIVE_VISION=OFF`，进行场景回放时同时向 `tools/run.py` 传 `--model off`，视觉输出此时为解码和摘要。单独压测池和队列不需要数据集。

## 数据集

| 来源 | DriveIPC 实际接入 | 适配结果 |
| --- | --- | --- |
| [Boreas](https://registry.opendata.aws/boreas/) | 单前向 5 MP 相机、128 线 Velodyne、360° Navtech、Applanix GNSS/INS 后处理状态。完整默认序列 169.31 秒，实测采集约 10 / 9.6 / 4 / 200 Hz | 相机缩放为 1224×1024 JPEG，LiDAR 转换到车体轴并裁剪/抽样，雷达保留原极坐标 PNG，原生状态打包。回波提供强度与位置 |
| [MAN TruckScenes v1.2-mini](https://registry.opendata.aws/man-truckscenes/) | 左前相机、三路车顶 LiDAR、六路毫米波雷达、底盘状态及近邻官方位姿。城市混合片段约 19.5 秒，实测约 10 / 10 / 19.5 / 100 Hz | 官方 JPEG、车体帧合并 LiDAR、带相对径向速度的 DCR1 雷达点、局部轨迹。可单独查看官方标注参考 |

```bash
# TruckScenes 快速演示也会自动准备此预设（约 285 MiB 网络流量）
python3 tools/truckscenes.py data/truckscenes/city-mixed --preset city-mixed
# 其余预设为 city-snow、highway-rain。首次导入选择新目录。
# Boreas 完整默认序列实测下载 12.90 GiB，适配后载荷约 2.83 GiB
sudo apt-get install -y python3-numpy python3-pil python3-requests
boreas=data/boreas/boreas-2024-12-04-14-44
python3 tools/boreas.py "$boreas" --sequence boreas-2024-12-04-14-44 --workers 4
./build/drive-console --manifest "$boreas/manifest.tsv"
```

Boreas 再次执行同一命令可以复用已转换的数据。用新目录配合 `--offset` 和 `--seconds` 可以导入连续实采摘录。循环播放重复选中的时间范围，完整序列使用官方源文件的采集时序。较慢机器可取消录制或降低倍速。其他数据集需要写适配器，生成 **无表头 TSV** `utc_us stream relative_path [offset length]`、匹配的载荷和 `calibration.txt`，然后在 Qt 打开清单，或向 CLI 传 `--manifest`。LiDAR 载荷按每点 6 个 float32 读取，前四个值为 XYZ 和强度；车辆状态为 5 个 float64（XYZ、速度和航向）。[协议与坐标约定](docs/ARCHITECTURE.md)

## 系统架构

```mermaid
flowchart LR
    RAW["官方实车数据"] --> IMPORT["Python 下载与适配"]
    IMPORT --> SRC["manifest.tsv / 本地载荷"]
    CAP["capture.drive"] --> PUBS["4 个 C++ 发布进程"]
    SRC --> PUBS
    QT["Qt Widgets 工作台"] --> SUP["Python 监督器 / CLI"]
    CLI["终端"] --> SUP
    SUP -.-> RD["RouDi"]
    SUP -.-> PUBS
    SUP -.-> SUBS["8 个 C++ 业务进程"]
    SUP -.-> INS["inspect"]
    RD -.-> IPC["iceoryx 共享内存及端口"]
    PUBS --> IPC --> SUBS
    SUBS --> CAP
    SUBS --> OUT["SR 快照、trace、result.json"]
    RD -.-> INS
    PROC["Linux /proc"] --> INS
    INS --> OUT --> QT
    SUP --> REDIS["可选 CLI / Qt 默认 Redis 历史"]
```

实线为运行数据或文件，虚线为监督、管理或内省关系。标准录制拓扑外还有独立的基准和压力运行模式。Qt 使用 `QProcess` 调度监督器。Qt 传感器预览按发布记录定位本地源文件，SR 则读取订阅端的业务快照。

### 进程通信拓扑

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
    P1 --> A["4 路原始主题"]
    P2 --> A
    P3 --> A
    P4 --> A
    A --> REC["record"]
    A --> M
```

每个角色是同一个 `driveipc` 可执行文件的独立实例。上图「4 路原始主题」是图面上的合并标记。原始信号分别通过各自的 iceoryx 主题交付给各订阅者。原始主题和派生主题共 10 个。Recorder 可关闭。实际订阅表位于 [src/node.cpp](src/node.cpp#L332-L355)。

### 传感器数据流

```mermaid
flowchart LR
    IMG["JPEG"] --> DET["解码、NanoDet CPU、筛选检测框"]
    PC["XYZ / 强度"] --> CL["局部地面估计、体素聚类、3D 框"]
    RP["DCR1 点 / 极坐标 PNG"] --> RR["带速度或强度的车体回波"]
    EGO["XYZ、速度、航向"] --> PO["近邻位姿和角度插值"]
    DET --> SY["LiDAR UTC 锚点、时间窗与运动补偿"]
    CL --> SY
    RR --> SY
    PO --> SY
    SY --> TR["投影及关联、世界坐标跟踪"]
    TR --> DE["前向走廊距离和可用 TTC"]
    TR --> SR["Qt 投影的 3D SR"]
    DE --> SR
```

LiDAR 聚类提供当前障碍物几何。融合对齐相机、雷达和底盘时戳，利用标定和近邻车体运动，把视觉类别与雷达观测关联给 LiDAR 框。跟踪赋予连续 ID 和世界坐标速度估计。规划角色根据已确认目标计算前方走廊风险。Boreas 当前 PNG 解码路径输出强度观测；TruckScenes 的径向速度来自公开点记录。规划范围限于离线诊断，未做车辆控制、安全认证或识别精度标定。[处理细节](docs/ARCHITECTURE.md)

## 零拷贝与观测证据

```mermaid
sequenceDiagram
    participant P as Publisher
    participant M as Shared MemoryPool
    participant A as Subscriber A
    participant B as Subscriber B
    P->>M: loan(Header + payload)
    M-->>P: Shared Chunk
    Note over P,M: 读取源数据并写入借到的 payload
    P->>A: 发布同一 Chunk 的引用
    P->>B: 发布同一 Chunk 的引用
    A->>M: take 后读取共享映射
    B->>M: take 后读取共享映射
    A-->>M: Received 析构释放本地引用
    B-->>M: Received 析构释放本地引用
    Note over M: 最后一个持有引用消失后归池
```

- `Loan` 在适配的固定尺寸池中借用块，发布前通过 RAII 管理借用权。一个块可进入多个订阅 FIFO，`WaitSet` 驱动业务进程取样。共享段在各地址空间的虚拟地址可不同。内存池、相对指针转换和引用计数由 iceoryx 管理。
- `Trace::event` 记录主题、序号、共享段 ID、相对偏移。监督器检查发布记录与至少两个订阅者的 `take` 是否匹配。完整 Boreas 原速运行得到 **45,115 条**原始及业务主题的同 Chunk 证据。[完整运行记录与参数](docs/EXPERIMENTS.md#boreas-完整序列与-qt-监控)
- `release` 表示本地持有结束。其他订阅者、队列和发布端可继续持有引用。池计数与再次借到同一位置用于观察全局回收。内省是周期快照，界面展示可观测事件与统计，内部逐次引用计数未暴露。
- 零拷贝范围为 **同机发布后已填充 payload 的扇出**。磁盘读取、解码、业务结构构造、录制与 Qt 绘制有各自的复制或计算成本。

## 录放与实验

```bash
# 一次录制可用于业务回归和四种 IPC 对照
python3 tools/regression.py --capture runs/first-scene/capture.drive --output runs/first-regression
python3 tools/bench.py --capture runs/first-scene/capture.drive --stream lidar --hz 60 --consumers 2 --output runs/capture-bench
# 固定原生频率和压力频率，比较原生 shm 与 iceoryx 的持续积压
python3 tools/continuous.py --manifest data/truckscenes/city-mixed/manifest.tsv \
  --rates native,120 --readers 4 --seconds 4 --queue 4 --chunks 8 --slow-ms 45 --output runs/continuous
python3 tools/run.py --scenario pool --output runs/pool
python3 tools/run.py --scenario recovery --hz 45 --bytes 262144 --output runs/recovery
```

| 功能 | 成功时可核对的证据 |
| --- | --- |
| 录制与直放 | `capture.drive` 为 DRVLOG02，内含标定、原始载荷、序号、采集时间及 CRC32，支持读取 DRVLOG01。可通过 `driveipc source-info --capture … --verify 1` 校验 |
| 两轮回归 | 比较四路原始包内容指纹及六路业务结果的序号、时间、CRC。传 `--baseline` 可与旧的 `semantic.json` 比较 |
| 队列与慢端 | `drop` 丢最旧消息，`block` 允许反压。对照实收序号和各消费者 `missing_sequences`，队列溢出观察次数与实际缺样数量分别统计 |
| 耗尽与恢复 | 12 MiB 申请持有四个 16 MiB 池的块，观察第五次失败、主动释放和重新借到此前的共享位置 |
| 动态订阅与异常退出 | 故障自检让慢端持块，测进程退出、RouDi 发现并清理旧 runtime、新 PID 接收并释放。仅对实验进程注入故障 |

## 四种 IPC 实测

**v3.1.0，实录 TruckScenes LiDAR，Ubuntu 24.04.3 VMware 虚拟机。** AMD Ryzen 5 7640HS、4 vCPU、5.7 GiB RAM，Release 构建，实验与 RouDi 绑定其中两核。四种传输按同一顺序循环使用 64 帧真实载荷，每轮发送 180 次、目标 60 Hz、1 个生产者、2 个消费者，每帧等待两端 ACK。所有 12 轮均交付 360 次、557,269,440 字节，序列指纹 `4f6aecdc79e2260c` 一致。下表除最大值外取三轮指标中位数。CPU 以一个逻辑核占满为 100%。每轮将同次采样中生产者和两消费者的 PSS 相加，再对该轮的聚合值取峰。

| 传输机制 | 平均 ms | P95 ms | P99 ms | 最大 ms | 交付 MiB/s | CPU % | 峰值组 PSS MiB |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Pipe | 3.850 | 9.354 | 13.704 | 27.410 | 177.507 | 21.43 | 102.28 |
| Unix Domain Socket | 1.904 | 4.855 | 6.703 | 13.636 | 177.835 | 14.55 | 102.35 |
| POSIX shm | 0.375 | 1.405 | 2.293 | 3.590 | 177.963 | 7.94 | 103.79 |
| iceoryx | 0.410 | 1.570 | 3.262 | 5.394 | 177.723 | 8.68 | 103.35 |

时延从发送准备完成后到接收端进入校验前，吞吐包含向两个消费者实际交付的字节。这组受限速的 ACK 实验中，两种共享内存方案的尾延迟都低于流式通道，原生单槽 shm 的 P95 和 CPU 用时略低于 iceoryx。四种方式都接近设定速率，带宽上限需另测。CPU/PSS 来自 `/proc` 定时采样，排除 RouDi、监督器和内核缓冲；数据集预载入也占用内存。资源开销与协议开销需结合架构判断。

```bash
python3 tools/bench.py --manifest data/truckscenes/city-mixed/manifest.tsv --stream lidar \
  --hz 60 --samples 180 --consumers 2 --repeat 3 --cpu-cores 2 --output runs/v31-lidar-bench
```

[逐轮 CSV](docs/benchmark-v3.1-lidar.csv) · [CPU/RSS/PSS 原始汇总](docs/benchmark-v3.1-resources.csv) · [采样、历史对照与持续负载](docs/EXPERIMENTS.md)

## 技术栈与源码

| 技术 | 实际职责 |
| --- | --- |
| C++14、STL、RAII | IPC 协议、Chunk 借用/归还、文件、进程角色、跟踪、Linux 对照实验 |
| iceoryx Classic 2.0.8 | RouDi、共享内存池、注册与发现、Untyped 发布订阅、WaitSet、内省 |
| Linux POSIX、/proc | pipe/socketpair、shm_open/mmap、进程信号、时钟、CPU/RSS/PSS 和映射 |
| C++17、Qt6 Widgets | QProcess、定时刷新、QDockWidget、原始表模型、QPainter 3D SR 投影 |
| ONNX Runtime、NanoDet | CPU 模型执行、公开预训练权重。DriveIPC 实现图像预处理、解码和后处理 |
| libpng / libjpeg / zlib | PNG/JPEG 解码、载荷 CRC32 |
| Python 3、Shell、CMake/CTest | 官方数据导入与现有进程编排、依赖安装、分目标构建、单元和集成测试 |
| Redis | 实验摘要及历史列表。传感器走 IPC，详细日志和录制保存在磁盘 |
| GitHub Actions | Ubuntu 构建、合成夹具的单测和多进程集成。手动工作流可验证真实 TruckScenes |

```text
DriveIPC/
├── CMakeLists.txt      # 静态库、四个应用目标及测试目标
├── config/            # RouDi 分档池配置、TruckScenes 场景表
├── include/drive/     # 消息协议、数据源接口、感知/Fusion/Scene API
├── src/               # C++ 进程、传输实验与 Qt 工作台
├── tools/             # 构建、数据导入、监督器、实验、回归
├── tests/             # C++ 单测、Python 集成、录制独立校验
├── docs/              # 架构、运行手册、实验数据和截图
├── patches/           # 可选 Classic 补丁、构建说明和许可
└── .github/           # CI 和贡献入口
```

| 入口 | 负责内容 |
| --- | --- |
| [core.cpp](src/core.cpp)、[capture.cpp](src/capture.cpp)、[workload.cpp](src/workload.cpp) | `drive-core`，协议、数据源、IPC RAII、录放和供实验用的有界载荷 |
| [node.cpp](src/node.cpp)、[inspect.cpp](src/inspect.cpp) | `driveipc` 模式分派、发布、订阅、业务、内省与 /proc |
| [camera.cpp](src/camera.cpp)、[vision.cpp](src/vision.cpp)、[processing.cpp](src/processing.cpp)、[fusion.cpp](src/fusion.cpp)、[scene.cpp](src/scene.cpp) | 图片解码与检测、点云及雷达、同步跟踪、决策、SR 快照 |
| [bench.cpp](src/bench.cpp)、[continuous.cpp](src/continuous.cpp) | `drive-bench` ACK 四路对照和 `drive-continuous` 独立发布压测 |
| [console.cpp](src/console.cpp)、[console_views.cpp](src/console_views.cpp)、[trace_index.cpp](src/trace_index.cpp)、[sr_view.cpp](src/sr_view.cpp)、[telemetry_table.cpp](src/telemetry_table.cpp) | `drive-console` 的停靠工作台、显示面板、SR 和原始表 |
| [run.py](tools/run.py)、[truckscenes.py](tools/truckscenes.py)、[boreas.py](tools/boreas.py) | 后端生命周期、回放控制与结果聚合、真实数据适配 |

## 测试与排障

```bash
ctest --test-dir build --output-on-failure
ctest --test-dir build -N
python3 tests/integration.py --bin build --roudi "$(cat build/roudi-path.txt)" \
  --manifest "$PWD/data/truckscenes/city-mixed/manifest.tsv"
```

脚本构建会注册 `drive-unit` 和 `drive-ipc-integration`，开启 `DRIVE_QT=ON` 时还会运行离屏测试 `drive-qt-trace`。自配 CMake 目录时可用 `-DDRIVE_TEST_ROUDI=/path/to/iox-roudi` 启用集成测试；直接调用集成脚本可附加真实清单。各运行优先检查 `result.json`，再检查 `roudi.log`、角色日志及 `trace-*.tsv`。

| 症状 | 检查 |
| --- | --- |
| RouDi 无法启动、就绪超时 | 检查同一用户是否已有运行、`df -h /dev/shm`、`roudi.log`。正常停止已有会话 |
| Qt 找不到或运行后 Redis 保存报错 | 检查 Qt 6.4+、`DRIVE_QT=ON`、`DRIVE_EXTRA_PREFIX`，以及两条 Redis 命令可用性。后端产物保存在运行目录 |
| Boreas 缺 Python 依赖或下载中断 | 安装 NumPy、Pillow、Requests，减少 `--workers`，用相同目录与参数继续 |
| 播放变为 `degraded` | 检查借用失败、订阅缺样和下游产量。降低倍速，用 block 策略及适当队列复测 |
| SR 中目标缺类别或速度 | 核对标定、输入时戳及关联情况。匹配不上时保留 LiDAR 障碍物，未测到的字段显示为空 |

**已知限制。** 单机、离线、CPU 回放，普通 Linux 调度及虚拟机负载会改变尾延迟。缺少硬件实时和车规安全保证。当前语义检测覆盖单前向相机，几何/同步算法采用轻量启发式；模型精度、跟踪稳定性和极端天气覆盖需专门评估。数据导入支持指定格式与标定，其他来源需适配。后续方向包括可移植的测量环境、重复测试置信区间、统一遥测时轴及更多传感器适配。

## 许可与贡献

DriveIPC 代码使用 [MIT](LICENSE)。可选的 Classic 补丁保留 [Apache-2.0](patches/LICENSE) 许可。依赖、权重和数据保留各自条款。Boreas 为 CC BY 4.0，MAN TruckScenes 为 CC BY-NC-SA 4.0；原始/转换数据和录制通过官方来源和本地工具准备。[第三方声明](THIRD_PARTY.md)

欢迎提交可复现的 IPC 测量、数据适配与缺陷修复。问题报告请附版本、平台、构建参数和脱敏日志，变更通过 pull request 审查。[贡献指南](CONTRIBUTING.md) · [GitHub Issues](https://github.com/lwh20216/DriveIPC/issues)
