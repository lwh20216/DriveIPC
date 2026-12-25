# DriveIPC

面向自动驾驶多传感器场景的 Linux / C++ 零拷贝多进程通信、融合回放与可观测平台，基于 **iceoryx Classic 2.0.8** 构建。

![Platform](https://img.shields.io/badge/Platform-Linux%20(Ubuntu%2024.04)-2F6FEB)
![C++](https://img.shields.io/badge/C%2B%2B-14%20%2F%2017-00599C)
![IPC](https://img.shields.io/badge/IPC-iceoryx%20Classic%202.0.8-1F883D)
![UI](https://img.shields.io/badge/UI-Qt%206%20Widgets-41CD52)
![Build](https://img.shields.io/badge/Build-CMake%203.16%2B-064F8C)
[![Release](https://img.shields.io/badge/Release-v3.4.0-orange)](https://github.com/lwh20216/DriveIPC/releases/tag/v3.4.0)
[![License](https://img.shields.io/badge/License-MIT-blue)](LICENSE)

[English](README.en.md) · [运行效果演示](#运行效果演示) · [核心功能](#核心功能) · [系统架构](#系统架构与核心实现) · [性能实测](#实测性能与关键结论) · [快速部署](#快速上手) · [文档索引](#目录结构与文档索引) · [版本记录](#版本记录)

---

## 运行效果演示

![DriveIPC 实时多传感器回放与零拷贝观测演示](docs/assets/demo.gif)

> 画面为 **Boreas 路线 A** 的真实多进程 1× 回放（Qt 6 浅色工作台，`indexed` + `batch=8`）：左侧同步预览四路原始输入，右侧实时绘制实测 BEV 点云、雷达强度峰、相机水平视场、3D 跟踪框与 NanoDet 彩色检测；中栏前半段展示 10 主题实时 **IPC 拓扑 DAG**（绿线代表段号、偏移、长度与 CRC32 均核验通过的多读者同块匹配），后半段切换展示 **共享内存池利用率、琥珀色历史峰值与多读者 Chunk 扇出表**（含 `2 / 0x...` 共享地址与实时释放状态）。

<details>
<summary>查看高清静态截图（工作台 / 共享内存池 / 单帧 Chunk 甘特时间线）</summary>

| 实时拓扑与多传感器融合 | 共享内存池与 Chunk 扇出 | 单帧零拷贝时间线（LiDAR #196） |
| :---: | :---: | :---: |
| ![工作台主界面](docs/assets/workbench.png) | ![共享内存与 Chunk](docs/assets/shared-memory.png) | ![Chunk 甘特时间线](docs/screenshots/chunk-timeline.png) |

</details>

---

## 核心功能

- **多传感器独立多进程流水线**：以 Boreas 实采路线（A 城市道路 / B 雪地道路）或本地录像 `capture.drive` 为输入，启动 4 个发布进程、4 个处理进程（相机 / LiDAR / 毫米波雷达 / 车辆状态）、融合跟踪、离线规则、场景快照、监控审计与可选录制进程（启用录像共 **10 个业务主题、10 个发布端口、24 个订阅端口**）。
- **零拷贝共享内存通信与逐帧同块审计**：基于 iceoryx Classic 2.0.8 的 Untyped 接口、`Loan`/`Received` RAII 封装与 `BaseRelativePointer` 相对偏移，按主题、序号、共享段、偏移、长度、时间戳和 CRC32 交叉核对多进程同块交付。
- **可配置时间对齐、有界批量与可选预读**：支持 `strict`（严格水位）、`indexed`（离线时间戳预匹配）、`adaptive`（80/115/130 ms 并行等待预算）三种融合策略；规则进程支持 `WaitSet` 有界批量取样（`--batch 1..8`）；LiDAR 发布端支持可选双缓冲后台预读（`--prefetch on|off`）。
- **慢消费者隔离、背压与进程崩溃回收**：支持丢旧保新（`drop`）与阻塞背压（`block`）策略；内置内存池耗尽恢复演练及动态订阅者持块 `SIGKILL` 后的 RouDi 自动清理与地址复用验证。
- **浅色 Qt 6 观测工作台与策略对比**：通过 `QProcess` 异步监管无界面后端，提供交互式 BEV 俯视、RGB 视觉检测预览、实时 IPC 拓扑 DAG、共享内存池进度条、Chunk 生命周期甘特图、`/dev/shm` 与 PSS/CPU 趋势图，以及**两份历史回放 `result.json` 策略对比**。
- **离线录制校验与四种 IPC 公平基准**：支持四路原始输入原子落盘与逐包回放校验（`tests/verify_capture.py --pipeline`）；内置 `pipe`、`uds`（`AF_UNIX`）、POSIX `shm`、`iceoryx` 在同步逐帧和持续非阻塞两种模式下的公平对照工具。

---

## 系统架构与核心实现

```mermaid
flowchart TD
    files["Boreas A / B 或 capture.drive"] --> pub["4 个发布进程\npub-camera / pub-lidar / pub-radar / pub-state"]
    roudi["iox-roudi 守护进程\nconfig/roudi.toml"] -. "UDS 注册 / 服务发现 / 崩溃回收" .-> pub
    pub -->|camera ~10 Hz| vision["vision\n解码 / RGB预览 / NanoDet"]
    pub -->|lidar ~9.6 Hz| cloud["cloud\n去地面 / 聚类 / 4096点"]
    pub -->|radar ~4 Hz| radar["radar\nNavtech 强度峰投影"]
    pub -->|state ~200 Hz| vehicle["vehicle\n路程累计 / 航向角速度"]
    pub -->|四路原始输入| monitor["monitor\n传输观测与审计"]
    pub -->|四路原始输入| record["record（可选）\n原子写 capture.drive"]
    vision -->|vision| fusion["fusion\nstrict / indexed / adaptive"]
    cloud -->|cloud| fusion
    radar -->|radar_summary| fusion
    vehicle -->|pose ~200 Hz| fusion
    fusion -->|tracks| planning["planning\n离线规则（batch 1..8）"]
    planning -->|decision| monitor
    vision & cloud & radar & vehicle & fusion & planning --> scene["scene\n有界历史 + 对齐快照"]
    scene -->|scene.json + history 索引| qt["Qt 6 工作台\ndrive-console"]
    inspect["inspect\niceoryx 内省 + /proc"] -->|ports / pools / maps / resources TSV| qt
    sup["tools/run.py\nPython 监督器"] -. "启停 / 时钟 / 参数透传 / 审计" .-> pub
    sup -. "QProcess 异步调用" .-> qt
```

1. **共享内存池与零拷贝边界**：[`config/roudi.toml`](config/roudi.toml) 预分配 5 档固定池（4 KiB×192、128 KiB×40、2 MiB×32、8 MiB×22、16 MiB×4，合计约 **373 MiB**）。发布端 `Loan` 直接将载荷写入共享 Chunk，各订阅端 `Received` 通过 `WaitSet` 唤醒后只读共享同一物理页；`publish()` 前快照元数据并在交接后清空本地指针，析构自动归还引用。**零拷贝仅覆盖已写入消息的跨进程扇出**——磁盘读取、图像解码/推理、派生消息打包、录制和 UI 绘制仍存在必要复制（见 [架构说明](docs/ARCHITECTURE.md) 与 [LiDAR #196 事件记录](docs/lidar-196.tsv)）。
2. **iceoryx Classic 可选源码优化**：默认使用上游原版 v2.0.8。[`patches/iceoryx-2.0.8-chunk.patch`](patches/iceoryx-2.0.8-chunk.patch) 在发送、入队、取样与在用表登记等单链移交处移动 `SharedChunk`（减少冗余原子引用计数操作，每个队列仍保留独立引用），并在历史容量为 0 时跳过历史维护锁；同时修复了 `iceoryx_meta` 二次配置时的头文件安装路径漂移问题（见 [补丁说明](patches/README.md)）。
3. **融合同步、有界批量与可选预读**：
   - CLI `tools/run.py` 默认 **`--sync strict`**；Qt 新开场景默认 **`indexed`**；两者默认 **`--batch 8`**、**`--prefetch off`**。打开历史运行自动恢复原参数，旧记录缺 `batch` 字段按 `1` 显示。
   - | 策略 | 行为 | 适用场景 |
     | --- | --- | --- |
     | `strict` | 等各路采集时间越过参考时刻后再做窗内最近邻匹配（相机 ±70 ms、雷达 ±55 ms） | 确定性对照基线 |
     | `indexed` | 预索引清单/录像时间戳以跳过无候选与历史已到达的无效等待；**实际结果仍经 iceoryx 到达** | 离线回放与回归 |
     | `adaptive` | 从点云入队起设雷达 80 ms、相机 115 ms、位姿 130 ms 并行预算，显式标记超时/复用/降级 | 在线弱实时参考 |
   - 仅单输入规则进程 `planning` 启用有界批量取样（每帧仍独立 RAII 归还 Chunk），多输入进程保持单帧轮转以防 ~200 Hz `pose` 挤占低频传感器。
4. **背压、池耗尽与崩溃恢复**：`WAIT_FOR_CONSUMER` 约束队列满时的发布行为，阻塞回放遭遇 `RUNNING_OUT_OF_CHUNKS` 时以 5 ms 步长做 500 ms 有界重试；高频 `state`/`pose` 单独放大队列容量以避免盲目扩张 2 MiB 点云队列。动态订阅者持块被 `SIGKILL` 后，RouDi 移除失联运行时并清理 `UsedChunkList`，后续帧在同一共享段偏移处成功复用块。
5. **Qt 与实时数据面解耦**：`scene` 进程以 100~150 ms 节流与 `Tracks`/`Decision` 错帧延后策略原子写入 `schema 4` 快照（`points_f32le` + `jpeg_b64`），Qt 工作台完全不订阅 iceoryx 共享块，通过 `FileStamp` 增量读取、160 KB 有界滑窗 `TraceIndex` 渲染拓扑 DAG 与甘特时间线，并将融合帧车速与最新原始 `pose` 车速分离显示（见 [Qt 工作台说明](docs/CONSOLE.md)）。

---

## 实测性能与关键结论

> 以下数据全部来自仓库实测记录与 Release 说明，**严格区分** IPC 机制差异、上层流水线优化与中间件微基准三类口径，绝不混淆。

### 1. 四种 Linux IPC 机制公平对照

环境：Ubuntu 24.04 x86-64 VM（4 vCPU、GCC 13.3、Release、上游 iceoryx 2.0.8），固定随机种子打乱顺序，每组 3 轮中位数，源自 [`docs/results/comparison.csv`](docs/results/comparison.csv)（单向延迟不含读盘、准备、接收 CRC 与绘图）。

| 负载 × 读者 | 机制 | P50 (µs) | P95 (µs) | P99 (µs) | 交付 MiB/s | CPU (%) | PSS (MiB) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 64 KiB × 1 | `pipe` | 210.4 | 2,179.4 | 2,665.6 | 6.25 | 5.73 | 0.90 |
| 64 KiB × 1 | `uds` | 112.3 | 705.6 | 1,209.4 | 6.25 | 3.13 | 0.88 |
| 64 KiB × 1 | `shm` | 72.6 | 119.8 | 184.6 | 6.25 | 1.84 | 0.76 |
| 64 KiB × 1 | `iceoryx` | 77.4 | 119.3 | 208.0 | 6.25 | 2.08 | 3.08 |
| **LiDAR × 2** | `pipe` | 1,978.7 | 3,417.5 | 3,922.9 | 91.81 | 12.59 | 72.03 |
| **LiDAR × 2** | `uds` | 691.3 | 1,461.9 | 1,942.9 | 91.81 | 9.47 | 72.00 |
| **LiDAR × 2** | `shm` | 96.5 | **151.6** | 338.1 | 91.81 | **5.13** | 68.88 |
| **LiDAR × 2** | `iceoryx` | 99.7 | 353.7 | 400.2 | 91.81 | 5.22 | 75.87 |
| **1 MiB × 4** | `pipe` | 3,786.3 | 6,442.3 | 8,342.7 | 399.96 | 48.49 | 6.09 |
| **1 MiB × 4** | `uds` | 1,091.6 | 1,963.1 | 2,324.7 | 399.95 | 30.38 | 6.05 |
| **1 MiB × 4** | `shm` | 95.3 | 344.9 | 431.6 | 399.93 | **14.96** | 2.01 |
| **1 MiB × 4** | `iceoryx` | 87.4 | 354.9 | 428.1 | 399.96 | 15.50 | 6.90 |

> **解读**：大载荷多读者下，共享内存方案 CPU 用量显著低于逐连接内核拷贝的 `pipe` / `uds`。单槽 `shm` 尾延迟最低但依赖固定拓扑与全员 ACK；`iceoryx` 另含 `RouDi` 常驻开销约 **0.11–0.12% CPU** 与 **374–375 MiB PSS**（预分配池），换取动态发现、无锁多队列、慢端隔离与崩溃回收能力。

### 2. 上层业务流水线端到端优化（v3.4.0）

环境：4 vCPU VM、Release、Boreas A/B 各前 30 s、1× 原速、预热缓存、NanoDet 开启、队列 8、`block` 策略、预读与录制关闭；每组跑 2 轮（第二轮反序）合并 576 帧 LiDAR。**指标为 LiDAR 发布 → 规则输出（含融合等待与处理，不含读盘与 Qt 渲染）**，源自 [v3.4.0 Release 说明](https://github.com/lwh20216/DriveIPC/releases/tag/v3.4.0)。

| 路线与策略 | 融合 → 规则 P95 (ms) | 端到端 P50 (ms) | **端到端 P95 (ms)** | P99 (ms) | Max (ms) | 平均 CPU (%) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| A 严格单帧（旧版） | 50.46 | 153.99 | 254.57 | 265.79 | 282.77 | 69.35 |
| A 严格批量（`batch=8`） | **0.24** | 144.12 | 252.12 | 267.61 | 306.76 | 64.57 |
| **A 预匹配批量（`indexed + batch=8`）** | **0.25** | **40.77** | **78.18** (-69.3%) | **92.72** | **116.76** | 67.88 |
| B 严格单帧（旧版） | 50.47 | 156.76 | 256.84 | 267.41 | 294.36 | 71.56 |
| B 严格批量（`batch=8`） | **0.28** | 146.63 | 255.18 | 262.55 | 270.67 | 67.29 |
| **B 预匹配批量（`indexed + batch=8`）** | **0.22** | **45.75** | **79.67** (-69.0%) | **84.72** | **92.43** | 68.87 |

- 前 30 秒对照中，每条路线每轮 6 个业务主题共 **7,285 条消息**的序号、采集时间、长度与 CRC32 逐条一致，零丢帧、零超时。
- 第一轮独立对照中，`adaptive` 将路线 A 端到端 P95 由 253.62 降至 **121.41 ms**（-52.1%，伴随超时/降级标记与 CPU 上升）；`--prefetch on` 将冷缓存发布抖动 P95 由 6.05 降至 **1.52 ms**（-74.9%），因增加 CPU/RSS 且未改善端到端延迟，保持默认关闭。
- **注意**：上述 ~69% 端到端降幅来自消除低频雷达无效等待的上层调度优化，**不是** iceoryx 传输本身提速；且短片段结果不能直接外推至实车在线输入。

### 3. iceoryx 可选补丁微基准（进程内句柄交接）

单线程、8 B 载荷、预热 5,000 次、测量 100,000 条、两版交替 10 轮绑核中位数（源自 [`docs/benchmark-chunks.csv`](docs/benchmark-chunks.csv) 与 [`docs/chunk-ref-counts.csv`](docs/chunk-ref-counts.csv)）：

| 读者数 | 历史深度 | 原版 (ns/条) | 补丁版 (ns/条) | 降幅 |
| ---: | ---: | ---: | ---: | ---: |
| 1 | 0 | 367.0 | 324.9 | -11.5% |
| 3 | 0 | 699.3 | 650.9 | -6.9% |
| 8 | 0 | 1,538.8 | 1,445.2 | -6.1% |
| 1 | 4 | 522.6 | 508.0 | -2.8% |
| 3 | 4 | 865.0 | 822.5 | -4.9% |
| 8 | 4 | 1,708.0 | 1,634.0 | -4.3% |

独立 `gcov` 插桩统计（6 组共 630,000 条发送）：`fetch_add` 合计由 `21,419,997` 降至 `3,464,997`（减少 **17,955,000** 次），最终 `freeChunk()` 保持 **315,003** 次不变。该基准仅衡量单进程句柄交接开销，不包含跨进程调度与业务计算。

### 4. 全程回放与故障恢复摘要

- **全程回放**（[`docs/results/replay.json`](docs/results/replay.json)）：路线 A（169.31 s）78,978 次发布 / 195,818 次配对取还；路线 B（368.01 s）171,664 次发布 / 425,623 次配对取还；均为 0 缺帧、0 身份不匹配、0 借块失败。
- **压力与恢复**（[`docs/results/faults.json`](docs/results/faults.json)）：80 Hz / 256 KiB / 慢端 30 ms 下，`drop` 快端 200/200、慢端 86/200（`publish` P95 `36.35 µs`），`block` 两端 200/200（`publish` P95 `32.00 ms`）；16 MiB 池占满 4 块后第 5 次申请失败，归还即复用；`dynamic-1` 持块被 `SIGKILL` 后，RouDi 回收并由 seq 76 在同一偏移 `12330208` 处复用，快端 360/360 无损。更多实验见 [`docs/EXPERIMENTS.md`](docs/EXPERIMENTS.md)。

---

<a id="快速上手"></a>
## 环境要求与快速部署

- **系统**：Linux（已验证 Ubuntu 24.04 x86-64）。
- **共享内存**：默认池约需 373 MiB，建议 `/dev/shm` 可用空间 **≥ 512 MiB**（容器启动建议 `--shm-size=1g`）。
- **构建产物**：首次运行 `tools/build.sh` 会拉取 iceoryx Classic v2.0.8、ONNX Runtime CPU SDK 与 NanoDet 模型。

### 1. 安装依赖并编译测试

```bash
sudo apt-get update
sudo apt-get install -y build-essential git cmake curl libacl1-dev libpng-dev \
  libjpeg-dev zlib1g-dev qt6-base-dev python3 python3-numpy python3-pil python3-requests

# 完整构建（含 Qt 6 工作台与 NanoDet 推理）
DRIVE_QT=ON JOBS=2 tools/build.sh

# 无界面精简构建（跳过 Qt 与 ONNX Runtime）
# DRIVE_QT=OFF DRIVE_VISION=OFF JOBS=2 tools/build.sh

# 运行单元、Qt 离屏与真实多进程集成测试
ctest --test-dir build --output-on-failure
```

### 2. 无需下载数据集即可体验

```bash
# 查看实录单帧 LiDAR #196 的多进程共享内存生命周期甘特图（无需 RouDi）
build/drive-console --trace docs/lidar-196.tsv --stream lidar --seq 196

# 运行四种 IPC 机制公平对照（1 MiB × 2 读者，50 Hz）
python3 tools/bench.py --bytes 1048576 --consumers 2 --hz 50 --seconds 3 --repeat 3
```

### 3. 下载 Boreas 路线并启动回放 / 策略对比

路线 A 约 169 s（下载 ~13 GiB，转换后 ~2.9 GiB），路线 B 约 368 s（下载 ~31.5 GiB，转换后 ~6.4 GiB）。

```bash
# 下载并校验路线 A（路线 B 改为 --route B）
python3 tools/boreas.py --route A
python3 tools/boreas.py --route A --verify

# 启动浅色 Qt 工作台（默认 indexed + batch=8 + prefetch=off）
DRIVE_ROUTE=A tools/demo.sh --qt

# 无界面回放并校验四路录制与十主题流水线
A=data/boreas/boreas-2024-12-04-14-44/manifest.tsv
python3 tools/run.py --manifest "$A" --sync indexed --batch 8 --qos block --queue 16 --output runs/route-a
python3 tests/verify_capture.py runs/route-a/capture.drive "$A" --pipeline
build/drive-console --open-run runs/route-a

# 复现两轮 A/B 性能对照（每次使用新输出目录）
python3 tools/replay_ab.py runs/compare-indexed --indexed --seconds 30 --repeats 2
python3 tools/replay_ab.py runs/compare-prefetch --seconds 30 --repeats 2
```

---

## 目录结构与文档索引

```text
DriveIPC/
├── config/roudi.toml       # 共享内存段与 5 档固定 Chunk 池配置
├── include/drive/          # 协议头、RAII、预读、融合、回放区间定义
├── src/                    # C++ 处理节点、四种 IPC 基准与 Qt 6 工作台
├── patches/                # 可选 iceoryx Classic v2.0.8 引用计数补丁及微基准说明
├── tools/                  # 构建、Boreas 导入、进程监督、A/B 对照与回归脚本
├── tests/                  # C++ 单元测试、Qt 离屏测试、多进程集成与录制校验
├── docs/                   # 架构/部署/工作台/实验文档、实测 CSV/JSON 与演示素材
├── CMakeLists.txt
├── THIRD_PARTY.md          # Boreas 数据与第三方软件署名许可
└── LICENSE                 # MIT
```

| 文档 | 内容 |
| --- | --- |
| [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md) | 进程拓扑、时间与坐标约束、快照 schema 4、所有权生命周期与审计边界 |
| [`docs/DATASETS.md`](docs/DATASETS.md) | Boreas A/B 数据准备、预处理字段、部署与无界面运行参数 |
| [`docs/CONSOLE.md`](docs/CONSOLE.md) | Qt 6 工作台读图、交互操作、IPC 拓扑/Chunk 监控与缓存清理 |
| [`docs/EXPERIMENTS.md`](docs/EXPERIMENTS.md) | 全量回放、四种 IPC 基准、持续负载、故障恢复与录制回归细节 |
| [`patches/README.md`](patches/README.md) | iceoryx Classic v2.0.8 可选补丁构建、微基准与计数验证 |
| [`docs/lidar-196.tsv`](docs/lidar-196.tsv) | Boreas 路线 A 第 196 帧真实多进程收发事件摘录 |

### 验证边界

- 平台仅用于单机离线回放与 Linux IPC 工程验证，不包含数据集目标标注真值，无车辆执行控制接口。
- 点云俯视显示实测点，雷达为旋转强度图，相机框来自可选 NanoDet CPU 推理；聚类、关联、估速与近距提示均属于算法输出。

---

## 版本记录

- [**v3.4.0**](https://github.com/lwh20216/DriveIPC/releases/tag/v3.4.0) — 新增离线时间戳预匹配（`indexed`）、分级并行等待（`adaptive`）、规则有界批量消费（`--batch`）、可选 LiDAR 双缓冲预读（`--prefetch`）及 Qt 回放策略对比与帧对齐车速显示。
- [**v3.3.1**](https://github.com/lwh20216/DriveIPC/releases/tag/v3.3.1) — 浅色 Qt 工作台重构、画布增量渲染与按需页签刷新。
- [**v3.3.0**](https://github.com/lwh20216/DriveIPC/tree/v3.3.0) — 交互式 BEV、RGB 视觉检测、全局 IPC 拓扑 DAG 与 Chunk 甘特监控。
- [**v3.2.0**](https://github.com/lwh20216/DriveIPC/releases/tag/v3.2.0) — 单帧共享内存收发时间线、增量日志索引与可选 iceoryx 引用计数补丁。

[MIT](LICENSE) · [第三方软件与 Boreas 数据许可](THIRD_PARTY.md) · [参与贡献](CONTRIBUTING.md)
