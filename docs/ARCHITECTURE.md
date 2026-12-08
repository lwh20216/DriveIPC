# 架构、协议与源码

## 工程模型

域控制器将传感器生产、计算、记录和监控划分为独立进程，用服务发现组织通信。这个工程在一台 Linux 机器上演示 POSIX 进程与服务化通信问题。 [AUTOSAR Adaptive](https://www.autosar.org/standards/adaptive-platform/)

| 实采数据 | Wire 结构 | 当前业务处理 |
| --- | --- | --- |
| TruckScenes 前左相机 1980×943 | 官方 JPEG 字节 | libjpeg 灰度解码，计算平均亮度、抽样边缘数量和边缘预览 |
| TruckScenes 前上方 LiDAR | 六个 float32 字段，前四个是车体坐标 x/y/z 与强度，后两个保留 | 区域过滤、最近前向点、1 m 平面占用格 |
| TruckScenes 车头左右雷达 | `DCR1`、`uint32` 点数，逐点存储 `x y z vx vy vz rcs radial`，字段为 float32 | 车体区域回波过滤，输出位置和相对径向速度 |
| TruckScenes 车辆位姿和底盘速度 | 5 个小端 double（`x y z speed yaw`） | 短时间运动预测与位置加权，雷达摘要只参与时间新鲜度标记 |

离线规则根据视觉、点云和定位消息的 UTC 时间差与前向点位置输出 0/1/2 诊断码。定位用车辆状态的量测和速度做平滑，雷达摘要只提供新鲜度信息。`scene` 订阅这五路结果，在释放 iceoryx 样本前复制处理后的少量预览数据，落盘为 `scene.json` 和 `scene-history.jsonl`。Qt 将雷达和占用格投影为 BEV，另外以虚框叠加按时间匹配的官方 3D 标注。虚框由数据集标注文件提供。 [TruckScenes 官方数据结构](https://github.com/TUMFTM/truckscenes-devkit/blob/main/docs/schema_truckscenes.md)

支持新数据源的方法是实现 `Dataset` 接口或生成 `manifest.tsv`。每行依次为整数 UTC 微秒、传感器名、相对载荷路径。`tools/truckscenes.py` 从官方 ZIP 按需读取，利用标定将 LiDAR、雷达转换到自车坐标，右雷达帧最多配对 40 ms 内的左雷达帧。Boreas 适配器继续使用 PNG 相机、六字段 LiDAR、Navtech 极坐标强度及 Applanix 位姿。Navtech 的订阅结果可用极坐标强度推得回波位置，速度字段只用于 TruckScenes 这类有真实相对速度的点云。 [Boreas 传感器参考](https://github.com/utiasASRL/pyboreas/blob/master/DATA_REFERENCE.md)

## 调用链和链接

1. tools/run.py 的 supervise 启动与管理 RouDi 及子进程。就绪屏障通过同一个单调时钟门文件同步起跑。
2. driveipc publish → Dataset::read → Loan → UntypedPublisher::publish。源文件读入借来的 payload。生产者在发布前标记采集 UTC、序号和单调时钟。
3. driveipc consume → WaitSet → UntypedSubscriber::take → Received → Logic::consume。局部 RAII 对象离开作用域后释放引用。边缘、前向点、雷达摘要和姿态各自向下游发布。
4. driveipc inspect 的 Listener 接收进程主题，ServiceDiscovery 查询注册服务，类型化订阅采集 pool、port、queue 和 throughput。CPU 与内存使用 Linux /proc，统计快照原子重命名提交。
5. drive-console 通过 QProcess 调同一监督器；日志、TSV 与 JSON 支持独立运行和回看。Redis 保存在私有 Unix socket 上的 AOF；每次结果和配置作为一个条目持久化。
6. CMake 静态 `drive-core` 使用 C++14、zlib、iceoryx_posh 和 Threads。`driveipc` 另链接 libpng 和 libjpeg，`drive-bench` 链接 `drive-core`。启用 `DRIVE_QT` 会追加 C++17 的 `drive-console`（Qt Widgets）。Python 标准库负责下载、进程编排与汇总。

录制从 DRVLOG01 开始，随后为 40 字节小端 Header、payload 和 payload CRC32。Header 包含 magic、类型、序号、UTC 微秒、发送单调时间与长度。格式按 Linux x86-64 设计。tests/verify_capture.py 对照原始文件验证字节、序号与 UTC。

## iceoryx 源码带读

1. 读 iceoryx_posh/source/runtime/posh_runtime.cpp 的 runtime 注册、端口申请。查 source/roudi 的应用心跳和丢失进程清理代码，再对照异常退出的 RouDi 日志。
2. 读 iceoryx_posh/source/mepoo/memory_manager.cpp 的尺寸选池以及 mem_pool.cpp 的 Chunk 空闲索引。拿 12 MiB 贷款走 16 MiB 档作练习。
3. 读 iceoryx_hoofs/internal/relocatable_pointer/base_relative_pointer.hpp。段 ID 加相对偏移可以映射出当前进程的虚拟地址。用同一主题、序号、段和偏移证明共享对象。池组编号和相对指针段 ID 是不同口径。
4. 对照 mepoo 中的 shared_chunk.cpp、chunk_management.hpp 与发布订阅 building_blocks 的 chunk_sender、chunk_receiver、chunk_distributor。追引用计数增加、队列分发和归零回收，结合上游空闲表及无锁队列。部分管理、等待和 QoS 路径使用同步原语。
5. 在自己的 core.cpp 看 Loan 的发布权转移和 Received 析构。进程被 SIGKILL 时回收来自 RouDi，而非应用析构函数。inspect.cpp 中的内省 Listener 利用互斥保护进程列表，用 relaxed 原子记录通知数。

## 真实观测的边界

- 应用埋点记录 loan、publish、take、release 与 Chunk 身份。release 是本地引用结束。其他队列、消费者和发布端可以仍持有同一个块。池变化和恢复申请是回收证据；界面没有读取内部实时引用计数。
- 不同内省 topic 非原子联合快照。短暂变化可能落在采样周期之间，队列索引关联时须考虑端口动态变化。
- CPU 是 CPU jiffies 的周期差值，以单核 100% 表示。RSS 可能重复计入共享页，PSS 取自 smaps_rollup，无法读时标为 -1。系统 Shmem 和 /dev/shm 使用量面向整台虚拟机。
- 零拷贝指同机已发布 Chunk 的 payload。源文件读取、JPEG/PNG 解码、业务计算、SR 快照以及录制分别产生开销。

[iceoryx Classic v2.0.8 源码](https://github.com/eclipse-iceoryx/iceoryx/tree/v2.0.8)
