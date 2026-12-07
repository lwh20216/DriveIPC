# 架构、协议与源码

## 工程模型

域控制器将传感器生产、计算、记录和监控划分为独立进程，用服务发现组织通信。这个工程在一台 Linux 机器上演示 POSIX 进程与服务化通信问题。 [AUTOSAR Adaptive](https://www.autosar.org/standards/adaptive-platform/)

| 实采数据 | Wire 结构 | 当前业务处理 |
| --- | --- | --- |
| Blackfly 2448×2048 | 官方 PNG 字节 | libpng 解码并计算平均亮度和抽样边缘数量 |
| Velodyne Alpha Prime | float32 x/y/z、强度、通道、时间 | 区域点过滤、最近前向距离 |
| Navtech CIR204-H | 带 11 字节元数据的极坐标 PNG | 统计强回波和峰值 bin，按 0.0596 m/bin 换算；显示原始强度 |
| Applanix 后处理状态 | 5 个小端 double | 短时间运动预测与位置加权；雷达摘要只参与时间新鲜度标记 |

离线规则根据视觉、点云和定位消息的 UTC 时间差是否小于 0.5 秒，输出 0/1/2 诊断码。定位没有把雷达测量当作位置观测；如需完整融合，需要额外的校准和物理观测模型。合成 stress 工位单独用于施加压力。 [Boreas 传感器参考](https://github.com/utiasASRL/pyboreas/blob/master/DATA_REFERENCE.md)

支持新数据源的方法是实现 Dataset 接口或生成 manifest.tsv。每行依次为采集 UTC 微秒、传感器名、相对载荷路径。入口约定原始格式，不同硬件格式需在适配器转码。VoD 访问涉及核验资格，ZOD 也适合作为后续候选；Boreas 原始四路齐全且可匿名按对象下载。 [VoD](https://intelligent-vehicles.org/datasets/view-of-delft/) · [ZOD](https://zod.zenseact.com/)

## 调用链和链接

1. tools/run.py 的 supervise 启动与管理 RouDi 及子进程。就绪屏障通过同一个单调时钟门文件同步起跑。
2. driveipc publish → Dataset::read → Loan → UntypedPublisher::publish。源文件读入借来的 payload。生产者在发布前标记采集 UTC、序号和单调时钟。
3. driveipc consume → WaitSet → UntypedSubscriber::take → Received → Logic::consume。局部 RAII 对象离开作用域后释放引用。边缘、前向点、雷达摘要和姿态各自向下游发布。
4. driveipc inspect 的 Listener 接收进程主题，ServiceDiscovery 查询注册服务，类型化订阅采集 pool、port、queue 和 throughput。CPU 与内存使用 Linux /proc，统计快照原子重命名提交。
5. drive-console 通过 QProcess 调同一监督器；日志、TSV 与 JSON 支持独立运行和回看。Redis 保存在私有 Unix socket 上的 AOF；每次结果和配置作为一个条目持久化。
6. CMake 静态 drive-core 使用 C++14、zlib、iceoryx_posh 和 Threads。driveipc 另链接 libpng；drive-bench 链接 core。启用 DRIVE_QT 会追加 C++17 的 drive-console（Qt Widgets）。Python 标准库负责下载、进程编排与汇总。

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
- 零拷贝指同机已发布 Chunk 的 payload。源文件读取、PNG 解码、业务计算和落盘分别产生开销。

[iceoryx Classic v2.0.8 源码](https://github.com/eclipse-iceoryx/iceoryx/tree/v2.0.8)
