# 架构、协议与源码

## 数据与进程

下表描述 TruckScenes 预设对应的载荷。Boreas 使用同样的四个 IPC 主题，其雷达是极坐标强度 PNG，格式差异见 [Boreas 与长时间运行](#boreas-与长时间运行)。每种传感器的发布者与每个业务订阅角色均为独立的 driveipc 进程。

| 实采数据 | IPC 载荷 | 业务输出 |
| --- | --- | --- |
| 前左相机 1980×943 | 官方 JPEG | vision 解码并运行 NanoDet CPU 模型，输出类别、检测框、置信度与预览 |
| 三路车顶 LiDAR | 6 个 float32，前 4 个为车体 x/y/z 与强度 | cloud 去地面、体素聚类，输出高度格与带方向和尺寸的 3D 框 |
| 六路毫米波雷达 | DCR1、点数和 x/y/z/vx/vy/vz/rcs/radial | radar 输出 ROI 内的实际回波位置及相对径向速度 |
| 底盘状态 | 5 个小端 double，依次为 x/y/z/speed/yaw | fusion 发布定位输入，并用它对齐其他传感器帧 |

其余独立角色是 fusion、planning、scene、record 和 monitor。fusion 订阅三个感知主题和底盘状态，发布定位及融合目标。planning 只依赖融合目标。scene 消费六路业务输出，写入 Qt 读取的 scene.json 与历史快照。record 同时消费四路原始数据，monitor 统计原始样本与决策主题，inspect 通过 RouDi 内省和 /proc 获取系统证据。

## 时序与坐标

1. 导入阶段按 TruckScenes 校准和同期位姿把 LiDAR 与雷达变换到各自参考帧的车体坐标，x 向前，y 向左，z 向上。LiDAR 和雷达内部的跨传感器近邻匹配窗分别为 35 ms、30 ms。底盘速度用原始底盘记录，车辆位姿采用 12 ms 内的官方近邻。calibration.txt 使用官方相机内参及 camera-to-ego 外参。 [TruckScenes 数据结构](https://github.com/TUMFTM/truckscenes-devkit/blob/main/docs/schema_truckscenes.md)
2. 在线回放阶段以 LiDAR 的采集 UTC 为基准，相机和雷达的近邻窗分别为 ±70 ms、±55 ms。各进程进度水位确保等待时间窗闭合。底盘在两侧各 45 ms 内插值，航向用最短角路径。边缘缺少插值对时允许 18 ms 内最近值。LiDAR 源时钟推进 600 ms 后可降级输出，并显式标记超时。
3. 融合先将 LiDAR 框从激光帧时刻的车体变到局部世界坐标，再变到相机帧的车体，最后用相机外参的逆变换和针孔投影得到像素框。同一个视觉框至多给一个 LiDAR 障碍物提供语义。雷达回波用相同的运动补偿对齐到 LiDAR 车体坐标，按空间距离关联，保留相对径向速度。这个速度字段的含义与跟踪得到的纵向速度不同。
4. 跟踪用世界坐标下的常速度预测、位置门控和轻量 alpha-beta 更新。ID 第二次匹配变成已确认。输出来自当前 LiDAR 量测，未匹配的历史轨迹至多保留 450 ms 给下一帧关联。没有匹配到视觉的框继续作为未分类障碍显示。
5. planning 计算自车前向走廊内已确认目标的距车头距离及可用 TTC。码 0 表示缺少位姿，1 表示走廊内无告警，2 表示达到距离或 TTC 阈值。诊断使用按当前传感器安装位置设定的简化车头参数。SR 以同一个融合序号和采集时间绑定风险目标。官方标注用于参考模式，感知、融合和决策均直接读取业务输入。

## IPC、录制与构建

1. tools/run.py 启动 RouDi、发布端、业务节点及内省节点。单调时钟门文件同步起跑。末尾用各输入的 EOS 标记确认完整排空。等待超时、样本数缺失和 loan 失败在结果中可见。
2. driveipc publish 用 Dataset::read 把清单文件或录制文件中的载荷读到 Loan Chunk。driveipc consume 用 WaitSet 按到达事件取样。Received 析构释放当前订阅者的引用。等待上限用于检查连接和终止。
3. vision/scene 的解码或小结果复制是应用处理开销。原始 JPEG、点云和雷达按借用的共享块扇出。上游相对指针段 ID 和偏移提供可对照证据。
4. DRVLOG02 在 8 字节签名后存放小端 uint32 标定长度以及标定文本。余下每条是 40 字节小端 Header、payload、payload CRC32。Header 包含流、序号、采集 UTC、发送单调时间、长度和格式标记。录制先写 .partial，关闭后原子更名。DRVLOG01 仍可读，旧录制可以通过 --calibration 提供外参。回放保留首轮采集时间及序号并重写发送时钟，多轮间隔加 750 ms，避免同步窗跨轮误匹配。
5. 直接回放的内存索引记录偏移、时间与长度，四个发布进程各读自己的数据。过短、流类型错误或大小超限在索引阶段报错，读取时校验 CRC。高频底盘录制队列默认 64，可用 --record-state-queue 调整。
6. drive-core 和业务 IPC 使用 C++14，C++17 的 drive-vision 适配 ONNX Runtime CPU SDK，链接 libpng 和 libjpeg。Qt6 Widgets 使用 C++17。Python 标准库完成下载、编排和实验汇总。Redis 通过仅本机可访问的 Unix socket 保存实验配置与摘要。

## Boreas 与长时间运行

- 适配器枚举官方 S3 下每条公开序列的相机、Velodyne LiDAR 和 Navtech 雷达对象，保留文件名中的采集时戳。相机转为 1224×1024 JPEG，LiDAR 转到车体轴、裁剪工作区并在区内每三个回波保留一个。雷达极坐标 PNG 原样传输。Applanix 在传感器时间范围内保持约 200 Hz，打包至单文件。清单可附加字节偏移与长度，发布进程读取对应帧或状态条目。 [Boreas 官方数据结构](https://github.com/utiasASRL/pyboreas/blob/master/DATA_REFERENCE.md)
- DVCAL02 在相机内外参后加入雷达到车体的旋转与平移。第二代 Navtech 图像按 6,859 列与约 0.0438 m 分辨率解码。阈值来自当前扫描的强度分布，小范围抑制相邻峰，输出用校准变换转到车体坐标的强度回波。空间关联保留强度，只有具备速度字段的毫米波输入才会填写径向速度。 [Boreas Road Trip 雷达格式](https://journals.sagepub.com/doi/pdf/10.1177/02783649261479362#page=6)
- 监督器原子发布 `playback.tsv` 的单调时钟锚点、源时间位置、倍速和暂停位。四个发布进程据此计划各自的真实采集帧，同一个时钟驱动所有 Qt 面板。运行中定位会排空旧进程图，然后在选中源时间启动新片段。首轮和定位后的首帧保留源序号。周期边界用连续的回放时间编号，源数据仍按原采集顺序读取。
- GUI 用一个定时器刷新可见停靠面板。原始表按页读追加日志，SR 历史用 UTC 和文件偏移按需加载。统计按进程逐个读取 trace，再聚合采样时延和共享 Chunk 证据。源载荷、完整历史和录制都留在磁盘。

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
