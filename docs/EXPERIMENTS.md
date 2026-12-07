# 可复现的性能与恢复实验

## 平台与方法

验证机为 Ubuntu 24.04 VMware 虚拟机，4 vCPU（AMD Ryzen 5 7640HS），约 5.7 GiB 内存、2.9 GiB /dev/shm。GCC 13.3，DriveIPC 及 iceoryx Classic v2.0.8 使用 Release 构建。系统允许 /proc 资源采集，perf stat 事件探测在 perf_event_paranoid=4 下被拒绝，因此本报告没有硬件计数。时延均取同机单调时钟；常规运行的 trace 含日志成本，对照基准不写每条应用 trace。

对照模式每轮单生产者、两独立消费者、160 个 1 MiB 载荷、目标 100 Hz、消费者额外延迟 0 ms。四种模式都生成相同内容，每个消费者执行相同 CRC32 并返回 ACK。发送者每轮等所有 ACK，最多一个样本在途。Pipe/AF_UNIX 数据走各自的点对点流；mmap POSIX shm 用一个槽、原子发布序号和控制管道；iceoryx 使用一个 Chunk 和共享发布订阅。测试按固定种子轮换顺序。计时从载荷准备和 CRC 后开始、在接收端进入业务工作前结束。应用吞吐按所有消费者交付的有效字节计算。

```bash
python3 tools/bench.py --roudi "$PWD/build-deps/prefix/bin/iox-roudi" \
    --bytes 1048576 --hz 100 --samples 160 --consumers 2 --repeat 3
# 将一帧真实 LiDAR 文件固定作为四种机制的共同载荷
python3 tools/bench.py --roudi "$PWD/build-deps/prefix/bin/iox-roudi" \
    --payload "$(find data/boreas/lidar -type f | sort | head -1)" --samples 60 --hz 40
```

## 本机样本实测

均值、P95、P99 与吞吐为三轮各指标中位数，最大时延列取三轮最大值。每轮都收到 320 次交付。这组实测在接近目标限速的点比较交付开销；约 200 MiB/s 不是带宽上限。 [逐轮原始数值](benchmark-release.csv)

| 机制 | 平均 ms | P95 ms | P99 ms | 最大 ms | 交付 MiB/s |
| --- | ---: | ---: | ---: | ---: | ---: |
| Pipe | 2.732 | 6.928 | 9.502 | 11.688 | 200.741 |
| UDS | 1.120 | 2.592 | 4.624 | 6.053 | 200.545 |
| POSIX shm | 0.186 | 0.419 | 1.896 | 2.924 | 201.094 |
| iceoryx | 0.173 | 0.393 | 1.252 | 3.256 | 201.110 |

在该工作负载下两种共享内存方式的 P95 显著低于两个流式通道，原生 shm 与 iceoryx 接近；iceoryx 这组样本的最坏时延更高，不能据此推断每一种主机和负载都更快。控速、CRC、不同传输的唤醒机制与顺序投递都影响结果。比较带宽时要报告速率、实发数量、确认模式、尾延迟以及是否满足目标计划。

## 真实链路和异常实验

- Boreas 6 秒片段，录制 60 张相机、58 帧 LiDAR、24 条毫米波雷达和 58 条状态。对照文件逐条检查源字节、UTC、序号和 CRC。200 条原始消息在至少两路消费者与发布者日志中匹配同一共享段和相对偏移。
- 压力验证曾运行两个发布者，各 360 条，80 Hz、256 KiB、FIFO 2、慢消费者额外 65 ms。共发布 720，慢端收到 71、缺 649，溢出观察 206 次。缺样集合来自发布和接收序号，溢出观察可能合并多次丢弃。调度和硬件波动会改变数值。
- 单发布者 block 验证为 35 条、160 Hz、64 KiB、慢端额外 18 ms、FIFO 2。慢端收到全部 35 条，有背压，目标 Hz 与实际发样频率明显不同。该试验的参数和多发布者 drop 不同，建议用相同参数复测两种 QoS 再做数量对比。
- 每次以 12 MiB 借用 16 MiB 档，四条贷款同时保留，第五次申请失败；释放后申请成功并重新使用之前出现的相对偏移。上游池空闲低水位是长期统计。
- 动态订阅后对测试消费者发送 SIGKILL，RouDi 日志记录心跳超时并移除该 runtime；新 PID 的订阅端随后又收到真实 IPC 消息。
- RSS 跨进程包含重复页，报告只列进程实际 RSS/PSS。全系统共享内存、进程 RSS、应用 pool 的 chunk 使用量属于不同指标。

同一实际 LiDAR 文件为 4,767,960 字节。40 Hz、两个消费者的两轮试验，iceoryx P95 为 1.096–1.130 ms，POSIX shm 为 1.028–1.364 ms，UDS 为 7.197–7.307 ms，Pipe 为 19.644–23.072 ms。 [真实载荷原始结果](benchmark-real-lidar.csv)
