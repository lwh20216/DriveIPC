# 可复现的性能与恢复实验

本页记录跨进程传输、持续负载和故障恢复测试。单线程的 Chunk 分配与收发数据见 [Classic 补丁基准](../patches/README.md#基准结果)。

## v3.1 实录 LiDAR 四传输复测

在 Ubuntu 24.04.3 VMware 虚拟机上使用 Release 二进制（GCC 13.3、CMake 3.28），源码为 `v3.1.0`。宿主 CPU 为 Ryzen 5 7640HS，虚拟机 4 vCPU、5.7 GiB RAM。监督器、RouDi 和被测进程继承两个逻辑核的亲和性。用城市混合预设的已转换 LiDAR 前 64 帧循环发送。每轮 180 帧、目标 60 Hz、两个消费者、无外加处理延迟。四种机制每轮均交付 360 次、557,269,440 字节，指纹皆为 `4f6aecdc79e2260c`，没有错过整帧周期。每种机制运行三轮，随机种子由工具固定。 [逐轮对照](benchmark-v3.1-lidar.csv)

```bash
python3 tools/bench.py --manifest data/truckscenes/city-mixed/manifest.tsv --stream lidar \
  --hz 60 --samples 180 --consumers 2 --repeat 3 --cpu-cores 2 --output runs/v31-lidar-bench
```

载荷准备、填充与发送前校验在时延起点之前。接收端记录到达时刻后做 CRC，发回包含序号、到达时刻与 CRC 的 ACK。发送端收到两端 ACK 才进入下一帧。吞吐以周期首时点到最后 ACK 的有效交付字节为分子，包含两个消费者的接收量。这样可以比较控速、单帧在途时的交付代价，饱和带宽与队列积压另用持续试验。原生 POSIX 共享内存在此场景采用一槽、发布序号和控制管道。iceoryx 的动态发现、任意订阅扇出与 RouDi 清理属于额外能力。

CPU 和内存从另一核上的进程每约 100 ms 采集一次。沿监督器的 `/proc/<pid>/task/<pid>/children` 找到对应的 `drive-bench` 和两个已就绪子进程。对三个进程的 `stat` 用户态、内核态 tick 做首尾差分，除以采样间隔得到单核 100% 口径的组 CPU。对同一轮采样中三个 `status:VmRSS` 和 `smaps_rollup:Pss` 分别聚合，取每轮峰值。进程组排除 RouDi、监督器和采样器，RSS 会重复计算共享页，PSS 对共享页按所有映射进程分摊。它们都含预载入载荷与程序开销。这里没有汇总内核 Pipe/Socket 缓冲或 RouDi 的独立内存，也没有把组 PSS 解释为传输自身的净开销。 [CPU/RSS/PSS 按轮记录](benchmark-v3.1-resources.csv)

| 方法 | 组 CPU 中位数 | 组 RSS 峰值中位数 | 组 PSS 峰值中位数 |
| --- | ---: | ---: | ---: |
| Pipe | 21.43% | 298.29 MiB | 102.28 MiB |
| UDS | 14.55% | 298.43 MiB | 102.35 MiB |
| POSIX shm | 7.94% | 302.89 MiB | 103.79 MiB |
| iceoryx | 8.68% | 310.14 MiB | 103.35 MiB |

在这组实测中，两种共享内存方案以较低 CPU 完成相近的交付吞吐。原生 shm 的 P95 为 1.405 ms，iceoryx 为 1.570 ms，Pipe 为 9.354 ms。与下文其他试验相比，共享内存方式在不同条件下相互领先。方法选择还取决于消费者生命周期、发现、丢帧策略和后续部署方式。重新测量时需保留逐轮数据、载荷指纹、调度条件和模式参数。

## Boreas 完整序列与 Qt 监控

本机下载了 `boreas-2024-12-04-14-44` 的 3,999 个官方相机、LiDAR 和雷达对象。按采集时间关联 33,863 条 Applanix 状态后，数据清单覆盖 **169.31 秒**。原始下载量约 12.90 GiB，适配后传感器载荷共约 2.83 GiB。数据没有通过短片循环延长。 [Boreas AWS 数据](https://registry.opendata.aws/boreas/)

| 数据主题 | 原采集平均频率 | 原速回放并录制 | Qt 在 1.5 倍速下回放 |
| --- | ---: | ---: | ---: |
| 相机 | 10.00 Hz | 1,694 | 1,694 |
| LiDAR | 9.61 Hz | 1,627 | 1,627 |
| Navtech 毫米波雷达 | 4.01 Hz | 678 | 678 |
| Applanix 车辆状态 | 200.00 Hz | 33,863 | 33,863 |

两次均发布完整的六路业务结果，未观察到队列溢出或 Chunk 借用失败。1× 回放使用 block 策略、队列容量 24。录制的 37,862 条载荷逐包匹配清单数据、UTC、序号与 CRC。发布者和多个订阅者匹配相同 Chunk 身份的原始与业务样本共 45,115 条。原速测试 CPU 视觉推理 P95 约 30.64 ms。由 LiDAR 发布到决策发布的 P95 约 308.29 ms，包含低频雷达时间窗闭合及业务处理。

    python3 tools/run.py --manifest data/boreas/boreas-2024-12-04-14-44/manifest.tsv \
        --qos block --queue 24 --output runs/boreas-record
    python3 tests/verify_capture.py runs/boreas-record/capture.drive data/boreas/boreas-2024-12-04-14-44/manifest.tsv
    ./build/drive-console --manifest data/boreas/boreas-2024-12-04-14-44/manifest.tsv \
        --qos block --queue 24 --speed 1.5 --no-record --demo --monitor-tab 2 --raw

Qt 实测使用三面板默认布局及 IPC 原始表刷新。另用城市混合片段在运行中逐个拆分、调整窗口大小和重新停靠，期间 RouDi PID 和发送序号连续。关闭并重新打开应用后恢复了已保存的浮动窗口。回放控制测试覆盖暂停后的序号冻结、倍速切换、循环边界以及定位到 10.300 秒后保持暂停并从目标时刻继续。

## 实车感知、录制回放与恢复

当前链路在 4 vCPU、5.7 GiB 内存的 VMware 虚拟机上用 NanoDet CPU 两线程跑完约 19.5 秒的 TruckScenes 城市混合片段。发布、录制和离线决策以原采集时钟运行。

| 指标 | 本机实测 |
| --- | ---: |
| 四路原始包全量核验 | 2,723 条，逐条匹配数据、UTC、序号与 CRC |
| 相机检测与融合输出 | 195 帧推理，196 帧 LiDAR 融合和前向决策 |
| 推理耗时 P50 / P95 | 19.76 / 31.78 ms |
| LiDAR 发布到离线决策发布 P95 | 142.14 ms |
| 发布者与多订阅者匹配相同 Chunk | 3,888 条，含原始和业务主题 |
| 同步超时、Chunk 借用失败 | 0 / 0 |

195 帧汇总共输出 606 个二维检测框。196 帧包含 4,724 个三维目标观测，其中 288 个附带相机类别，3,978 个带已关联的雷达径向速度。这些数字是跨帧观测次数。推理耗时包含模型的预处理、前向和后处理。链路耗时还包含时间同步等待、业务处理和 IPC，不含 GUI 绘制时间。

    tools/demo.sh --output runs/city-verified
    python3 tests/verify_capture.py runs/city-verified/capture.drive data/truckscenes/city-mixed/manifest.tsv
    python3 tools/regression.py --capture runs/city-verified/capture.drive --output runs/city-regression
    python3 tools/run.py --scenario recovery --hz 45 --bytes 262144 --output runs/recovery-verified
    python3 tools/run.py --scenario pool --output runs/pool-verified

源文件的 CRC、SHA-256、采集时间和序号逐包校验。回归工具比较两轮六路输出的序号、采集时间和 payload CRC，生成 semantic.json 和各主题的摘要。与以前的构建比较时，通过 --baseline 指定先前的 semantic.json。命令使用较保守的 0.8 倍播放时钟和 block 策略，让每轮都处理完整序列。算法数值回归与识别精度评估分别进行。

对城市混合整段录制进行了两轮直放。每轮原始数据一致，六路业务共 3,115 条输出的序号、时间和 CRC 均一致。另分别回放了雪天城区和雨天高速前 5 秒，均完成视觉推理、目标融合、决策和四路录制。

一次以 45 Hz、256 KiB 做的故障自检发出 360 帧。快端收到 360 帧，慢端在两槽队列收到 116 帧。测试在动态订阅者持有 Chunk 时结束它，观察到 RouDi 移除对应 runtime，替换进程随后取样并释放。耗尽测试实测 16 MiB 档占用峰值 4、最终回落至 0，释放后借回的共享段和偏移与先前持有过的一块相同。

### 直接用录制载荷比较 IPC

城市混合前 6 秒的录制提供 60 帧 LiDAR。每种传输在目标 60 Hz 下用同一序列循环发送 75 帧，两轮各完成 150 次交付，载荷指纹 b2f072c9b4de00b6。以两轮尾延迟的中位数统计，单位 ms。

| 机制 | P95 | P99 |
| --- | ---: | ---: |
| Pipe | 8.023 | 13.461 |
| Unix Domain Socket | 3.715 | 5.798 |
| POSIX shm | 0.658 | 1.791 |
| iceoryx | 0.522 | 1.466 |

    python3 tools/bench.py --capture runs/city-verified/capture.drive --stream lidar \
        --hz 60 --samples 75 --consumers 2 --repeat 2
    python3 tools/continuous.py --capture runs/city-verified/capture.drive \
        --rates 120 --readers 2 --queue 2 --slow-ms 55 --seconds 2

上述 ACK 实测使用 6 秒截取录制。复现相同指纹时先在录制阶段加 --duration 6。独立的 120 Hz 持续负载各发 240 帧，正常组两端均收齐，加入 55 ms 慢端后两种共享内存实现的快端仍各收 240 帧，慢端均收到 38 帧，池峰值为 4。定时器与 CPU 调度会影响尾延迟，以及受限队列的精确丢包数。

## 平台与方法

验证机为 Ubuntu 24.04 VMware 虚拟机，4 vCPU（AMD Ryzen 5 7640HS），约 5.7 GiB 内存、2.9 GiB /dev/shm。GCC 13.3，DriveIPC 及 iceoryx Classic v2.0.8 使用 Release 构建。系统允许 /proc 资源采集，perf stat 事件探测在 perf_event_paranoid=4 下被拒绝，因此本报告没有硬件计数。时延均取同机单调时钟；常规运行的 trace 含日志成本，对照基准不写每条应用 trace。

对照模式每轮单生产者、两独立消费者、160 个 1 MiB 载荷、目标 100 Hz、消费者额外延迟 0 ms。四种模式都生成相同内容，每个消费者执行相同 CRC32 并返回 ACK。发送者每轮等所有 ACK，最多一个样本在途。Pipe/AF_UNIX 数据走各自的点对点流；mmap POSIX shm 用一个槽、原子发布序号和控制管道；iceoryx 使用一个 Chunk 和共享发布订阅。测试按固定种子轮换顺序。计时从载荷准备和 CRC 后开始、在接收端进入业务工作前结束。应用吞吐按所有消费者交付的有效字节计算。

```bash
python3 tools/bench.py --roudi "$PWD/build-deps/prefix/bin/iox-roudi" \
    --bytes 1048576 --hz 100 --samples 160 --consumers 2 --repeat 3
# 将一帧真实 LiDAR 文件固定作为四种机制的共同载荷
python3 tools/bench.py --roudi "$PWD/build-deps/prefix/bin/iox-roudi" \
    --payload "$(find data/truckscenes/city-mixed/lidar -type f | sort | head -1)" --samples 60 --hz 40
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

## 历史版本的真实链路和异常实验

- TruckScenes 城市转弯片段约 19.5 秒。录制了 196 张相机图像、196 帧 LiDAR、385 包雷达和 196 条车辆状态，973 条消息全部通过源字节、UTC、序号和 CRC 校验。SR 订阅者收到了五路业务结果。原始及业务主题合计有 2142 条样本的发布者和至少两个订阅者记录了相同 Chunk 身份，申请失败 0 次。数据来自同一台验证机的一次运行。
- 历史基准中的 Boreas 6 秒片段，录制 60 张相机、58 帧 LiDAR、24 条毫米波雷达和 58 条状态。对照文件逐条检查源字节、UTC、序号和 CRC。200 条原始消息在至少两路消费者与发布者日志中匹配同一共享段和相对偏移。
- 压力验证曾运行两个发布者，各 360 条，80 Hz、256 KiB、FIFO 2、慢消费者额外 65 ms。共发布 720，慢端收到 71、缺 649，溢出观察 206 次。缺样集合来自发布和接收序号，溢出观察可能合并多次丢弃。调度和硬件波动会改变数值。
- 单发布者 block 验证为 35 条、160 Hz、64 KiB、慢端额外 18 ms、FIFO 2。慢端收到全部 35 条，有背压，目标 Hz 与实际发样频率明显不同。该试验的参数和多发布者 drop 不同，建议用相同参数复测两种 QoS 再做数量对比。
- 每次以 12 MiB 借用 16 MiB 档，四条贷款同时保留，第五次申请失败；释放后申请成功并重新使用之前出现的相对偏移。上游池空闲低水位是长期统计。
- 动态订阅后对测试消费者发送 SIGKILL，RouDi 日志记录心跳超时并移除该 runtime；新 PID 的订阅端随后又收到真实 IPC 消息。
- RSS 跨进程包含重复页，报告只列进程实际 RSS/PSS。全系统共享内存、进程 RSS、应用 pool 的 chunk 使用量属于不同指标。

同一实际 LiDAR 文件为 4,767,960 字节。40 Hz、两个消费者的两轮试验，iceoryx P95 为 1.096–1.130 ms，POSIX shm 为 1.028–1.364 ms，UDS 为 7.197–7.307 ms，Pipe 为 19.644–23.072 ms。 [真实载荷原始结果](benchmark-real-lidar.csv)

虚拟机整体暂停时，应用心跳可能超过上游默认监测阈值。一次桌面验证的 RouDi 日志显示多个进程同时超过约 5.4 秒没有回应，随后录制被判为失败。监督器把这种情况标为失败并保留日志；可以重新启动一轮。实验没有修改上游心跳或隐去异常。

## 持续负载

```bash
python3 tools/continuous.py --manifest data/truckscenes/city-mixed/manifest.tsv \
    --rates native,60,180 --readers 1,2,4 --queue 4 --slow-ms 45 --seconds 5
```

两个后端读入相同的最多 64 帧真实 LiDAR，按原时间间隔循环或采用配置的固定频率。发布进程按独立的单调时钟继续发样。订阅 FIFO 满时丢弃队列里最旧的样本，已经取到的载荷保留到处理结束。每个消费者校验 CRC。最慢端的延迟施加在取到样本后，因此增加的是 Chunk 持有时间，延迟指标仍从发布计到实际取样。保留 `result.json`、每个订阅者的 `readers.csv` 和 RouDi 的 `pools.tsv`。

`schedule_misses` 是发送端错过的时间槽，`loan_failures` 是申请失败次数，`subscriber_drops` 是已发布但该订阅者未收到的帧数。P99 只统计已收到的样本，结合掉帧及每端吞吐观察。iceoryx 的池峰值由 RouDi 的最低空闲块数计算，原生共享内存的峰值在引用计数变化时记录。这里的原生共享内存实现是单生产者、固定消费者的基准，统一比较相同队列容量和块数。

在本机完成了原速率、60 Hz、180 Hz 与 1、2、4 个订阅者的 36 组测试，并用城市混合交通的三路 LiDAR 合成帧复测了 8 组。四个订阅者在 180 Hz、队列容量 4 的正常组全部收到 1,260 帧。以每组最差的订阅者 P99 计，原生 shm 为 1.88 ms，iceoryx 为 2.35 ms。60 Hz、一个订阅者每帧额外耗时 45 ms 时，两种传输的三个正常订阅者均收到 420 帧，慢端各丢 263 帧，池峰值均为 6 块。180 Hz 是对实录载荷施加的压力目标频率，实车场景原生时间戳用于常规回放。

## 同一场景的四协议对照与小池验证

```bash
python3 tools/bench.py --manifest data/truckscenes/city-mixed/manifest.tsv --stream lidar \
    --roudi "$PWD/build-deps/prefix/bin/iox-roudi" --hz 60 --samples 96 --consumers 2 --repeat 3 --cpu-cores 2
python3 tools/continuous.py --manifest data/truckscenes/city-mixed/manifest.tsv \
    --rates native,120 --readers 4 --seconds 4 --queue 4 --chunks 8 --slow-ms 45 --cpu-cores 2
```

四种传输每轮均使用相同的 64 个实录 LiDAR 帧循环发出 96 个样本，逐包校验 UTC 和 CRC。每种方法的 3 次运行均交付 192 次。三轮 P95 中位数为 iceoryx 0.554 ms、原生 shm 0.602 ms、UDS 3.628 ms、Pipe 6.207 ms。每轮的交付字节数和序列指纹可以在实验目录的 `comparison.csv` 核对。

两核绑定、8 块数据池的 120 Hz 持续试验中，四个正常订阅者都收到 480 帧。加入一个额外耗时 45 ms 的订阅者后，两种传输的三个正常端仍各收到 480 帧，慢端各收到 91 帧，峰值占用 6 块。记录来自 Linux 虚拟机里的实录回放，CPU 亲和性、消息速率和分配块数见运行参数。
