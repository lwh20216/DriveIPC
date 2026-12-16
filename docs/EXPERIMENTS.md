# 传输、处理与资源验证

[首页](../README.md) · [架构与生命周期](ARCHITECTURE.md) · [下载两条路线](DATASETS.md)

以下为 2026-12-16 在一台 Ubuntu 24.04 x86-64 虚拟机上取得的结果。系统报告 AMD Ryzen 5 7640HS、4 个可用逻辑 CPU，内核 7.0.0-44-generic。使用 GCC 13.3、Release、上游 iceoryx Classic 2.0.8。四种传输与持续负载实验都在下载、回放和编译结束后分别运行。CPU 调度、磁盘缓存及宿主机负载会影响结果。

## 1. 先验证消息交付

```bash
ctest --test-dir build --output-on-failure
build/drive-console --trace docs/lidar-196.tsv --stream lidar --seq 196
```

![路线 A 的一帧 LiDAR 在三个读者中的生命周期](screenshots/chunk-timeline.png)

[事件原表](lidar-196.tsv)摘自路线 A，按单调时钟排序，保留了同序号的点云、融合和规则输出。第 196 个 LiDAR 样本的载荷长 799,512 B，段号 2，用户区偏移 `0x5c2468`，CRC32 为 `0x0f610b7f`。本帧发布调用 34.558 µs 后返回。点云、监控、录像进程分别在 57.299、58.622、79.025 µs 时取得相同数据，各自释放引用。派生主题有独立的借块和交付记录。

应用层无法仅凭最后一行 `release` 确定内存池回收时刻。池耗尽和故障测试进一步观测块地址复用。测试还会改写一份接收日志的 CRC，确认审计器能把该样本从共享验证计数中剔除。实现见 [C++ 生命周期](../src/core.cpp)、[收发事件](../src/node.cpp)和[完整日志统计](../tools/run.py)。

## 2. 两条路线的完整流水线

```bash
A=data/boreas/boreas-2024-12-04-14-44/manifest.tsv
B=data/boreas/boreas-2025-02-22-11-24/manifest.tsv
for route in A B; do
  file=$A
  if [ "$route" = B ]; then file=$B; fi
  out="runs/full-$route"
  python3 tools/run.py --manifest "$file" --output "$out" --speed 1 --queue 16 --qos block
  python3 tests/verify_capture.py "$out/capture.drive" "$file" --pipeline
done
```

默认相机推理开启，两个推理线程，置信度门限 0.35。车辆状态的非录像订阅队列至少为 32，录像状态队列为 64。`--pipeline` 核对输入内容、10 个主题的发布数、24 条订阅关系、取样配对以及快照中的时间匹配和数值。以下为[两条路线的实际统计](results/replay.json)。

| 指标 | 路线 A | 路线 B |
| --- | ---: | ---: |
| 回放时长 | 169.31 s | 368.01 s |
| 逐条比对的原始输入录像 | 37,862 | 82,295 |
| 全部主题发布 / 多读者验证成功 | 78,978 / 78,978 | 171,664 / 171,664 |
| 取样 / 归还 | 195,818 / 195,818 | 425,623 / 425,623 |
| 缺失交付 / 身份不一致 / 借块失败 | 0 / 0 / 0 | 0 / 0 / 0 |
| 融合帧 / 有效位姿 / 同步超时 | 1,627 / 1,627 / 0 | 3,537 / 3,537 / 0 |
| 时间窗内有相机 / 有雷达的融合帧 | 1,624 / 710 | 3,537 / 1,556 |
| 检查快照数 / 含配准雷达位姿 | 1,606 / 718 | 3,470 / 1,633 |
| LiDAR 读文件 P95 | 10.040 ms | 14.174 ms |
| LiDAR 发布至点云进程取样 P95 | 0.787 ms | 0.777 ms |
| 点云处理回调 P95 | 1.726 ms | 1.940 ms |
| 相机推理 P95 | 23.203 ms | 24.669 ms |
| LiDAR 发布至离线规则发布 P95 | 255.433 ms | 253.209 ms |
| 观测进程合计 CPU P50 / P95 | 60.2% / 73.9% | 64.2% / 86.0% |
| 采样 PSS 合计最大值 | 497.4 MiB | 564.0 MiB |

- 文件读取在 `read_ns` 计时。`take` 计时点紧随成功取样，早于接收端 CRC 扫描。`release.value` 是处理回调耗时，可能包含下游发布及背压。取样到归还的完整持有时间用两条事件的 `ns` 相减。各列分位数不可直接相加。
- 业务链等待多路时间对齐，4 Hz 雷达相邻帧间隔约 250 ms。约 255 ms 的端到端 P95 包含等待和计算。Qt 独立绘制，上表不含 Qt。悬停工作台时间栏可查看上次 BEV 绘制耗时，范围限于绘制回调。
- `resources.tsv` 记录运行期间由 inspect 观察到的 C++ 进程和 RouDi，约每 350 ms 更新。跳过无法计算 CPU 或 PSS 的样本，使用各次采样的合计。包含启动阶段，进程数可变。未包含 Python 监督器。
- 低频雷达可缺席一帧或被相邻两帧选中，快照也可能重复采到同一融合帧。配准率、检测框数量均不能代表感知精度。

### 对齐等待优化

旧逻辑等待相机、雷达时间都越过点云时刻加各自容差，位姿还要额外等待 45 ms。输入按采集时间有序，到达参考时刻后，再晚的样本不可能更近。现在收到第一份不早于参考时刻的样本即可比较前后候选，位姿等待至实际选中时间的最大值。匹配范围仍为相机 ±70 ms、雷达 ±55 ms。代码见 [Fusion::Impl::accept](../src/fusion.cpp)。

用路线 A 的前 30 秒、原速和相同队列分别测试，顺序为旧、新、新、旧。当时正在下载 B，第二次旧逻辑有 12 帧超时。保留四轮记录，避免将系统负载差异归入算法收益。[逐轮计数与融合结果摘要](results/alignment.csv)

| 次序 | 规则输出 P95 | 超时 | 出现在快照中的不同雷达配准帧 |
| --- | ---: | ---: | ---: |
| 旧 1 | 316.33 ms | 0 | 11 |
| 新 1 | 254.41 ms | 0 | 68 |
| 新 2 | 256.24 ms | 0 | 67 |
| 旧 2 | 517.66 ms | 12 | 21 |

前三轮各有 288 帧，按序号排列的融合载荷 CRC 列表摘要相同。旧 2 的结果发生变化。时间窗内有雷达的融合帧均为 125，变化主要来自发布节奏以及观察进程能采到哪些帧。

## 3. 同一负载下的四种 IPC

```bash
A=data/boreas/boreas-2024-12-04-14-44/manifest.tsv
python3 tools/bench.py --bytes 65536 --consumers 1 --hz 100 \
  --seconds 3 --warmup 10 --repeat 3 --cpu-cores 4 --output runs/small
python3 tools/bench.py --manifest "$A" --stream lidar --consumers 2 --hz 50 \
  --seconds 3 --warmup 10 --repeat 3 --cpu-cores 4 --output runs/lidar
python3 tools/bench.py --bytes 1048576 --consumers 4 --hz 100 \
  --seconds 3 --warmup 10 --repeat 3 --cpu-cores 4 --output runs/large
```

[驱动程序](../tools/bench.py)每轮用固定随机种子打乱机制顺序。[C++ 对照](../src/bench.cpp)统一一个发布进程，所有接收者都是独立进程。每条消息等待全部接收者确认后再发下一条。每个条件预热 10 条，随后从相同输入序列起点计时 3 秒。超时时保留实际延长的窗口和迟到次数。

| 名称 | 载荷交付方式 |
| --- | --- |
| pipe | 每读者一条 Linux 匿名管道，循环读写消息头和全部载荷 |
| uds | 每读者一对 AF_UNIX / SOCK_STREAM 套接字，按完整消息读写，无 TCP 网络 |
| shm | `shm_open` 与 `MAP_SHARED` 的单槽，release/acquire 发布序号，管道通知，全部 ACK 后复用 |
| iceoryx | UntypedPublisher 借块写入，UntypedSubscriber 用 WaitSet 等待，队列深度 1，取样结束即归还 |

- 固定载荷按序号填充。真实样本在计时前载入该流开头最多 64 帧、上限 96 MiB，循环使用。本次 LiDAR 取 64 帧，统一按 50 Hz 重放。各方法校验消息头、每次接收的 CRC、交付数、总字节和序列指纹。
- `prepare_p95_ns` 覆盖借块或准备缓冲、填充和源 CRC。单向延迟从发送前打点至接收者拿到完整载荷，包含排队、调度、通知及按顺序向多读者写出的等待，排除读文件、准备、接收端 CRC、回执、算法与绘制。`cycle_p95_ns` 从同一起点至最后一个 ACK，包含接收 CRC 和可配置的延迟。
- `mib_s` 用成功交付的业务字节总数除以实际窗口。一个消息交付给四人计四份，`producer_mib_s` 只计一份。窗口包含最后一个发送周期及超出目标的等待，排除预热、资源采样、退出。此实验测给定速率下的表现，无法推断饱和带宽。
- CPU 使用收发进程 CPU 时钟增量之和除以实际时间，一个逻辑核为 100%。内存在所有读者保持映射时读取 `/proc/<pid>/smaps_rollup` 的 PSS 总和，包含输入缓存，取结束时的样本。RouDi 在组内常驻，单列 iceoryx 的服务开销，本次约 0.11–0.12% CPU 和 374–375 MiB PSS，主要与预分配池有关。

下表每列取三轮对应指标的中位数。单轮 P50/P95/P99 使用全部读者的交付事件按最近秩计算。[36 轮完整数据](results/comparison.csv)

| 负载 × 读者 | 机制 | P50 µs | P95 µs | P99 µs | 交付 MiB/s | CPU % | PSS MiB |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 64 KiB × 1 | pipe | 210.4 | 2179.4 | 2665.6 | 6.25 | 5.73 | 0.90 |
| 64 KiB × 1 | uds | 112.3 | 705.6 | 1209.4 | 6.25 | 3.13 | 0.88 |
| 64 KiB × 1 | shm | 72.6 | 119.8 | 184.6 | 6.25 | 1.84 | 0.76 |
| 64 KiB × 1 | iceoryx | 77.4 | 119.3 | 208.0 | 6.25 | 2.08 | 3.08 |
| LiDAR × 2 | pipe | 1978.7 | 3417.5 | 3922.9 | 91.81 | 12.59 | 72.03 |
| LiDAR × 2 | uds | 691.3 | 1461.9 | 1942.9 | 91.81 | 9.47 | 72.00 |
| LiDAR × 2 | shm | 96.5 | 151.6 | 338.1 | 91.81 | 5.13 | 68.88 |
| LiDAR × 2 | iceoryx | 99.7 | 353.7 | 400.2 | 91.81 | 5.22 | 75.87 |
| 1 MiB × 4 | pipe | 3786.3 | 6442.3 | 8342.7 | 399.96 | 48.49 | 6.09 |
| 1 MiB × 4 | uds | 1091.6 | 1963.1 | 2324.7 | 399.95 | 30.38 | 6.05 |
| 1 MiB × 4 | shm | 95.3 | 344.9 | 431.6 | 399.93 | 14.96 | 2.01 |
| 1 MiB × 4 | iceoryx | 87.4 | 354.9 | 428.1 | 399.96 | 15.50 | 6.90 |

**如何读结果**　对真实 LiDAR 双读者负载，单槽 SHM 的 P95 最低，iceoryx 接近它的中位延迟，但尾部耗时更高。单槽方案依赖全员回执和固定拓扑。iceoryx 提供队列、发现、多读者生命周期和故障处理，也有守护进程常驻开销。1 MiB 四读者下，两种共享内存的 CPU 用量均小于本次逐连接写出的方式。小载荷下两种共享内存的 P95 很接近，微小差值不支持稳定排名。流式 Socket 适合希望使用文件描述符和事件循环、无需集中式内存池的场景。

## 4. 持续负载、慢端和清理

```bash
python3 tools/continuous.py --manifest "$A" --rates native,60 --readers 2 --slow-ms 45 \
  --seconds 3 --queue 4 --chunks 24 --repeat 2 --cpu-cores 4 --output runs/continuous
for qos in drop block; do
  python3 tools/run.py --scenario stress --bytes 262144 --hz 80 --samples 200 \
    --delay-ms 30 --queue 4 --qos "$qos" --output "runs/stress-$qos"
done
python3 tools/run.py --scenario pool --output runs/pool
python3 tools/run.py --scenario recovery --hz 45 --bytes 262144 --output runs/recovery
```

[持续负载](../src/continuous.cpp)取消逐帧全员确认。POSIX SHM 使用进程共享互斥量、条件变量、块引用及每读者队列。iceoryx 使用有界队列，两者都淘汰旧消息。统计区分发送时隙错过、借块失败和订阅端未收到。窗口截止于发送结束和最后一个读者完成处理中的较晚者，排除退出等待。

- [两轮持续实验](results/continuous.csv)中，60 Hz 时两种机制每轮都发出 180 条。无人工延迟时两端均收齐。末端延迟 45 ms 后快端收到 180 条，慢端 70 条，池峰值均为 6/24。这里观察到两种实现都能隔离慢端。
- [独立压力与故障记录](results/faults.json)中，80 Hz 的 256 KiB 载荷下，drop 模式快端收到 200/200，慢端收到 86/200，`publish` 调用 P95 为 36.35 µs。block 模式两端都收到 200/200，发布调用 P95 为 32.00 ms。溢出标志是采样观测次数，丢失量按发布和接收序号集合之差计算。
- 申请四个 12 MiB 载荷占满对应池，第五次申请失败。归还后重新借到已观察过的偏移，最终池占用为 0。
- 动态订阅者取到序号 4 时被 SIGKILL，日志保留一次没有配对的 `take`。RouDi 移除该运行时，后续序号 76 在同一段 2、偏移 12330208 处重新借块。替代订阅者成功取样、归还和退出。固定快端 360 条全收，慢端收到 116 条。其他运行的 PID、偏移、重新使用序号和丢失数量会不同。

## 5. 录制回归

```bash
python3 tools/regression.py --capture runs/full-A/capture.drive --output runs/regression-a
```

同一录像复跑两次，核对原始载荷和六个业务主题的序号、时间戳、长度及 CRC 摘要。存在超时或丢失时不判为一致。`--baseline` 可传入先前生成的 `semantic.json`。上游原版和补丁版均在同一段 5 秒真实录像上通过[双轮回归和跨构建基线检查](results/regression.json)。全程 A/B 的证据来自各自全量回放和逐包核验。Classic 可选补丁另有[进程内微基准](../patches/README.md)，不能用于估算跨进程耗时。
