# Boreas 数据与部署

[返回首页](../README.md) · [处理流程](ARCHITECTURE.md) · [复现检查](EXPERIMENTS.md)

## 输入与容量

仅提供两条真实路线。数据由 UTIAS ASRL 的 [Boreas 公共存储桶](https://registry.opendata.aws/boreas/)提供，遵循 [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)。[原始格式](https://github.com/utiasASRL/pyboreas/blob/master/DATA_REFERENCE.md)和[雷达读取实现](https://github.com/utiasASRL/pyboreas/blob/master/pyboreas/utils/radar.py)可用于核对文件布局。

| 路线 | 公开序列 | 时间跨度 | 相机 | LiDAR | Navtech | 车辆状态 |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| A 城市道路 | `boreas-2024-12-04-14-44` | 169.31 s | 1,694 | 1,627 | 678 | 33,863 |
| B 雪地道路 | `boreas-2025-02-22-11-24` | 368.01 s | 3,681 | 3,537 | 1,474 | 73,603 |

「完整」指完整时间段内上述四路输入。相机、点云和雷达使用各自的原生采集时间，状态覆盖首末传感器时间并留出 6 ms 的插值边界。项目不下载其他设备、标注、地图或整个公开存储桶。

## 部署与下载

按[构建说明](../README.md#快速上手)准备依赖。主程序、内省进程和 RouDi 应来自同一份 Classic 安装。容器要设置足够的共享内存，例如 `--shm-size=1g`。查看 `df -h /dev/shm .`，磁盘还要为录像、快照和事件日志留出空间。

```bash
python3 tools/boreas.py --route A
python3 tools/boreas.py --route B
python3 tools/boreas.py --verify --route A
python3 tools/boreas.py --verify --route B
```

每条路线只需下载一次。网络传输量约为 13 和 31.5 GiB，转换后占用约为 2.9 和 6.4 GiB。完整录像会再占用接近一份本地输入的空间。中断后重跑同一命令会复用已落盘的传感器文件。`--workers 4` 可降低并发。避免同时向同一目录导入。`--verify` 离线核对来源、时间顺序、计数、路径、文件长度与状态偏移，内容一致性还要用录制验证。

### 从原始对象到发布载荷

[导入器](../tools/boreas.py)列出指定序列的相机、LiDAR 和雷达对象，校验下载长度，逐个转换并原子写入 `data/boreas/<序列>/`。带单位的采集时间写入 `manifest.tsv`，前两列为微秒和主题，随后是相对路径及可选的偏移、字节数。`source.json` 保存覆盖范围和计数，`calibration.txt` 保存相机内参、相机及雷达到车体的外参。

| 输入 | 工作台实际发布的数据 |
| --- | --- |
| 相机 PNG | 由 2448 × 2048 缩到 1224 × 1024 的 JPEG，质量 87，焦距和主点同步缩放 |
| LiDAR 二进制 | 每点 6 个小端 float32，旋转到前左上坐标系。以激光雷达安装点为水平原点，Z 加 1.8 m 作为高度近似。取前向 [−15, 90) m、左右各 45 m、Z 在 (−4, 8) m 内的点，每三点保留一点 |
| Navtech PNG | 保留 400 行、6859 列原图和每行 11 字节元数据。编码器、量程和外参由 C++ 处理 |
| Applanix 后处理 CSV | 用标定外参和姿态得到相对起点的位置、速度模长和航向角。`states.bin` 每行 5 个小端 float64，单位 m、m/s、rad。约 200 Hz，按清单偏移读取 |

`official/` 保留下载的标定和状态源文件。导入过程不保留完整分辨率的相机、点云副本，已有原始文件可独立保存。运行时 C++ 从清单读入借到的 Chunk，Python 负责调度与统计。

## 启动与复核

```bash
A=data/boreas/boreas-2024-12-04-14-44/manifest.tsv
B=data/boreas/boreas-2025-02-22-11-24/manifest.tsv
build/driveipc source-info --manifest "$A"
python3 tools/run.py --manifest "$B" --speed 1 --qos block --queue 16 --output runs/route-b
python3 tests/verify_capture.py runs/route-b/capture.drive "$B" --pipeline
python3 tools/run.py --capture runs/route-b/capture.drive --duration 10 --no-record
```

- `--start 20 --duration 10` 从输入第 20 秒开始取 10 秒。`--speed` 支持 0.1 至 4 倍。`--loops 2` 使用递增序号与平移后的传感器时间，轮间留 750 ms。
- `--qos block` 让慢订阅者向发布者施加背压。`--qos drop` 在队列满时淘汰旧消息。`--queue` 配置订阅容量，录像的状态流另有 `--record-state-queue`。
- 最小构建可用 `DRIVE_QT=OFF DRIVE_VISION=OFF tools/build.sh`，回放传 `--model off`。已有 Classic 安装可设 `ICEORYX_PREFIX`。指定 `ICEORYX_SOURCE` 可编译本地 Classic 源码，参见[补丁说明](../patches/README.md)。
- `runs/<运行标识>/result.json` 给出状态和统计。核对 `status`、`delivery_gaps`、`published` 和 `chunk_audit`。缺失数据或处理阶段不齐时会标为 `degraded`。录制验证逐包比较时间戳、字节、序号和标定，只覆盖转换后的输入与录像。
