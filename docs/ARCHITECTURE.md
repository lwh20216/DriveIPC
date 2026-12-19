# 进程、数据和共享内存

[首页](../README.md) · [输入格式](DATASETS.md) · [工作台](CONSOLE.md) · [验证结果](EXPERIMENTS.md)

## 数据流

```mermaid
flowchart TD
    files["Boreas A / B 或 capture.drive"] --> publishers["四个独立发布进程"]
    publishers -->|camera| vision["vision 相机处理"]
    publishers -->|lidar| cloud["cloud 点云处理"]
    publishers -->|radar| radar["radar 强度处理"]
    publishers -->|state| vehicle["vehicle 车辆状态"]
    publishers -->|四路输入| monitor["monitor 传输观测"]
    publishers -->|四路输入| record["record 可选录制"]
    vision -->|vision| fusion["fusion 时间对齐与跟踪"]
    cloud -->|cloud| fusion
    radar -->|radar_summary| fusion
    vehicle -->|pose| fusion
    fusion -->|tracks| planning["planning 离线规则"]
    planning -->|decision| monitor
    vision & cloud & radar & vehicle & fusion & planning --> scene["scene 快照订阅者"]
    scene -->|JSON 和时间索引| qt["Qt 工作台"]
    inspect["inspect 内省和 Linux 采样"] -->|TSV| qt
    files -.输入预览.-> qt
```

图中带业务主题的进程间连线都通过 iceoryx Classic。RouDi 完成注册、服务发现、共享内存池管理和失联进程清理。用户载荷位于各进程映射的共享段。`tools/run.py` 管理子进程、就绪条件、播放时钟、结束排空和结果汇总。启用录像时共有 10 个业务主题、10 个发布端口、24 个订阅端口。还可独立打开结果目录，无需启动 RouDi。

| 进程 | 读入 → 发布 | 计算及约束 |
| --- | --- | --- |
| `pub-camera`、`pub-lidar`、`pub-radar`、`pub-state` | 文件或录制 → 各自的输入主题 | 共用回放时钟，保留各路原始采样节奏。每个样本单独借块 |
| `vision` | `camera` → `vision` | JPEG/PNG 解码，生成等比缩小的 RGB JPEG 预览。可选 NanoDet CPU 推理，输出 2D 检测框与类别 |
| `cloud` | `lidar` → `cloud` | 检查六列点格式、有限值和范围，排除车体附近点。局部高度直方图估计地面，0.5 m 网格聚类。另附有效点统计及最多 4,096 个真实 XYZI 点 |
| `radar` | `radar` → `radar_summary` | 从 Navtech 原始强度图读取方位编码和能量，按外参投影。每行最多保留 6 个局部峰。无外参则只报告尺寸 |
| `vehicle` | `state` → `pose` | 检查位姿和时间递增，计算水平累计路程及绕回处理后的航向角速度。采样间隔超过 100 ms 重置累计段 |
| `fusion` | 上述四项结果 → `tracks` | 以 LiDAR 采集时刻为参考，匹配相机、雷达，插值自车位姿，做类别关联、强度关联和短时跟踪 |
| `planning` | `tracks` → `decision` | 只对已确认的前向目标执行离线距离和接近时间规则。0 表示位姿缺失，1 表示未触发，2 表示模拟提示 |
| `scene` | 六路业务结果 → 本地快照 | 按融合选择的时间戳查找有界历史，保存彩色预览、点、轨迹、对齐状态和规则结果 |
| `monitor`、`record` | 四路输入，monitor 另读 decision | 分别提供独立取样证据和可重放文件。录像写入成功后才把临时文件改名 |
| `inspect` | Classic 内省和 Linux `/proc` | 单独采集端口、内存池、进程 CPU、RSS、PSS 及共享段映射。未提供的队列字段不可作为零积压证据 |

处理入口见 [node.cpp](../src/node.cpp)，业务代码见 [vision.cpp](../src/vision.cpp)、[processing.cpp](../src/processing.cpp)、[fusion.cpp](../src/fusion.cpp)、[scene.cpp](../src/scene.cpp)。`scene` 接收现成结果，Qt 读取它的快照。两者都不驱动车辆。

## 时间、坐标和缺失值

- 采集时间为 UTC 微秒，决定跨传感器匹配。IPC 时延使用同机单调时钟纳秒。两种时钟不相减。
- 相机、雷达最近样本的时间窗分别为 ±70、±55 ms。雷达频率约 4 Hz，许多点云帧自然没有足够近的雷达。相邻点云也可能选中同一份雷达观测。
- 两侧状态样本各距目标不超过 45 ms 才做插值，缺一侧时可退回 18 ms 内的最近位姿。航向沿最短角差插值。等待期间若后续点云采集时间已前进 600 ms，则输出可用结果并标记 `SYNC_DEADLINE`。各输入流结束时排空剩余帧。
- 前为 X 正向，左为 Y 正向，上为 Z 正向。先用传感器外参换到各自时刻的车体坐标，再借助两时刻位姿补偿车体平移与旋转。没有逐束去畸变、运动目标补偿或高精度地图，快速运动和转弯时存在误差。
- 相机类别只来自二维检测关联，目标速度是位置差分估计。雷达距离采用 `(列号 − 11 + 0.5) × 0.04381 − 0.31` 米，分析约 2.5 至 66 m。两条路线的 `calib/misc_calibrations.yaml` 均给出 −0.31 m 偏移。保留上扫和下扫的强度峰，未解算多普勒速度。参考 [官方解析器](https://github.com/utiasASRL/pyboreas/blob/master/pyboreas/utils/radar.py)和[标定定义](https://github.com/utiasASRL/pyboreas/blob/master/pyboreas/data/calib.py)。

## 快照与兼容性

`capture.drive` 记录四路输入，沿用原格式。新进程的 `vision` 和 `tracks` 使用 VIS2、TRK3 派生格式，构建时一起更新。离线文件的兼容逻辑独立于进程间的二进制布局。

- `scene.json` 与 `scene-history.jsonl` 的 schema 4 共用同一行字节。`vision.thumbnail` 的 `w`、`h` 是实际预览尺寸，`jpeg_b64` 是 Base64 编码的 JPEG。原图解码一次供推理和预览复用。预览最长边 600 像素，编码超过 120 KiB 时等比缩小重试。检测框沿用原图坐标。
- `cloud` 和 `radar_summary` 的 `points_f32le` 经 Base64 解码后必须恰好为 `16 × point_count` 字节。每组依次为小端 float32 的 X、Y、Z、反射强度，雷达强度归一化。省去逐点十进制格式化，不损失原 float32 精度。Python 读取示例见 [scene_points](../tests/verify_capture.py)。
- `tracks.camera_fov` 依次为相机原点 X、Y 和左右边界方位角，单位为米和弧度。由图像宽度、焦距、主点、外参及两时刻位姿换算到点云帧。绘制的 60 m 扇区用于指示角度，不能解读为相机探测距离。`objects[].detection_index` 是匹配的 `vision.detections` 零基索引，只有采集时间匹配才叠加距离。
- Qt 继续读旧版 `gray_hex` 和 `points` 数组。缺少精确关联、标定或时间戳时，保留可核验的单传感器结果。Qt 通过已打开的文件描述符检查设备、inode、纳秒修改时间和大小。静态快照不重复解析，历史回看由索引定位，原始 trace 按追加内容读取。

## 一条消息的所有权

1. [Loan](../src/core.cpp) 向 UntypedPublisher 申请应用头和载荷空间。发布者直接把文件区域读入借到的地址，计算 CRC32，保存位置元数据并调用 `publish`。成功交付后对象清空本地指针，未发布就退出时由析构函数归还。
2. 订阅进程为每个输入建立 UntypedSubscriber，通过 WaitSet 的 `HAS_DATA` 状态唤醒后执行 `take`。只读句柄 [Received](../src/core.cpp) 校验应用头和长度。处理完毕或异常退栈时析构并调用 `release`。
3. 业务结果有独立的格式和生命周期。处理进程为下一级借新 Chunk。原样本归还后，事件日志只使用先前保存的元数据。
4. `release` 只减少一个读者持有的引用。队列、其他读者或发布者仍可能持有同一 Chunk。最后一个引用消失后，池块可重新分配，应用不得继续访问旧地址。

[池配置](../config/roudi.toml)在一个载荷段里设置 4 KiB、128 KiB、2 MiB、8 MiB、16 MiB 五个池。Classic 的默认段名与运行环境中的用户组有关。同一段可供多主题、多进程使用，虚拟映射基址可以不同。`segment` 加 `offset` 指向 Chunk 的用户区起点，即应用头。`bytes` 为其后的业务载荷长度。偏移可复用，必须结合运行、主题和序号判断。

`WAIT_FOR_CONSUMER` 约束队列满时的发布行为。多个主题仍可能在进入 `publish()` 前耗尽同一个大小档的池。阻塞式数据集回放的原始发布进程遇到 `RUNNING_OUT_OF_CHUNKS` 时每隔最多 5 ms 重试，等待预算为 500 ms。`loan_wait_ns` 的 `value` 记录等待纳秒，`result.json` 的 `loan_waits` 统计发生过等待的样本，最终未借到才记 `loan_failed`。丢弃模式、派生主题及耗尽实验仍直接返回。重试期间 Classic 可能打印临时耗尽日志。

## 证据和观测开销

[逐帧审计](../tools/run.py)检查同一发布 PID 的 `loan → publish → publish_done`，核对订阅端读取的段号、偏移、长度、采集时间、序号和独立计算的 CRC32，配对同 PID 的 `take → release`。两个或更多不同读者完成匹配才计入 `same_chunk_fanout_samples`。CRC 相同只证明内容一致，共享位置和指针使用路径提供零拷贝的另一部分证据。

`publish_done` 表示一次调用返回，可以晚于其他进程的 `take`。循环回放时该行保留原始采集时间供预览，其余消息事件用本轮平移后的时间。`release` 的 CRC 是取样时保存的值。控制用结束标记和耗尽实验中专门保留的未发布块不计入业务交付。

CRC 会扫描内存，追踪日志会产生 I/O。解码、算法缓存、派生结果打包、快照、图像显示和磁盘录制均可能复制。传输对照预加载输入并独立计时，不能用界面刷新或一条融合链的总耗时替代单向 IPC 耗时。
