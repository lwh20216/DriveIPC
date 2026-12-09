# 从零部署与 Qt 使用

## 第一次运行

先按 README 安装依赖，再执行 `DRIVE_QT=ON tools/build.sh`。构建脚本会准备固定版本的 iceoryx，也可以通过 `ICEORYX_PREFIX` 复用安装。用 `tools/demo.sh --qt` 打开工作台并点击「运行场景」。默认实车片段约 20 秒，工作台按性能页配置的轮次播放，默认一次。结束后，发布端时间轴可以定位输入帧，订阅端时间轴可以定位实际收到的结果快照。

业务消费者用 iceoryx 的 `WaitSet` 在消息到达时唤醒。SR 页面运行期间约每 120 ms 读取最新快照。业务进程按消息事件唤醒，录制按数据源的完整序列进行。

命令行可以跑同一条链路。运行 `tools/demo.sh --output runs/first-scene` 后，用 `python3 tests/verify_capture.py runs/first-scene/capture.drive data/truckscenes/city-mixed/manifest.tsv` 逐条核验原始数据、UTC、序号及 CRC。多轮录制时把相同的 `--loops` 值传给校验脚本。运行目录还包含每个进程的日志、原始内省 TSV、`scene-history.jsonl` 和统计结果。可用 `DRIVE_SCENE=city-snow tools/demo.sh --qt` 启动雪天城区。

RouDi 无法启动时检查是否已经在跑其他冰羚工程、共享内存是否足够、roudi.log 是否加载正确配置。个别进程未 READY 就先看对应日志。依赖 qt-cmake 的用户也可在 Qt Creator 打开 CMakeLists.txt，选 Desktop GCC，并设置 DRIVE_QT=ON、依赖路径和 DRIVE_ROUDI_EXECUTABLE，选择 drive-console 运行。

## 各界面与后端

| 页面或按钮 | 使用方法 |
| --- | --- |
| 数据场景 | 选择三个 TruckScenes 场景或其他兼容的 `manifest.tsv`。首次选择预设会启动官方下载。 |
| 运行场景 / 停止 | 启动监督器、RouDi、四个发布者、业务和内省进程。停止时监督器回收本轮所有子进程。 |
| 发布端 | 实车相机、LiDAR 俯视、俯视雷达点和车辆轨迹。青色表示相对接近，橙色表示相对远离。实时帧由发布日志定位；停止后可拖动时间轴按采集时间对齐预览。 |
| 订阅端 · SR | 独立 `scene` 进程订阅实际业务输出。3D SR 可拖动旋转、滚轮缩放，双击复位，模式菜单切换纯感知、官方标注参考和叠加。二维俯视与原始 JSON 也可查看。旧的本地 TruckScenes 场景可用 `python3 tools/truckscenes.py data/truckscenes/city-mixed --refresh-annotations` 更新标注尺寸，无需重下传感器数据。 |
| 队列压力 | 调生产者数、字节、Hz、条数、FIFO、消费者延迟及 drop/block，尝试 2 发布者、80 Hz、360 条、256 KiB、FIFO 2、65 ms |
| 内存池耗尽 | 重复借用 12 MiB 并持有，等待池用量可见，释放后验证再借 |
| 动态订阅与异常测试 | 在性能页的下拉菜单，适用于真实链路或队列压力运行。异常退出令本轮动态消费者收到 SIGKILL。 |
| IPC 监控 / 通信拓扑 | 通过 RouDi 端口按主题整理发布者和订阅者。取样证据、发布速率来自应用记录，原始数据页包括端口、队列、服务发现和吞吐 TSV。 |
| IPC 监控 / 共享内存与 Chunk | 看各池用量、最低空闲数、相同 Chunk 的收发和本地释放，以及各进程的共享段映射。原始数据页列出池历史、`/proc` 映射和 Chunk 事件。 |
| IPC 监控 / 系统资源 | 看 PID、线程、状态、CPU、RSS、PSS 和系统内存，也可直接查看 `/proc` 采集的 TSV。 |
| 持续负载 | 用场景里的实录 LiDAR 测原采集节奏及设定 Hz，比较 1、2、4 个消费者，慢端延迟在性能页配置。每个订阅者的统计在运行目录的 readers.csv。 |
| IPC 对照 | 选择当前场景的 LiDAR、相机、雷达或底盘负载，同参运行 Pipe、UDS、POSIX shm 和 iceoryx，可限制 CPU 核数。CSV 和 JSON 保存每轮的序列指纹、P99 和吞吐。 |
| 历史与日志 | 读取 Redis 后双击某次运行可加载参数及本地快照，可切换监督器输出、进程日志和 Redis 服务日志。用「打开本次运行目录」查看完整日志和录制。 |

## 源码阅读与练习

1. core.hpp 看取样类型与 manifest 接口，再看 core.cpp 的 Loan / Received，画出每条异常路径的资源归属。
2. node.cpp 找 publisher 与 consume，理解抽样、CRC 与跨进程同步。
3. inspect.cpp 测一条生命周期。先把同一序号的相对偏移和进程的 maps 对上，再在同一池观察占用与恢复。
4. bench.cpp 画四种发送和接收的复制边界，说明何时使用比较公平的一条在途窗口。改变 payload、消费者数和目标频率，分别报告吞吐与时延。
5. console.cpp 的 start 对应 run.py 的 supervise。顺着 updateView 找回每一项数值的实际来源。
6. 练习接入另一个真实数据集。先建立小片段和源数据校验，再决定是否需要扩充 Wire 类型。

## GDB 示例

使用 RelWithDebInfo 构建目录保留调试符号。断点会扰动实时进程，先用 shm 对照分支学习 fork、等待和定位。打开 gdb，以 build/drive-bench 为程序，参数 shm --bytes 131072 --samples 10 --consumers 2。设置 set follow-fork-mode parent，给 drive::waitUntil 下断点，run 后查看 bt 和 info threads。继续运行后再阅读对照结果。对于已经运行的业务进程，从系统资源页读 PID，调试权限按 Linux 宿主配置。
