# 从零部署与 Qt 使用

## 第一次运行

先按 README 安装依赖，再执行 `DRIVE_QT=ON tools/build.sh`。构建脚本会准备固定版本的 iceoryx，也可以通过 `ICEORYX_PREFIX` 复用安装。用 `tools/demo.sh --qt` 打开工作台并点击「运行场景」。默认实车片段约 19.5 秒，工作台按性能页配置的轮次播放，默认一次。结束后，发布端时间轴可以定位输入帧，订阅端时间轴可以定位实际收到的结果快照。

业务消费者用 iceoryx 的 `WaitSet` 在消息到达时唤醒。Qt 每 550 ms 读取最新快照，画面显示采样帧，录制和 IPC 收发按各自的完整序列进行。

命令行可以跑同一条链路。运行 `tools/demo.sh --output runs/first-scene` 后，用 `python3 tests/verify_capture.py runs/first-scene/capture.drive data/truckscenes/manifest.tsv` 逐条核验原始数据、UTC、序号及 CRC。多轮录制时把相同的 `--loops` 值传给校验脚本。运行目录还包含每个进程的日志、原始内省 TSV、`scene-history.jsonl` 和统计结果。若需旧场景，用 `DRIVE_DATASET=boreas tools/demo.sh --qt` 准备并启动 Boreas。

RouDi 无法启动时检查是否已经在跑其他冰羚工程、共享内存是否足够、roudi.log 是否加载正确配置。个别进程未 READY 就先看对应日志。依赖 qt-cmake 的用户也可在 Qt Creator 打开 CMakeLists.txt，选 Desktop GCC，并设置 DRIVE_QT=ON、依赖路径和 DRIVE_ROUDI_EXECUTABLE，选择 drive-console 运行。

## 各界面与后端

| 页面或按钮 | 使用方法 |
| --- | --- |
| 数据场景 | 选择 MAN TruckScenes、已准备的 Boreas 或其他兼容的 `manifest.tsv`。首次选择 TruckScenes 可直接启动官方下载。 |
| 运行场景 / 停止 | 启动监督器、RouDi、四个发布者、业务和内省进程。停止时监督器回收本轮所有子进程。 |
| 发布端 | 实车相机、LiDAR 俯视、俯视雷达点和车辆轨迹。青色表示相对接近，橙色表示相对远离。实时帧由发布日志定位；停止后可拖动时间轴按采集时间对齐预览。 |
| 订阅端 · SR | 独立 `scene` 进程订阅实际业务输出形成俯视图。右侧显示边缘图、点数、定位和离线诊断。浅黄虚框是官方 3D 标注参考层，可关闭。原始订阅快照查看 JSON。 |
| 队列压力 | 调生产者数、字节、Hz、条数、FIFO、消费者延迟及 drop/block，尝试 2 发布者、80 Hz、360 条、256 KiB、FIFO 2、65 ms |
| 内存池耗尽 | 重复借用 12 MiB 并持有，等待池用量可见，释放后验证再借 |
| 动态订阅与异常测试 | 在性能页的下拉菜单，适用于真实链路或队列压力运行。异常退出令本轮动态消费者收到 SIGKILL。 |
| IPC 监控 / 通信拓扑 | 通过 RouDi 端口按主题整理发布者和订阅者。取样证据、发布速率来自应用记录，原始数据页包括端口、队列、服务发现和吞吐 TSV。 |
| IPC 监控 / 共享内存与 Chunk | 看各池用量、最低空闲数、相同 Chunk 的收发和本地释放，以及各进程的共享段映射。原始数据页列出池历史、`/proc` 映射和 Chunk 事件。 |
| IPC 监控 / 系统资源 | 看 PID、线程、状态、CPU、RSS、PSS 和系统内存，也可直接查看 `/proc` 采集的 TSV。 |
| IPC 对照 | 在性能页配置同参运行 Pipe、UDS、POSIX shm 和 iceoryx，绘制 P95 曲线。JSON 保存 P99、吞吐和逐轮结果。 |
| 历史与日志 | 读取 Redis 后双击某次运行可加载参数及本地快照。用「打开本次运行目录」查看完整日志和录制。 |

## 源码阅读与练习

1. core.hpp 看取样类型与 manifest 接口，再看 core.cpp 的 Loan / Received，画出每条异常路径的资源归属。
2. node.cpp 找 publisher 与 consume，理解抽样、CRC 与跨进程同步。
3. inspect.cpp 测一条生命周期。先把同一序号的相对偏移和进程的 maps 对上，再在同一池观察占用与恢复。
4. bench.cpp 画四种发送和接收的复制边界，说明何时使用比较公平的一条在途窗口。改变 payload、消费者数和目标频率，分别报告吞吐与时延。
5. console.cpp 的 start 对应 run.py 的 supervise。顺着 updateView 找回每一项数值的实际来源。
6. 练习接入另一个真实数据集。先建立小片段和源数据校验，再决定是否需要扩充 Wire 类型。

## GDB 示例

使用 RelWithDebInfo 构建目录保留调试符号。断点会扰动实时进程，先用 shm 对照分支学习 fork、等待和定位。打开 gdb，以 build/drive-bench 为程序，参数 shm --bytes 131072 --samples 10 --consumers 2。设置 set follow-fork-mode parent，给 drive::waitUntil 下断点，run 后查看 bt 和 info threads。继续运行后再阅读对照结果。对于已经运行的业务进程，从系统资源页读 PID，调试权限按 Linux 宿主配置。
