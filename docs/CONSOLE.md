# Qt 工作台使用说明

[构建与启动](../README.md#快速上手) · [进程架构](ARCHITECTURE.md) · [可选 iceoryx 补丁](../patches/README.md)

执行 `tools/demo.sh --qt` 打开工作台并点击「运行场景」。首次会准备 TruckScenes 城市混合片段和标定。若已有旧的本地场景，可以只补标定。

Qt 启动的任务默认将结果写入 Redis 历史。请将 redis-server 和 redis-cli 加入 PATH。监督器按需启动自己的本地 Unix socket 服务，CLI 可以省略 Redis。Boreas 导入另需 NumPy、Pillow 和 Requests，在 Ubuntu 24.04 安装 python3-numpy、python3-pil、python3-requests。

    python3 tools/truckscenes.py data/truckscenes/city-mixed --refresh-calibration

## 三面板工作台

- 顶部的发布端和订阅端与下方的 IPC 监控共享一个当前运行目录。拖动面板标题栏可调整位置或拆成单独的窗口。也可打开「视图 → 浮动与停靠」选择面板。`Ctrl+Alt+1…5` 依次切换发布端、订阅端、IPC 监控、性能实验、历史与日志的浮动状态。
- 浮动窗口可拖回主窗口，或从「浮动与停靠」取消对应的浮动状态。正常退出会自动记住主窗口尺寸、分割位置、可见面板和浮动窗口。需要重新排列时可用「视图 → 恢复默认布局」。性能实验和历史日志也在「视图」菜单。
- IPC 三个页签都保留易读视图和原始数据。点击列名按数字或文本排序，拖动列边界改宽度。长列表每页 256 行，可切页或跟随最新。双击记录或点击「完整行」可展开和复制该行，通过「源文件」可访问完整原始数据。RSS/PSS 保持 KiB、持续时间保留 ns、CPU 保持单核百分比。共享内存映射的地址、权限、偏移、设备、inode 和路径分列显示，附带原始行。

## 从一帧看各个进程的持有时间

有 Qt 构建后，直接在 DriveIPC 根目录打开随仓库提供的[事件摘录](lidar-196.tsv)。查看摘录不需要运行 RouDi、Redis 或数据下载脚本。

```bash
./build/drive-console --trace docs/lidar-196.tsv --stream lidar --seq 196
```

`--trace` 也接受包含 `trace-*.tsv` 的运行目录。每次只展示一个样本。`--stream` 和 `--seq` 都可省略，程序会显示符合条件的最新记录。指定的样本已经离开日志窗口时，可将这一帧在各进程的完整事件行汇总成一份 TSV 再打开。保留原来的列顺序和换行符。

在「IPC 监控 → 共享内存与 Chunk」里把「全部主题」切到「激光雷达」。点击「收发时间线」看最近一个匹配样本，或在「同一 Chunk 的收发记录」下双击一行，选中行按回车也可以。时间线窗口打开时保留这一帧，方便与主窗口里更新的记录对照。

![实采 LiDAR 第 196 帧在发布、点云处理、监控与录制进程之间的时间线](screenshots/chunk-timeline.png)

表中最多保留最近 12 条匹配结果。每个日志只索引最近 160,000 字节，需要至少两个不同的订阅进程取到同一条消息。早期记录移出窗口、只有单个读者、事件尚未写完都可能使列表为空。要核对整轮数据，先看运行目录里的 `result.json`，再翻 `trace-*.tsv`。持有时间来自同一进程的 `take` 和 `release` 埋点，最后一次可见释放也不能说明块已经退回池中。

## 长时间回放

在「数据场景 → Boreas 完整驾驶序列」选用 `boreas-2024-12-04-14-44`。未本地准备时 Qt 调用同一个下载工具。导入其他序列时输入官方序列编号。支持断点保留已转换的帧，可再次选择同一序列继续下载。

    python3 tools/boreas.py data/boreas/boreas-2024-12-04-14-44
    ./build/drive-console --manifest data/boreas/boreas-2024-12-04-14-44/manifest.tsv

完整序列共 169.31 秒。顶栏统一显示源数据位置。暂停时发布时钟冻结，RouDi、进程和 IPC 监控继续运行。继续沿用同一发布时钟，倍速对齐四路采集时序。拖动滑块可定位；也可用 Ctrl+Left、Ctrl+Right 向前后跳 10 秒。运行中定位会从目标时刻重启回放进程图，开启新的运行和录制文件，重新建立融合与跟踪历史。暂停后定位的新片段仍处于暂停状态，可用 Ctrl+Space 继续。只调整窗口布局时，进程图继续运行。

启用「循环」后，顶栏显示当前轮次。循环重复当前选中的连续时间范围。顺序播放完整的 Boreas 序列时可保留默认的一轮设置。取消「录制」可降低长时间监看磁盘占用；实验的 IPC 追踪、内省和 SR 快照仍会保存。Boreas 发布端的雷达图保留实际极坐标强度，显示 0–66 m 范围预览。

选择「发布端」查看原始相机、LiDAR 俯视、雷达径向速度和车辆轨迹。运行时界面从发布日志定位帧。结束后可用时间轴逐帧查看。选择「订阅端 · SR」查看 NanoDet 检测、跟踪障碍物和当前前向风险。拖动旋转、滚轮缩放、双击复位。需要判断某个模型的来源时打开「融合目标明细」，对照目标 ID、车体前向及横向距离、跟踪速度和实测雷达径向速度。二维俯视提供独立传感器观测，界面给出帧时间差。

SR 默认使用实测融合目标。数据清单旁有官方标注时可单独切到参考层。旧场景缺少标注尺寸可运行 truckscenes.py 加 --refresh-annotations。原始订阅快照能查 pose、vision、cloud、radar_summary、tracks 和 decision 的采集时间和序号。

## 录制及恢复

1. 运行一次后，在「数据场景」菜单选择「使用本次运行的录制」，或手动打开其他 capture.drive。
2. 点击「回放录制」。有内嵌标定的录制可独立重跑整条链路。
3. 到「性能实验」点击「录制回归」。监督器用同一个文件跑两轮，校验原始数据和六路业务输出。结果列出可比较的 SHA-256，作跨构建基线时用命令行 --baseline 指定之前的 semantic.json。
4. 录制或清单均可作为四种 IPC 对照的载荷输入。持续负载固定用该输入的 LiDAR。进行多组比较时，保持设备、载荷和消费者数一致。
5. 「故障自检」自动注入慢端、动态订阅、持块异常退出以及重启，显示实际 PID、Chunk 段和偏移。「内存池耗尽」单独查证 16 MiB 档耗尽与重借。

## IPC 页面与日志

| 页面 | 证据来源 |
| --- | --- |
| 通信拓扑 | RouDi 发出的端口及队列内省，加可按进程查看的应用取样记录 |
| 共享内存与 Chunk | 池的已用和最低空闲数，/proc 映射及 loan/publish/take/release 埋点 |
| 系统资源 | /proc 的进程状态、CPU、RSS/PSS 和线程数据 |
| 历史与日志 | Redis 保存本次实验摘要。监督器日志、各进程日志和原始数据在本地运行目录 |

CLI 与 Qt 启动相同的后端。调试模型、丢帧和样本内容时常用以下命令。

    tools/demo.sh --qos block --output runs/first-scene
    python3 tests/verify_capture.py runs/first-scene/capture.drive data/truckscenes/city-mixed/manifest.tsv
    build/driveipc source-info --capture runs/first-scene/capture.drive --verify 1
    python3 tools/run.py --capture runs/first-scene/capture.drive --speed 0.8 --qos block --output runs/retry

旧 DRVLOG01 可加 --calibration path/to/calibration.txt。需要限制推理线程数时可以用 --vision-threads 1。调整 --confidence 后用回归基线比较变化。若 RouDi 启动失败，检查该机器是否已有另一个 RouDi、/dev/shm 可用空间及对应 roudi.log。若某节点未就绪，检查该节点日志。命令行模式可省略 --redis。

Qt Creator 可打开 CMakeLists.txt，用 Desktop kit 指定 DRIVE_QT=ON 并配置 iceoryx、ONNX Runtime SDK 和 Qt 的 CMAKE_PREFIX_PATH，实际运行目标为 drive-console。先用 tools/build.sh 可准备这些依赖。在 GDB 对 drive::Loan 或 drive::Received 下断点时可用低速短回放，避免断点改变满速 IPC 实验结果。
