# 从零部署与 Qt 使用

## 第一次运行

先按 README 安装依赖，执行 DRIVE_QT=ON tools/build.sh。工具构建固定上游版本或复用 ICEORYX_PREFIX。运行 tools/demo.sh，在 runs 下找到结果 JSON、内省 TSV、每个进程的日志和 capture.drive。首次按字节对象下载约 505 MiB。真实样本完整发布一次约 6 秒，工作台默认循环一次，可在性能页调整回放轮次。用 python3 tests/verify_capture.py 接录制文件和原始 manifest.tsv 验证，包括多循环时的 --loops 参数。

RouDi 无法启动时检查是否已经在跑其他冰羚工程、共享内存是否足够、roudi.log 是否加载正确配置。个别进程未 READY 就先看对应日志。依赖 qt-cmake 的用户也可在 Qt Creator 打开 CMakeLists.txt，选 Desktop GCC，并设置 DRIVE_QT=ON、依赖路径和 DRIVE_ROUDI_EXECUTABLE，选择 drive-console 运行。

## 各界面与后端

| 页面或按钮 | 使用方法 |
| --- | --- |
| 选择数据清单 | 选择同协议的 manifest.tsv，预览对应发布序号的真实数据 |
| 真实数据运行 | 拉起 RouDi、四个发布者、业务与内省进程，就绪后发样 |
| 真实传感器 | 5MP 相机和雷达图；点云以每 42 点取 1 绘制俯视；Applanix ENU 平面轨迹 |
| 队列压力 | 调生产者数、字节、Hz、条数、FIFO、消费者延迟及 drop/block，尝试 2 发布者、80 Hz、360 条、256 KiB、FIFO 2、65 ms |
| 内存池耗尽 | 重复借用 12 MiB 并持有，等待池用量可见，释放后验证再借 |
| 动态订阅、取消、异常退出、重启 | 在真实链路或压力运行中发控制命令。异常退出使用 SIGKILL 作用于本轮动态消费者 |
| 通信拓扑 | 动态发现、端口、队列、吞吐 topic 及实际收样日志末秒统计 |
| 共享内存与 Chunk | 实际池占用、历史最低空闲；应用埋点显示段 ID 与偏移；proc maps 显示真实映射 |
| 系统资源 | PID、线程、状态、CPU、RSS/PSS 和系统内存 |
| 对照实验 | 同参运行 Pipe、UDS、POSIX shm 和 iceoryx，绘制 P95 曲线，JSON 可查 P99、吞吐与原始重复轮次 |
| Redis 历史 | 点击刷新，双击某个实验恢复参数、查看结果和目录 |
| 停止、打开运行目录 | 让监督器回收进程，并查看完整证据 |

## 源码阅读与练习

1. core.hpp 看取样类型与 manifest 接口，再看 core.cpp 的 Loan / Received，画出每条异常路径的资源归属。
2. node.cpp 找 publisher 与 consume，理解抽样、CRC 与跨进程同步。
3. inspect.cpp 测一条生命周期。先把同一序号的相对偏移和进程的 maps 对上，再在同一池观察占用与恢复。
4. bench.cpp 画四种发送和接收的复制边界，说明何时使用比较公平的一条在途窗口。改变 payload、消费者数和目标频率，分别报告吞吐与时延。
5. console.cpp 的 start 对应 run.py 的 supervise。顺着 updateView 找回每一项数值的实际来源。
6. 练习接入另一个真实数据集。先建立小片段和源数据校验，再决定是否需要扩充 Wire 类型。

## GDB 示例

使用 RelWithDebInfo 构建目录保留调试符号。断点会扰动实时进程，先用 shm 对照分支学习 fork、等待和定位。打开 gdb，以 build/drive-bench 为程序，参数 shm --bytes 131072 --samples 10 --consumers 2。设置 set follow-fork-mode parent，给 drive::waitUntil 下断点，run 后查看 bt 和 info threads。继续运行后再阅读对照结果。对于已经运行的业务进程，从系统资源页读 PID，调试权限按 Linux 宿主配置。
