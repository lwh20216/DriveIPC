# DriveIPC

[English](README.en.md) · [架构](docs/ARCHITECTURE.md) · [数据与部署](docs/DATASETS.md) · [Qt 工作台](docs/CONSOLE.md) · [实验与实测结果](docs/EXPERIMENTS.md)

DriveIPC 是基于 **iceoryx Classic 2.0.8** 的 Linux/C++ 多传感器进程间通信与数据处理平台。四个发布进程按采集时间回放 Boreas，相机、激光雷达、毫米波雷达和车辆状态各有独立处理进程。结果经 iceoryx 再发布，供时间对齐、跟踪、离线规则和观测进程使用。

项目关注三个可检验的问题。多个进程是否读到了同一块共享内存？队列积压或读者异常退出时会发生什么？在相同负载下，各种 IPC 机制用了多少时间、CPU 和内存？

![路线 A 的数据输入、点云俯视、传感器处理结果和 IPC 监控](docs/screenshots/workbench.png)

图中数据来自 UTIAS ASRL 的 [Boreas](https://registry.opendata.aws/boreas/)，经缩放、点云筛选、投影和处理结果叠加。[署名及许可](THIRD_PARTY.md)

## 快速上手

在 Ubuntu 24.04 的普通用户环境中，从仓库根目录执行。首次构建会通过网络获取 Classic、ONNX Runtime 和模型。默认内存池需要约 373 MiB 共享内存，建议为 `/dev/shm` 留出至少 512 MiB。

```bash
sudo apt-get update
sudo apt-get install -y build-essential git cmake curl libacl1-dev libpng-dev \
  libjpeg-dev zlib1g-dev qt6-base-dev python3 python3-numpy python3-pil python3-requests
DRIVE_QT=ON JOBS=2 tools/build.sh
ctest --test-dir build --output-on-failure
```

测试使用本地生成的小型输入，包含真实多进程传输、录制回放、CRC 异常、内存池耗尽、慢订阅者和进程恢复。无需预先下载路线。先运行一个不限于数据集的传输对照也可以。

```bash
python3 tools/bench.py --bytes 1048576 --consumers 2 --hz 50 --seconds 3 --repeat 3
```

## 真实数据回放

```bash
python3 tools/boreas.py --route A
DRIVE_ROUTE=A tools/demo.sh --qt
```

在工作台选择「运行场景」。路线 B 使用 `--route B` 和 `DRIVE_ROUTE=B`。也可单独运行 `build/drive-console`，在「数据场景」菜单选择需要下载或打开的路线。路线 A 约 169 秒，路线 B 约 368 秒，首次导入分别需要约 13 和 31.5 GiB 网络流量。

```bash
# 无界面运行一整条路线，并验证四路录制
A=data/boreas/boreas-2024-12-04-14-44/manifest.tsv
python3 tools/run.py --manifest "$A" --qos block --queue 16 --output runs/route-a
python3 tests/verify_capture.py runs/route-a/capture.drive "$A" --pipeline
build/drive-console --open-run runs/route-a
```

每次运行使用新的输出目录。程序自行启动和关闭配套的 RouDi，实例之间互斥。回放默认按原速、阻塞式队列运行。`--duration 10` 限制输入时间，`--no-record` 关闭录像，`--model off` 保留相机解码和彩色预览，跳过模型推理。更多选项见 [部署说明](docs/DATASETS.md)。

在[工作台](docs/CONSOLE.md)点击拓扑节点查看收发关系，双击共享内存页的样本对照多个读者的持有时间。运行 `build/drive-console --trace docs/lidar-196.tsv` 可直接查看单帧事件，无需数据集或 RouDi。

## 验证边界

- 接收者直接读取发布者写入的共享 Chunk。可在[一帧的真实事件记录](docs/lidar-196.tsv)里核对段号、偏移、长度、序号、时间戳、CRC32 和三个进程的取样及归还。文件读取、图像解码、计算中间量、录制和界面绘制仍然有数据复制。
- 点云俯视显示测量点。雷达是转动扫描的强度图，相机框来自可选 NanoDet 推理。没有载入数据集目标标注。聚类、类别关联、速度估计及近距提示都可能出错，平台无车辆执行接口。
- [四种传输对照及持续负载](docs/EXPERIMENTS.md)分开报告单向耗时、吞吐、资源、丢失和背压。默认构建使用上游原版，另有[可选的 Classic 引用计数优化补丁](patches/README.md)及独立验证。

## 目录

| 位置 | 职责 |
| --- | --- |
| `include/drive/`、`src/` | C++ 数据协议、共享内存所有权、处理节点、对照实验和 Qt |
| `config/roudi.toml` | 共享段与固定大小 Chunk 池 |
| `tools/` | 构建、数据转换、进程管理、回归和统计 |
| `tests/`、`docs/` | 测试、采样证据和复现说明 |
| `data/`、`runs/`、`build*/` | 本机输入、运行记录和构建缓存，均由 Git 忽略 |

[MIT](LICENSE) · [第三方软件与数据许可](THIRD_PARTY.md) · [参与贡献](CONTRIBUTING.md)
