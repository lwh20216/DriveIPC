# iceoryx Classic v2.0.8 可选补丁

DriveIPC 默认使用上游原版。[补丁](iceoryx-2.0.8-chunk.patch) 适用于 [v2.0.8](https://github.com/eclipse-iceoryx/iceoryx/tree/35311bfe5338392d65b18f148de70b803f6fc48e)，遵循 [Apache-2.0](LICENSE) 和[上游声明](NOTICE.md)。使用补丁时，应用、内省进程与 RouDi 应使用同一份安装。

## 变更范围

- 在发送、入队、取样和在用表登记之间移动 `SharedChunk`，减少临时引用计数操作。每个独立队列仍保留自己的引用。
- 历史容量为零时跳过历史维护锁。非零历史、队列注册、溢出策略、共享对象布局和 Untyped 接口保持不变。
- 从 `VERSION` 读取顶层工程版本，保证重复配置后的头文件安装路径一致。
- 增加最后读者与历史缓存清理、接收端持有数超限时的内存池回收检查。

## 构建与测试

从 DriveIPC 根目录执行，依赖见 [构建说明](../README.md#快速上手)。以下命令使用新检出的上游源码和独立安装前缀。已有补丁源码时，可直接指定 `ICEORYX_SOURCE`，无需重复应用补丁。

```bash
src="$PWD/build-deps/modified"
git clone --depth 1 --branch v2.0.8 https://github.com/eclipse-iceoryx/iceoryx.git "$src"
git -C "$src" apply --check "$PWD/patches/iceoryx-2.0.8-chunk.patch"
git -C "$src" apply "$PWD/patches/iceoryx-2.0.8-chunk.patch"

DRIVE_BUILD=build-stock DRIVE_QT=ON JOBS=2 tools/build.sh
ICEORYX_SOURCE="$src" DRIVE_BUILD=build-source DRIVE_QT=ON JOBS=2 tools/build.sh
ctest --test-dir build-stock --output-on-failure
ctest --test-dir build-source --output-on-failure
```

脚本默认将原版安装到 `build-deps/prefix`，补丁版安装到 `build-source/iceoryx-prefix`。对照时避免通过 `ICEORYX_PREFIX` 将两版指向同一安装。两组集成测试使用同机共享段，应串行运行。

## 基准结果

在 Ubuntu 24.04.3 x86-64 虚拟机上使用 GCC 13.3、Release 静态库，绑核运行。单线程每次借用 8 B，写入序号，发送后依次取样和释放。每组预热 5,000 次，测量 100,000 条，两版交替运行 10 轮。下表为每轮单条平均耗时的中位数，单位为 ns/条。

| 读者数 | 历史深度 | 上游原版 | 补丁版 |
| ---: | ---: | ---: | ---: |
| 1 | 0 | 367.0 | 324.9 |
| 3 | 0 | 699.3 | 650.9 |
| 8 | 0 | 1,538.8 | 1,445.2 |
| 1 | 4 | 522.6 | 508.0 |
| 3 | 4 | 865.0 | 822.5 |
| 8 | 4 | 1,708.0 | 1,634.0 |

[逐轮 CSV](../docs/benchmark-chunks.csv) · [引用计数统计](../docs/chunk-ref-counts.csv) · [跨进程性能与恢复测试](../docs/EXPERIMENTS.md)

```bash
cmake --build build-stock --target drive-chunk-bench
cmake --build build-source --target drive-chunk-bench
taskset -c 2 python3 tools/compare_chunks.py build-stock/drive-chunk-bench \
  build-source/drive-chunk-bench --rounds 10 --output build-source/chunks.csv
tools/count_chunk_refs.sh "$src" build-deps/prefix build-source/iceoryx-prefix
```

请按主机允许的 CPU 列表调整逻辑核编号，并使用新的 CSV 路径。计时不包含跨进程调度、WaitSet 唤醒或文件读写。计数脚本使用 GCC 和 gcov 单独插桩，不将插桩程序的耗时纳入上表。

用 Boreas 路线 A 前 5 秒的 1,119 条输入录像，原版和补丁版各以 0.8 倍速、阻塞策略回放两轮。每轮的六个业务主题共发布 1,215 条消息。两套构建的输入摘要和各主题序号、采集时间、长度、CRC32 摘要均一致。[回归结果](../docs/results/regression.json) · [录制回归工具](../tools/regression.py)
