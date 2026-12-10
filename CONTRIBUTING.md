# Contributing to DriveIPC

[中文说明](#参与贡献) · [Open an issue](https://github.com/lwh20216/DriveIPC/issues)

1. Check the existing issues and [build instructions](README.en.md#quick-start). For a bug, include a version or commit, distro, build options, command, expected behavior and observed behavior.
2. Keep changes focused. Follow the C++14 core and C++17 Qt/vision boundaries in [CMakeLists.txt](CMakeLists.txt). Include a test or a reproducible command where it can verify the change.
3. Run `ctest --test-dir build --output-on-failure`. For performance work, report the source, payload fingerprint, pacing, ACK/backpressure policy, consumer count and repeated raw results. Include missing samples as well as latency.
4. Open a pull request against `main`. Explain the behavior change and list the validation you ran. Use the [third-party terms](THIRD_PARTY.md) for dataset and model attribution. Share paths relative to the project and keep sensor captures, datasets, credentials and build outputs local.

## 参与贡献

1. 先查找已有 Issue，并按 [构建说明](README.md#快速上手) 尝试复现。报告中写明版本、系统、构建选项、命令、预期和实际结果。
2. 按单个问题组织改动，遵循核心 C++14 与 Qt/视觉 C++17 的边界。提交前运行 CTest，附相关测试或可复现的命令。
3. 对性能变更给出载荷指纹、发送策略、消费者数量、缺样和逐轮数据。脱敏后再附日志，数据许可见 [第三方声明](THIRD_PARTY.md)。
4. 向 `main` 发起 PR，说明行为变化及验证结果。数据集、录制、凭据和构建产物保存在本地。
