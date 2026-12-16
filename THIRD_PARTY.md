# Third-party materials

- The Iceoryx Classic v2.0.8 dependency is built separately from the upstream sources and distributed under the Apache-2.0 license. [Upstream release](https://github.com/eclipse-iceoryx/iceoryx/releases/tag/v2.0.8)
- The optional [Classic patch](patches/iceoryx-2.0.8-chunk.patch) contains upstream context and modifications to the build, chunk ownership transfers and POSH tests. It retains the upstream [Apache-2.0 license](patches/LICENSE) and [notices](patches/NOTICE.md). See the [change description and comparison](patches/README.md).
- Qt 6 is an optional system dependency. Qt Base modules have their applicable upstream open-source/commercial licensing terms. [Qt open-source licensing](https://doc.qt.io/qt-6/licensing.html)
- libpng, libjpeg and zlib are linked against separately installed system dependencies. [libpng](https://www.libpng.org/pub/png/src/libpng-LICENSE.txt) · [libjpeg-turbo](https://github.com/libjpeg-turbo/libjpeg-turbo/blob/main/LICENSE.md) · [zlib](https://zlib.net/zlib_license.html)
- Microsoft ONNX Runtime 1.22.0 CPU SDK is downloaded separately under the MIT license, with upstream third-party notices in its archive. [Release](https://github.com/microsoft/onnxruntime/releases/tag/v1.22.0)
- The NanoDet-m-plus-1.5x 416 ONNX weights come from OpenCV Zoo under Apache-2.0. The download pins the model revision and keeps the weights in the local dependency cache. The BGR normalization, feature-map strides and distance bins follow the upstream model documentation and demo. [OpenCV Zoo](https://github.com/opencv/opencv_zoo/tree/main/models/object_detection_nanodet) · [Pinned model repository](https://huggingface.co/opencv/object_detection_nanodet/tree/5bfd47077350a726ad440dd7bd1e1e35e8ebcfb2)
- Redis is an external program. This repo ships no Redis binary. Obtain Redis under your selected upstream/distribution version's license.

## Boreas data and screenshot attribution

The [Boreas Autonomous Driving Dataset](https://www.boreas.utias.utoronto.ca/) is published by the Autonomous Space Robotics Lab, University of Toronto Institute for Aerospace Studies (UTIAS ASRL). The project fetches `boreas-2024-12-04-14-44` and `boreas-2025-02-22-11-24` directly from the [public AWS bucket](https://registry.opendata.aws/boreas/) under [Creative Commons Attribution 4.0 International](https://creativecommons.org/licenses/by/4.0/).

The camera, LiDAR, radar and trajectory views in [workbench.png](docs/screenshots/workbench.png) use the first sequence. [route-b.png](docs/screenshots/route-b.png) shows the second sequence. Adaptations include resizing, JPEG and grayscale conversion, calibration transforms, subsampling, projections, model detections and UI overlays. The input data and derived sensor imagery retain their original attribution and license. The repository contains no downloadable sensor payloads, model weights or drive recordings. The project code is licensed under [MIT](LICENSE).
