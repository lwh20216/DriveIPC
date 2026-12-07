# Third-party materials

- The Iceoryx Classic v2.0.8 dependency is built separately from the upstream sources and distributed under the Apache-2.0 license. [Upstream release](https://github.com/eclipse-iceoryx/iceoryx/releases/tag/v2.0.8)
- Qt 6 is an optional system dependency. Qt Base modules have their applicable upstream open-source/commercial licensing terms. [Qt open-source licensing](https://doc.qt.io/qt-6/licensing.html)
- libpng and zlib are linked against separately installed system dependencies. See the [libpng license](https://www.libpng.org/pub/png/src/libpng-LICENSE.txt) and [zlib license](https://zlib.net/zlib_license.html).
- Redis is an external program. This repo ships no Redis binary. Obtain Redis under your selected upstream/distribution version's license. The reference machine used Redis 7.2.12.
- The showcase and default downloaded clip include pixels and point measurements from the **Boreas Autonomous Driving Dataset**, UTIAS ASRL, sequence `boreas-2021-04-08-12-44`. Boreas data are under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). The clip is a time subset, the screenshots include scaled images and render polar radar, subsampled lidar and a trajectory from post-processed lidar poses. The MIT license covers project code. Raw dataset downloads are fetched from the original source. [Boreas AWS registry and license](https://registry.opendata.aws/boreas/) · [Boreas dataset paper](https://arxiv.org/abs/2203.10168)

## Redistribution

The dataset's CC BY 4.0 terms allow redistribution of its original files when the license and attribution conditions are met, including identifying changes when applicable. DriveIPC distributes the attributed demo screenshot and provides an official-source downloader for the raw clip. Raw sensor files and captures are excluded from both Git and release assets. The downloader fetches approximately 505 MiB from the original Boreas S3 bucket without account credentials. [Legal terms](https://creativecommons.org/licenses/by/4.0/legalcode.en)
