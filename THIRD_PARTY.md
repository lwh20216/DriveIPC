# Third-party materials

- The Iceoryx Classic v2.0.8 dependency is built separately from the upstream sources and distributed under the Apache-2.0 license. [Upstream release](https://github.com/eclipse-iceoryx/iceoryx/releases/tag/v2.0.8)
- Qt 6 is an optional system dependency. Qt Base modules have their applicable upstream open-source/commercial licensing terms. [Qt open-source licensing](https://doc.qt.io/qt-6/licensing.html)
- libpng, libjpeg and zlib are linked against separately installed system dependencies. [libpng](https://www.libpng.org/pub/png/src/libpng-LICENSE.txt) · [libjpeg-turbo](https://github.com/libjpeg-turbo/libjpeg-turbo/blob/main/LICENSE.md) · [zlib](https://zlib.net/zlib_license.html)
- Redis is an external program. This repo ships no Redis binary. Obtain Redis under your selected upstream/distribution version's license. The reference machine used Redis 7.2.12.
- The default dataset is **MAN TruckScenes**, published by MAN Truck & Bus SE. The importer downloads scene `scene-fb64d203d417452f830ca73efed80c41-11` from v1.2-mini, retains selected JPEGs, transforms lidar and radar coordinates, and derives packet layouts, local poses, and a compact reference-annotation file. Dataset terms are CC BY-NC-SA 4.0. [Official data registry](https://registry.opendata.aws/man-truckscenes/) · [Legal terms](https://creativecommons.org/licenses/by-nc-sa/4.0/legalcode.en)
- The **Boreas Autonomous Driving Dataset** remains available as a separate preset, from UTIAS ASRL sequence `boreas-2021-04-08-12-44`. The importer selects a time subset, retains camera, lidar and polar radar, and adapts the post-processed lidar poses. Dataset terms are CC BY 4.0. [Boreas AWS registry](https://registry.opendata.aws/boreas/) · [Legal terms](https://creativecommons.org/licenses/by/4.0/legalcode.en)

## Redistribution

The MIT license covers DriveIPC code. Both presets fetch data directly from the official sources. Raw sensor files, converted datasets, recordings, and previews containing TruckScenes imagery stay in local ignored directories. A distribution of TruckScenes or material adapted from it must follow its attribution, noncommercial and share-alike conditions. [TruckScenes license](https://creativecommons.org/licenses/by-nc-sa/4.0/legalcode.en)
