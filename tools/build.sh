#!/bin/sh
set -eu
root=$(CDPATH='' cd -- "$(dirname -- "$0")/.." && pwd)
prefix=${ICEORYX_PREFIX:-"$root/build-deps/prefix"}
build=${DRIVE_BUILD:-"$root/build"}
vision=${DRIVE_VISION:-ON}
if [ ! -x "$prefix/bin/iox-roudi" ]; then
    source_dir="$root/build-deps/iceoryx"
    if [ ! -d "$source_dir/.git" ]; then
        mkdir -p "$root/build-deps"
        git clone --depth 1 --branch v2.0.8 https://github.com/eclipse-iceoryx/iceoryx.git "$source_dir"
    fi
    cmake -S "$source_dir/iceoryx_meta" -B "$root/build-deps/iox" \
        -DCMAKE_BUILD_TYPE=Release -DEXAMPLES=OFF -DBINDING_C=OFF -DTOML_CONFIG=ON
    cmake --build "$root/build-deps/iox" --parallel "${JOBS:-4}"
    cmake --install "$root/build-deps/iox" --prefix "$prefix"
fi
vision_prefix=
if [ "$vision" = ON ]; then
    vision_prefix=$("$root/tools/prepare_vision.sh")
fi
cmake -S "$root" -B "$build" -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_PREFIX_PATH="$prefix${vision_prefix:+;$vision_prefix}${DRIVE_EXTRA_PREFIX:+;$DRIVE_EXTRA_PREFIX}" \
    -DDRIVE_VISION="$vision" \
    -DDRIVE_QT="${DRIVE_QT:-OFF}" -DDRIVE_ROUDI_EXECUTABLE="$prefix/bin/iox-roudi" \
    -DDRIVE_TEST_ROUDI="$prefix/bin/iox-roudi"
cmake --build "$build" --parallel "${JOBS:-4}"
