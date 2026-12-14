#!/bin/sh
set -eu
root=$(CDPATH='' cd -- "$(dirname -- "$0")/.." && pwd)
build=$(realpath -m "${DRIVE_BUILD:-$root/build}")
vision=${DRIVE_VISION:-ON}
prefix=${ICEORYX_PREFIX:-"$root/build-deps/prefix"}
source_dir=${ICEORYX_SOURCE:-}
iox_build="$root/build-deps/iox"
if [ -n "$source_dir" ]; then
    # Always rebuild a developer checkout. Keep it separate from the upstream cache.
    prefix="${ICEORYX_PREFIX:-$build/iceoryx-prefix}"
    iox_build="$build/iceoryx-build"
elif [ ! -x "$prefix/bin/iox-roudi" ]; then
    source_dir="$root/build-deps/iceoryx"
    if [ ! -d "$source_dir/.git" ]; then
        mkdir -p "$root/build-deps"
        git clone --depth 1 --branch v2.0.8 https://github.com/eclipse-iceoryx/iceoryx.git "$source_dir"
    fi
fi
prefix=$(realpath -m "$prefix")
if [ -n "$source_dir" ]; then
    cmake -S "$source_dir/iceoryx_meta" -B "$iox_build" \
        -DCMAKE_BUILD_TYPE=Release -DEXAMPLES=OFF -DBINDING_C=OFF -DTOML_CONFIG=ON \
        -DDOWNLOAD_TOML_LIB="${DOWNLOAD_TOML_LIB:-ON}" -DCMAKE_INSTALL_PREFIX="$prefix"
    cmake --build "$iox_build" --parallel "${JOBS:-4}"
    cmake --install "$iox_build"
fi
vision_prefix=
if [ "$vision" = ON ]; then
    vision_prefix=$("$root/tools/prepare_vision.sh")
fi
cmake -S "$root" -B "$build" -DCMAKE_BUILD_TYPE=Release -U'iceoryx_*_DIR' \
    -DCMAKE_PREFIX_PATH="$prefix${vision_prefix:+;$vision_prefix}${DRIVE_EXTRA_PREFIX:+;$DRIVE_EXTRA_PREFIX}" \
    -DDRIVE_VISION="$vision" \
    -DDRIVE_QT="${DRIVE_QT:-OFF}" -DDRIVE_ROUDI_EXECUTABLE="$prefix/bin/iox-roudi" \
    -DDRIVE_TEST_ROUDI="$prefix/bin/iox-roudi"
cmake --build "$build" --parallel "${JOBS:-4}"
