#!/bin/sh
set -eu
root=$(CDPATH='' cd -- "$(dirname -- "$0")/.." && pwd)
cache="$root/build-deps/vision"
version=1.22.0
case $(uname -m) in
    x86_64) arch=x64; ort_sha=8344d55f93d5bc5021ce342db50f62079daf39aaafb5d311a451846228be49b3 ;;
    aarch64) arch=aarch64; ort_sha=bb76395092d150b52c7092dc6b8f2fe4d80f0f3bf0416d2f269193e347e24702 ;;
    *) echo 'ONNX Runtime CPU bootstrap supports Linux x86-64 and aarch64.' >&2; exit 1 ;;
esac
package="onnxruntime-linux-$arch-$version"
prefix=${ONNXRUNTIME_PREFIX:-"$cache/$package"}
mkdir -p "$cache"
temp=$(mktemp -d "$cache/.fetch-XXXXXX")
trap 'rm -rf -- "$temp"' EXIT HUP INT TERM
download() {
    curl --fail --silent --show-error --location --retry 3 --connect-timeout 15 --max-time 180 -o "$2" "$1"
    printf '%s  %s\n' "$3" "$2" | sha256sum --check --status
}
if [ ! -f "$prefix/lib/cmake/onnxruntime/onnxruntimeConfig.cmake" ]; then
    if [ -n "${ONNXRUNTIME_PREFIX:-}" ]; then
        echo "ONNXRUNTIME_PREFIX has no 1.22.0 CMake package: $prefix" >&2
        exit 1
    fi
    download "https://github.com/microsoft/onnxruntime/releases/download/v$version/$package.tgz" "$temp/ort.tgz" "$ort_sha"
    tar -xzf "$temp/ort.tgz" -C "$temp"
    mv -T "$temp/$package" "$prefix"
fi
model_sha=4b82da9944b88577175ee23a459dce2e26e6e4be573def65b1055dc2d9720186
if ! printf '%s  %s\n' "$model_sha" "$cache/nanodet.onnx" | sha256sum --check --status 2>/dev/null; then
    model_repo=https://huggingface.co/opencv/object_detection_nanodet
    revision=5bfd47077350a726ad440dd7bd1e1e35e8ebcfb2
    download "$model_repo/resolve/$revision/object_detection_nanodet_2022nov.onnx" "$temp/nanodet.onnx" "$model_sha"
    mv "$temp/nanodet.onnx" "$cache/nanodet.onnx"
fi
printf '%s\n' "$prefix"
