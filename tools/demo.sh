#!/bin/sh
set -eu
root=$(CDPATH='' cd -- "$(dirname -- "$0")/.." && pwd)
build=${DRIVE_BUILD:-"$root/build"}
manifest="$root/data/boreas/manifest.tsv"
if [ ! -s "$manifest" ]; then python3 "$root/tools/boreas.py" "$root/data/boreas"; fi
export ROUDI=${ROUDI:-"${ICEORYX_PREFIX:-$root/build-deps/prefix}/bin/iox-roudi"}
if [ "${1:-}" = "--qt" ]; then
    shift
    exec "$build/drive-console" "$@"
fi
exec python3 "$root/tools/run.py" --bin "$build" --manifest "$manifest" "$@"
