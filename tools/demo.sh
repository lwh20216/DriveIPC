#!/bin/sh
set -eu
root=$(CDPATH='' cd -- "$(dirname -- "$0")/.." && pwd)
build=${DRIVE_BUILD:-"$root/build"}
dataset=${DRIVE_DATASET:-truckscenes}
case "$dataset" in truckscenes|boreas) ;; *) printf '%s\n' 'DRIVE_DATASET must be truckscenes or boreas' >&2; exit 2 ;; esac
manifest="$root/data/$dataset/manifest.tsv"
if [ ! -s "$manifest" ]; then python3 "$root/tools/$dataset.py" "$root/data/$dataset"; fi
export ROUDI=${ROUDI:-"${ICEORYX_PREFIX:-$root/build-deps/prefix}/bin/iox-roudi"}
if [ "${1:-}" = "--qt" ]; then
    shift
    exec "$build/drive-console" --manifest "$manifest" "$@"
fi
exec python3 "$root/tools/run.py" --bin "$build" --manifest "$manifest" "$@"
