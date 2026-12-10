#!/bin/sh
set -eu
root=$(CDPATH='' cd -- "$(dirname -- "$0")/.." && pwd)
build=${DRIVE_BUILD:-"$root/build"}
scene=${DRIVE_SCENE:-city-mixed}
case "$scene" in
    city-mixed|city-snow|highway-rain) ;;
    *) printf '%s\n' 'DRIVE_SCENE must be city-mixed, city-snow or highway-rain' >&2; exit 2 ;;
esac
manifest="$root/data/truckscenes/$scene/manifest.tsv"
if [ ! -s "$manifest" ]; then python3 "$root/tools/truckscenes.py" "$root/data/truckscenes/$scene" --preset "$scene"; fi
if [ ! -s "$root/data/truckscenes/$scene/calibration.txt" ]; then
    python3 "$root/tools/truckscenes.py" "$root/data/truckscenes/$scene" --refresh-calibration
fi
export ROUDI=${ROUDI:-"${ICEORYX_PREFIX:-$root/build-deps/prefix}/bin/iox-roudi"}
if [ "${1:-}" = "--qt" ]; then
    shift
    exec "$build/drive-console" --manifest "$manifest" "$@"
fi
exec python3 "$root/tools/run.py" --bin "$build" --manifest "$manifest" "$@"
