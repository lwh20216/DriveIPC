#!/bin/sh
set -eu
root=$(CDPATH='' cd -- "$(dirname -- "$0")/.." && pwd)
build=${DRIVE_BUILD:-"$root/build"}
case "${DRIVE_ROUTE:-A}" in
    A) sequence=boreas-2024-12-04-14-44 ;;
    B) sequence=boreas-2025-02-22-11-24 ;;
    *) echo "DRIVE_ROUTE must be A or B" >&2; exit 2 ;;
esac
dir="$root/data/boreas/$sequence"
if [ ! -s "$dir/manifest.tsv" ]; then
    python3 "$root/tools/boreas.py" "$dir" --sequence "$sequence"
fi
if [ "${1:-}" = "--qt" ]; then
    shift
    exec "$build/drive-console" --manifest "$dir/manifest.tsv" "$@"
fi
exec python3 "$root/tools/run.py" --bin "$build" --manifest "$dir/manifest.tsv" "$@"
