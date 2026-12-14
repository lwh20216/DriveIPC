#!/bin/sh
# Keep counter instrumentation out of the timed binaries and the installed Classic libraries.
set -eu
if [ "$#" -ne 3 ]; then
    echo "Usage: $0 CLASSIC_SOURCE UPSTREAM_PREFIX PATCHED_PREFIX" >&2
    exit 2
fi
root=$(CDPATH='' cd -- "$(dirname -- "$0")/.." && pwd)
source_dir=$(realpath "$1/iceoryx_posh/source/mepoo")
work=$(mktemp -d)
trap 'rm -rf -- "$work"' EXIT
trap 'exit 1' HUP INT TERM

count_refs() (
    prefix=$(realpath "$2")
    includes="$prefix/include/iceoryx/v2.0.8"
    mkdir "$work/$1"
    cd "$work/$1"
    g++ -std=c++14 -O3 -DNDEBUG -isystem "$includes" -c "$root/tools/chunk_bench.cpp" -o bench.o
    # These two translation units are identical in both source trees. The changed
    # templates come from the selected install, just like the regular benchmark.
    for unit in shared_chunk shm_safe_unmanaged_chunk; do
        g++ -std=c++14 -O0 -DNDEBUG --coverage -isystem "$includes" -c "$source_dir/$unit.cpp" -o "$unit.o"
    done
    g++ --coverage bench.o shared_chunk.o shm_safe_unmanaged_chunk.o \
        "$prefix/lib/libiceoryx_posh.a" "$prefix/lib/libiceoryx_hoofs.a" \
        "$prefix/lib/libiceoryx_platform.a" -lpthread -lacl -latomic -lrt -o count
    ./count >/dev/null
    gcov shared_chunk.gcno shm_safe_unmanaged_chunk.gcno >/dev/null
    # Read only standalone statements. A short-circuit condition like the one
    # containing fetch_sub can have multiple gcov blocks on a single source line.
    awk -F: -v name="$1" '
        /m_referenceCounter[.]fetch_add\(/ { adds[FILENAME] = $1 + 0 }
        /: +freeChunk\(\);/ { freed = $1 + 0 }
        END {
            a = adds["shared_chunk.cpp.gcov"]
            b = adds["shm_safe_unmanaged_chunk.cpp.gcov"]
            if (!a || !b || !freed) exit 1
            print name "," a "," b "," a+b "," freed
        }
    ' shared_chunk.cpp.gcov shm_safe_unmanaged_chunk.cpp.gcov
)

echo 'variant,shared_chunk_add,clone_add,total_add,free_chunk'
count_refs upstream "$2"
count_refs patched "$3"
