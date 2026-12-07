#!/usr/bin/env python3
"""Check every recorded packet against source payload and UTC time."""
import argparse
from collections import defaultdict, Counter
from pathlib import Path
import struct
import zlib

HEADER = struct.Struct("<IIQQQII")
TYPES = ["camera", "lidar", "radar", "state"]


def verify(capture, manifest, loops):
    indexed = defaultdict(list)
    for item in manifest.read_text().splitlines():
        stamp, stream, relative = item.split("\t")
        indexed[stream].append((int(stamp), manifest.parent / relative))
    found = Counter()
    seen = set()
    with capture.open("rb") as handle:
        if handle.read(8) != b"DRVLOG01":
            raise ValueError("bad recording magic")
        while block := handle.read(HEADER.size):
            if len(block) != HEADER.size:
                raise ValueError("truncated header")
            magic, kind, seq, utc, sent, length, _ = HEADER.unpack(block)
            assert magic == 0x44524956 and kind < 4 and sent > 0 and 0 < length <= 14*1024*1024
            stream = TYPES[kind]
            data = handle.read(length)
            checksum = handle.read(4)
            if len(data) != length or len(checksum) != 4:
                raise ValueError(f"truncated capture at {stream}/{seq}")
            crc, = struct.unpack("<I", checksum)
            assert len(data) == length and zlib.crc32(data) == crc
            assert 1 <= seq <= len(indexed[stream]) * loops and (stream, seq) not in seen
            stamp, origin = indexed[stream][(seq-1) % len(indexed[stream])]
            assert stamp == utc and data == origin.read_bytes(), (seq, stream)
            seen.add((stream, seq))
            found[stream] += 1
    assert found == Counter({stream: len(items)*loops for stream, items in indexed.items()}), found
    return dict(found)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("capture", type=Path)
    p.add_argument("manifest", type=Path)
    p.add_argument("--loops", type=int, default=1)
    a = p.parse_args()
    print(verify(a.capture,a.manifest,a.loops))
