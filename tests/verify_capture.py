#!/usr/bin/env python3
"""Check every recorded packet against source payload and UTC time."""
import argparse
from collections import defaultdict, Counter
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"tools"))
from capture import read_capture


def verify(capture, manifest, loops):
    indexed = defaultdict(list)
    for item in manifest.read_text().splitlines():
        stamp, stream, relative, *region = item.split("\t")
        indexed[stream].append((int(stamp), manifest.parent / relative, region))
    stamps = [stamp for frames in indexed.values() for stamp, _, _ in frames]
    period = max(stamps)-min(stamps)+750000
    found = Counter()
    seen = set()
    wrapped = []

    def check(stream, seq, utc, flags, data):
        count = len(indexed[stream])
        assert 1 <= seq <= count*loops
        assert (stream, seq) not in seen, ("duplicate recorded sample", stream, seq)
        seen.add((stream, seq))
        times, origin, region = indexed[stream][(seq-1)%count]
        with origin.open("rb") as source:
            if region: source.seek(int(region[0]))
            target = source.read(int(region[1])) if region else source.read()
        assert data == target, (seq,stream)
        wrapped.append((utc, times, (seq-1)//count))
        found[stream] += 1

    magic, calibration = read_capture(capture,check)
    assert all(stamp == original+(cycle*period if magic == b"DRVLOG02" else 0)
               for stamp,original,cycle in wrapped)
    meta = manifest.parent/"calibration.txt"
    if magic == b"DRVLOG02":
        assert calibration == (meta.read_bytes() if meta.exists() else b"")
    assert found == Counter({stream: len(items)*loops for stream,items in indexed.items()}), found
    return dict(found)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("capture", type=Path)
    p.add_argument("manifest", type=Path)
    p.add_argument("--loops", type=int, default=1)
    a = p.parse_args()
    print(verify(a.capture,a.manifest,a.loops))
