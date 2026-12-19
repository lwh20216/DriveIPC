#!/usr/bin/env python3
"""Check every recorded packet against source payload and UTC time."""
import argparse
import base64
import struct
import json
import math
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


def verify_pipeline(replay, counts):
    """Check a complete, calibrated run with recording and the six business topics."""
    result = json.loads((replay/"result.json").read_text())
    assert result["status"] == "passed", result.get("detail", result["status"])
    routes = {"camera": "vision monitor record", "lidar": "cloud monitor record",
              "radar": "radar monitor record", "state": "vehicle monitor record",
              "vision": "fusion scene", "cloud": "fusion scene", "pose": "fusion scene",
              "radar_summary": "fusion scene", "tracks": "planning scene", "decision": "monitor scene"}
    derived = {"vision": "camera", "cloud": "lidar", "radar_summary": "radar",
               "pose": "state", "decision": "lidar", "tracks": "lidar"}
    expected = {**counts, **{key: counts[source] for key, source in derived.items()}}
    assert result["published"] == expected
    audit = result["chunk_audit"]
    assert audit["completed_publishes"] == sum(expected.values())
    assert audit["fanout_by_stream"] == expected
    assert not audit["mismatches"] and not audit["unreleased_takes"]
    assert audit["takes"] == audit["releases"] and not result["delivery_gaps"]
    for topic, readers in routes.items():
        for reader in readers.split():
            channel = result["streams"][reader+"/"+topic]
            assert channel["received"] == expected[topic], (reader, topic)
    assert result["perception"]["radar_associations"] > 0
    scene = json.loads((replay/"scene.json").read_text())
    streams = scene["streams"]
    assert scene["observer_pid"] > 0 and derived.keys() == streams.keys()
    vision = streams["vision"]["thumbnail"]
    check_preview(vision)
    cloud = streams["cloud"]
    assert scene_points(cloud) and cloud["point_format"]=="xyzi" and "obstacles" in cloud
    radar = streams["radar_summary"]
    assert radar["calibrated"] and scene_points(radar) and streams["tracks"]["pose_valid"]
    snapshots = aligned = 0
    with (replay/"scene-history.jsonl").open() as history:
        for line in history:
            snapshots += 1
            streams = json.loads(line)["streams"]
            fused = streams.get("tracks", {})
            if fused.get("radar_pose"):
                aligned += 1
                assert fused["radar_us"] == streams["radar_summary"]["utc_us"]
                assert abs(fused["radar_us"] - fused["utc_us"]) <= 55000
            if fused.get("camera_us"):
                assert fused["camera_us"] == streams["vision"]["utc_us"]
                assert abs(fused["camera_us"] - fused["utc_us"]) <= 70000
            for box in streams.get("cloud",{}).get("obstacles",[]):
                assert math.isfinite(box["yaw"]) and min(box["l"],box["w"],box["h"])>0
    assert snapshots>1 and aligned>0
    assert (replay/"processes.tsv").exists() and (replay/"pool-history.tsv").stat().st_size>100
    return {"checked_snapshots": snapshots, "radar_pose_snapshots": aligned,
            "topics": len(expected), "verified_deliveries": audit["releases"]}


def scene_points(stream):
    if "points_f32le" not in stream:
        return stream["points"]
    raw = base64.b64decode(stream["points_f32le"], validate=True)
    assert len(raw) == 16*stream["point_count"]
    return list(struct.iter_unpack("<ffff", raw))


def check_preview(vision):
    assert vision["w"] > 0 and vision["h"] > 0
    if "jpeg_b64" in vision:
        image = base64.b64decode(vision["jpeg_b64"], validate=True)
        assert image.startswith(bytes.fromhex("ffd8")) and image.endswith(bytes.fromhex("ffd9"))
    else:
        assert len(bytes.fromhex(vision["gray_hex"])) == vision["w"]*vision["h"]


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("capture", type=Path)
    p.add_argument("manifest", type=Path)
    p.add_argument("--loops", type=int, default=1)
    p.add_argument("--pipeline", action="store_true", help="also check the full recorded Boreas run and all business topics")
    a = p.parse_args()
    if not __debug__:
        p.error("verification requires assertions enabled")
    counts = verify(a.capture,a.manifest,a.loops)
    print(counts)
    if a.pipeline:
        print(verify_pipeline(a.capture.parent, counts))
