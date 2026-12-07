#!/usr/bin/env python3
"""Download a synchronized Boreas clip from the public S3 bucket (no account)."""
import argparse
import concurrent.futures
import csv
import json
import math
import pathlib
import re
import struct
import tempfile
import time
import urllib.parse
import urllib.request
import xml.etree.ElementTree as ET

BASE = "https://boreas.s3.us-west-2.amazonaws.com"
DEFAULT = "boreas-2021-04-08-12-44"
NS = {"s": "http://s3.amazonaws.com/doc/2006-03-01/"}


def get(key, query=None):
    url = BASE + "/" + urllib.parse.quote(key)
    if query:
        url += "?" + urllib.parse.urlencode(query)
    for attempt in range(3):
        try:
            with urllib.request.urlopen(url, timeout=35) as response:
                contents = response.read()
                length = response.headers.get("Content-Length")
                if length and len(contents) != int(length):
                    raise OSError("short download")
                return contents
        except OSError:
            if attempt == 2:
                raise
            time.sleep(attempt + 1)


def index(prefix, after=None):
    query = {"list-type": "2", "prefix": prefix, "max-keys": 1000}
    if after:
        query["start-after"] = after
    while True:
        tree = ET.fromstring(get("", query))
        yield from (e.text for e in tree.findall(".//s:Contents/s:Key", NS))
        token = tree.findtext("s:NextContinuationToken", namespaces=NS)
        if token is None:
            return
        query.pop("start-after", None)
        query["continuation-token"] = token


def timestamp(key):
    return int(pathlib.PurePosixPath(key).stem)


def save(path, contents):
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as tmp:
        temp = pathlib.Path(tmp.name)
        try:
            tmp.write(contents)
            tmp.close()
            temp.replace(path)
        finally:
            temp.unlink(missing_ok=True)


def prepare(sequence, offset, seconds, output):
    if not re.fullmatch(r"boreas-\d{4}-\d\d-\d\d-\d\d-\d\d", sequence):
        raise ValueError("invalid Boreas sequence")
    output.mkdir(parents=True, exist_ok=True)
    reference = sequence + "/camera/"
    start = timestamp(next(index(reference))) + int(offset * 1e6)
    end = start + int(seconds * 1e6)
    streams = {"camera": "png", "lidar": "bin", "radar": "png"}
    manifest = []
    jobs = []
    for stream, extension in streams.items():
        prefix = f"{sequence}/{stream}/"
        count = 0
        for key in index(prefix, f"{prefix}{start-1}.{extension}"):
            stamp = timestamp(key)
            if stamp >= end:
                break
            relative = f"{stream}/{pathlib.PurePosixPath(key).name}"
            jobs.append((key, output / relative))
            manifest.append((stamp, stream, relative))
            count += 1
        if not count:
            raise ValueError(f"no samples in {stream}")
    pose_key = f"{sequence}/applanix/lidar_poses.csv"
    poses = get(pose_key).decode().splitlines()
    save(output / "source/lidar_poses.csv", ("\n".join(poses) + "\n").encode())
    nstate = 0
    for row in csv.reader(poses[1:]):
        stamp = int(row[0])
        if not start <= stamp < end:
            continue
        x, y, z, vx, vy, vz, roll, pitch, yaw = map(float, row[1:10])
        values = x, y, z, math.sqrt(vx*vx + vy*vy + vz*vz), yaw
        if not all(map(math.isfinite, values)):
            raise ValueError("invalid vehicle state")
        path = f"state/{stamp}.bin"
        save(output / path, struct.pack("<5d", *values))
        manifest.append((stamp, "state", path))
        nstate += 1
    if not nstate:
        raise ValueError("no state entries")
    def download(job):
        key, path = job
        save(path, get(key))
    with concurrent.futures.ThreadPoolExecutor(max_workers=8) as pool:
        for n, _ in enumerate(pool.map(download, jobs), 1):
            if n % 20 == 0 or n == len(jobs):
                print(f"Downloaded {n}/{len(jobs)} real sensor objects", flush=True)
    counts = {name: sum(row[1] == name for row in manifest) for name in (*streams, "state")}
    metadata = {"dataset": "Boreas (UTIAS ASRL)", "sequence": sequence, "start_utc_us": start,
                "end_utc_us": end, "license": "CC BY 4.0", "source": BASE + "/" + sequence,
                "state": "post-processed Applanix lidar_poses.csv, pose and speed", "counts": counts}
    save(output / "source.json", (json.dumps(metadata, indent=2) + "\n").encode())
    save(output / "manifest.tsv", ("\n".join(f"{stamp}\t{stream}\t{path}" for stamp, stream, path in sorted(manifest))
                                     + "\n").encode())
    print(json.dumps(metadata, ensure_ascii=False))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=pathlib.Path)
    p.add_argument("--sequence", default=DEFAULT)
    p.add_argument("--offset", type=float, default=16)
    p.add_argument("--seconds", type=float, default=6)
    a = p.parse_args()
    if not 0 <= a.offset <= 1800 or not 1 <= a.seconds <= 60:
        p.error("use an offset of 0–1800 s and a duration of 1–60 s")
    prepare(a.sequence, a.offset, a.seconds, a.output)
