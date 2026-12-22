"""Paired 1x Boreas replays. Only LiDAR files receive cache eviction hints."""
import argparse
from bisect import bisect_left
from collections import Counter, defaultdict
from math import ceil
from statistics import mean
import json
import os
from pathlib import Path
import subprocess
import sys

from run import ROOT, percentile, trace_rows

MANIFEST = ROOT / "data/boreas/boreas-2024-12-04-14-44/manifest.tsv"
INDEXED_CASES = ("warm-strict-off", "warm-batch-off", "warm-indexed-off")
CASES = ("warm-strict-off", "warm-adaptive-off", "warm-strict-on", "cold-strict-off", "cold-strict-on")


def prepare(seconds, cold, manifest=None):
    manifest = manifest or MANIFEST
    seen = set()
    with manifest.open() as f:
        start = int(f.readline().split()[0])
        f.seek(0)
        for line in f:
            stamp, stream, path, *_ = line.split()
            if int(stamp)-start >= seconds*1_000_000:
                break
            if path in seen:
                continue
            seen.add(path)
            with (manifest.parent/path).open("rb") as data:
                if cold and stream == "lidar":
                    os.posix_fadvise(data.fileno(), 0, 0, os.POSIX_FADV_DONTNEED)
                else:
                    data.read()


def replay(root, seconds, repeats, manifest, cases):
    root.mkdir(parents=True, exist_ok=False)
    for i in range(repeats):
        for case in (reversed(cases) if i % 2 else cases):
            cache, sync, prefetch = case.split("-")
            batch = 8 if sync in ("batch", "indexed") else 1
            if sync == "batch":
                sync = "strict"
            out = root/f"{case}-{i+1}"
            print(out, file=sys.stderr, flush=True)
            prepare(seconds, cache == "cold", manifest)
            with out.with_suffix(".log").open("w") as log:
                subprocess.run([sys.executable, str(ROOT/"tools/run.py"), "--manifest", str(manifest), "--batch", str(batch),
                                "--duration", str(seconds), "--speed", "1", "--no-record",
                                "--sync", sync, "--prefetch", prefetch, "--output", str(out)],
                               stdout=log, stderr=subprocess.STDOUT, check=True, timeout=seconds+60)
            result = json.loads((out/"result.json").read_text())
            if result["status"] != "passed":
                raise RuntimeError(f"inspect {out/'result.json'}")


def collect(folder, samples, counts):
    result = json.loads((folder/"result.json").read_text())
    if result["status"] != "passed":
        raise RuntimeError(f"failed run, inspect {folder/'result.json'}")
    counts.update({k:v for k,v in result["perception"].items() if not k.endswith("_ns")})
    counts["missing"] += sum(result["delivery_gaps"].values())
    counts["audit_errors"] += result["chunk_audit"]["mismatches"]
    counts["loan_failures"] += result["loan_failures"]

    def rows(role):
        return trace_rows(folder/f"trace-{role}.tsv")

    def index(role, event, field="value"):
        return {r["seq"]: int(r[field]) for r in rows(role) if r["event"] == event}

    lidar = [r for r in rows("pub-lidar") if r["event"] == "publish"]
    for a, b in zip(lidar, lidar[1:]):
        period = int(b["ns"])-int(a["ns"])
        expected = (int(b["utc_us"])-int(a["utc_us"]))*1000
        samples["jitter"].append(abs(period-expected))
    for key in ("read_ns", "read_block_ns", "peak_rss_kib"):
        samples[key].extend(index("pub-lidar", key).values())
    for row in trace_rows(folder/"resources.tsv"):
        if (int(lidar[0]["ns"]) <= int(row["monotonic_ns"]) <= int(lidar[-1]["ns"])
                and int(row["processes"]) == 14):  # replay without recorder, including inspect and RouDi
            samples["cpu"].append(float(row["cpu_pct"]))

    # Reconstruct the ordered sensor watermarks seen by fusion. A wait for
    # both streams counts once. Only charge pose after the other gates open.
    stamps, times, eos = defaultdict(list), defaultdict(list), {}
    combine, cost, radar, cloud_take = {}, {}, {}, {}
    used_radar = set()
    for r in rows("fusion"):
        event, topic, seq = r["event"], r["stream"], r["seq"]
        if event == "take":
            if topic == "cloud":
                cloud_take[seq] = int(r["ns"])
            stamps[topic].append(int(r["utc_us"]))
            times[topic].append(int(r["ns"]))
        elif event == "end_take":
            eos[topic] = int(r["ns"])
        elif event == "combine_start_ns":
            combine[seq] = int(r["value"])
        elif event == "combine_ns":
            cost[seq] = int(r["value"])
        elif event == "radar_age_ms":
            radar[seq] = int(r["utc_us"])
            if radar[seq] in used_radar:
                samples["repeated_ms"].append(float(r["extra"]))
            used_radar.add(radar[seq])
            if int(r["value"]) & 128:
                samples["reuse_ms"].append(float(r["extra"]))
    cloud = index("cloud", "take")
    planning = index("planning", "take")
    samples["tracks_to_rule"].extend(planning.values())
    cloud_pub = index("cloud", "publish", "ns")
    decisions = index("planning", "publish", "ns")
    inference = index("vision", "inference_ns")
    starts = index("vision", "inference_start_ns")
    intervals = sorted((start, start+inference[k]) for k, start in starts.items())
    ends = [b for _, b in intervals]
    for row in lidar:
        seq, utc, sent = row["seq"], int(row["utc_us"]), int(row["ns"])
        begin, end = cloud_take[seq], combine[seq]
        latency = decisions[seq]-sent
        samples["latency"].append(latency)
        if result["config"]["sync"] != "strict":
            continue

        def ready(topic, target):
            pos = bisect_left(stamps[topic], target)
            arrival = times[topic][pos] if pos < len(times[topic]) else eos[topic]
            return min(end, max(begin, arrival))

        cam, scan = ready("vision", utc), ready("radar_summary", utc)
        cameras = stamps["vision"]
        i = bisect_left(cameras, utc)
        candidates = cameras[max(0,i-1):i+1]
        camera = min(candidates, key=lambda stamp: abs(stamp-utc))
        target = max(utc, radar.get(seq, 0), camera if abs(camera-utc) <= 70000 else 0)
        pose = max(0, ready("pose", target)-max(cam,scan))
        queue = cloud[seq]+begin-cloud_pub[seq]+planning[seq]
        parts = dict(both=min(cam,scan)-begin, radar_only=max(0,scan-cam), camera_only=max(0,cam-scan),
                     pose_only=pose, combine=cost[seq], pub_to_take=queue)
        parts["other"] = latency-sum(parts.values())
        # Intersection, not an additional component of end-to-end latency.
        inference_wait = 0
        for j in range(bisect_left(ends,begin),len(intervals)):
            a,b = intervals[j]
            if a >= cam:
                break
            inference_wait += max(0,min(cam,b)-max(begin,a))
        parts["inference_in_camera_wait"] = inference_wait
        samples["breakdown"].append((latency, parts))

    return [(r["seq"],r["utc_us"],r["bytes"],r["crc32"]) for topic in ("lidar","camera","radar","state")
            for r in rows("pub-"+topic) if r["event"] == "publish"]


def summarize(root, cases):
    reference = outputs = None
    summary = {}
    for case in cases:
        samples, counts = defaultdict(list), Counter()
        runs = sorted(p for p in root.glob(case+"-*") if p.is_dir())
        if not runs:
            raise ValueError(f"missing runs for {case}")
        for folder in runs:
            signature = collect(folder, samples, counts)
            if reference is None:
                reference = signature
            if signature != reference:
                raise ValueError(f"raw input mismatch in {folder}")
            if cases == INDEXED_CASES:
                current = [(r["stream"],r["seq"],r["utc_us"],r["bytes"],r["crc32"])
                           for node in ("vision","cloud","radar","vehicle","fusion","planning")
                           for r in trace_rows(folder/f"trace-{node}.tsv") if r["event"]=="publish"]
                if outputs is None:
                    outputs = current
                if current != outputs:
                    raise ValueError(f"business output mismatch in {folder}")

        def quantiles(key, scale=1e6):
            return [round(percentile(samples[key], q)/scale, 4) for q in (.5,.95,.99,1)] if samples[key] else []

        frames = len(samples["latency"])
        metrics = {k: quantiles(k) for k in ("latency","tracks_to_rule","read_ns","read_block_ns","jitter")}
        if outputs is not None:
            metrics["verified_outputs_per_run"] = len(outputs)
        metrics.update(repeats=len(runs), frames=frames, reuse_age_ms=quantiles("reuse_ms",1),
                       peak_rss_mib=max(samples["peak_rss_kib"])/1024,
                       cpu_mean_pct=round(mean(samples["cpu"]),2),
                       repeated_scans=len(samples["repeated_ms"]), repeated_age_ms=quantiles("repeated_ms",1),
                       temporal_match_pct={k:round(100*counts[k+"_frames"]/frames,2) for k in ("camera","radar","pose")},
                       counts=counts)
        if samples["breakdown"]:
            ordered = sorted(samples["breakdown"], key=lambda pair: pair[0])
            metrics["p95_frame_ms"] = {k:round(v/1e6,5) for k,v in ordered[ceil(.95*frames)-1][1].items()}
            metrics["mean_ms"] = {k:round(mean(parts[k] for _,parts in ordered)/1e6,5)
                                  for k in ordered[0][1]}
        summary[case] = metrics
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--seconds", type=int, default=30)
    parser.add_argument("--repeats", type=int, default=2)
    parser.add_argument("--indexed", action="store_true", help="compare strict single, strict batch and indexed batch; verify six output CRC streams")
    parser.add_argument("--manifest", type=Path, default=MANIFEST)
    parser.add_argument("--summarize", action="store_true", help="read existing runs only")
    args = parser.parse_args()
    if args.seconds < 1 or args.repeats < 1:
        parser.error("seconds and repeats must be positive")
    cases = INDEXED_CASES if args.indexed else CASES
    if not args.summarize:
        replay(args.output, args.seconds, args.repeats, args.manifest, cases)
    summarize(args.output, cases)
