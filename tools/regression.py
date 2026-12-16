#!/usr/bin/env python3
"""Replay the same capture twice and compare the raw input and six business topics."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import signal
import subprocess
import sys
import time

from capture import fingerprint_capture
import run

EXPECTED = {
    "vision": ("vision", "camera"),
    "cloud": ("cloud", "lidar"),
    "radar_summary": ("radar", "radar"),
    "pose": ("vehicle", "state"),
    "tracks": ("fusion", "lidar"),
    "decision": ("planning", "lidar"),
}


def digest(value):
    return hashlib.sha256(json.dumps(value, separators=(",", ":")).encode()).hexdigest()


def algorithm_rows(directory, counts):
    outputs = {}
    for stream, (role, source) in EXPECTED.items():
        with (directory/f"trace-{role}.tsv").open() as file:
            outputs[stream] = sorted(
                [int(row["seq"]), int(row["utc_us"]), int(row["bytes"]), int(row["value"])]
                for row in csv.DictReader(file, delimiter="\t")
                if row["event"] == "algorithm_crc" and row["stream"] == stream)
        if len(outputs[stream]) != counts[source]:
            raise ValueError(f"{stream}: expected {counts[source]} outputs, got {len(outputs[stream])}")
    return outputs


def difference(first, second):
    for stream, known in first.items():
        current = second.get(stream, [])
        if known == current:
            continue
        for i, (a, b) in enumerate(zip(known, current)):
            if a != b:
                return f"{stream}: first changed row {i+1}, sequence {a[0]} → {b[0]}"
        return f"{stream}: output count {len(known)} → {len(current)}"
    return "" if first.keys() == second.keys() else "topic set changed"


def replay(args, out, timeout):
    command = [sys.executable, str(run.ROOT/"tools/run.py"), "--capture", str(args.capture),
               "--bin", str(args.bin), "--roudi", args.roudi,
               "--output", str(out), "--speed", str(args.speed), "--qos", "block",
               "--queue", "16", "--confidence", str(args.confidence), "--vision-threads", str(args.vision_threads)]
    for arg in ("model", "calibration"):
        value = getattr(args,arg)
        if value:
            command.extend([f"--{arg}",str(value)])
    logpath = out.parent/(out.name+".log")
    with logpath.open("w") as log:
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        run.wait_for(lambda: process.poll() is not None, timeout, "recording regression timed out")
        if process.returncode:
            raise ValueError(f"{out.name} failed; see {logpath}")
    finally:
        run.finish(process)
    result = json.loads((out/"result.json").read_text())
    if result["status"] != "passed" or result["overflow_observations"] or result["perception"]["sync_deadline_frames"]:
        raise ValueError(f"{out.name} lost data or missed synchronization; see {out/'result.json'}")
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--capture", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--bin", type=Path, default=run.ROOT/"build")
    parser.add_argument("--roudi")
    parser.add_argument("--baseline", type=Path, help="semantic.json from a previous validated run")
    parser.add_argument("--calibration", type=Path)
    parser.add_argument("--model")
    parser.add_argument("--vision-threads", type=int, default=2)
    parser.add_argument("--confidence", type=float, default=.35)
    parser.add_argument("--speed", type=float, default=.8)
    parser.add_argument("--redis", type=Path)
    parser.add_argument("--keep-captures", action="store_true")
    args = parser.parse_args()
    args.roudi = args.roudi or run.roudi_for(args.bin)
    args.capture, args.output, args.bin = args.capture.resolve(),args.output.resolve(),args.bin.resolve()
    args.output.mkdir(parents=True, exist_ok=True)
    if any(args.output.iterdir()):
        parser.error("output directory must be empty")
    if not .1 <= args.speed <= 4:
        parser.error("speed must be 0.1–4")
    signal.signal(signal.SIGTERM, run.stop)
    signal.signal(signal.SIGINT, run.stop)
    output = args.output
    summary = {"id": output.name, "directory": str(output), "scenario": "regression",
               "config": {key: str(v) if isinstance(v,Path) else v for key,v in vars(args).items()}, "rounds": []}
    try:
        magic, calibration, original = fingerprint_capture(args.capture)
        counts = {stream: len(frames) for stream,frames in original.items()}
        if not all(counts.values()):
            raise ValueError("regression requires all four raw sensor streams")
        start = min(frames[0][1] for frames in original.values())
        end = max(row[1] for frames in original.values() for row in frames)
        expected_calibration = args.calibration.read_bytes() if args.calibration else calibration
        canonical = None
        for number in (1,2):
            if not run.RUN:
                raise RuntimeError("stopped")
            out = output/f"round-{number}"
            print(f"Regression round {number}/2", flush=True)
            live = replay(args,out,(end-start)/1e6/args.speed + 45)
            _, embedded, raw = fingerprint_capture(out/"capture.drive")
            # Pre-V3.1 loops used repeating UTC; the reader normalizes old loop boundaries.
            legacy_wrap = magic == b"DRVLOG01" and any(any(b[1]<a[1] for a,b in zip(frames,frames[1:]))
                                                        for frames in original.values())
            comparable = lambda f: {stream: [r[:1]+r[2:] for r in rows] for stream,rows in f.items()} if legacy_wrap else f
            if comparable(raw) != comparable(original) or embedded != expected_calibration:
                raise ValueError("recorded output differs from capture input")
            topics = algorithm_rows(out,counts)
            current = {"raw": digest(raw), "calibration": hashlib.sha256(embedded).hexdigest(), "topics": topics}
            if canonical is None:
                canonical = current
                run.atomic(output/"semantic.json",json.dumps(current,indent=2)+"\n")
            elif canonical != current:
                if args.keep_captures:
                    run.atomic(output/"round-2-semantic.json", json.dumps(current,indent=2)+"\n")
                raise ValueError(difference(canonical["topics"], topics) or "raw timeline changed across runs")
            summary["rounds"].append({"index": number, "raw_counts": counts, "perception": live["perception"],
                                      "topic_counts": {stream: len(rows) for stream,rows in topics.items()}})
            if not args.keep_captures:
                (out/"capture.drive").unlink()
        if args.baseline:
            baseline = json.loads(args.baseline.read_text())
            changed = difference(baseline["topics"],canonical["topics"])
            if baseline["raw"] != canonical["raw"] or baseline["calibration"] != canonical["calibration"] or changed:
                raise ValueError(changed or "baseline raw input or calibration differs")
        summary.update(status="passed", raw_signature=canonical["raw"], topics={
            stream: {"samples": len(rows), "sha256": digest(rows)} for stream,rows in canonical["topics"].items()})
    except (OSError, RuntimeError, ValueError, KeyError) as error:
        summary.update(status="failed" if run.RUN else "stopped", detail=str(error))
    run.atomic(output/"result.json",json.dumps(summary,indent=2)+"\n")
    if args.redis:
        run.redis_store(args.redis,summary)
    print(json.dumps(summary),flush=True)
    if summary["status"] == "failed":
        raise SystemExit(1)


if __name__ == "__main__":
    main()
