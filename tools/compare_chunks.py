#!/usr/bin/env python3
"""Alternate two drive-chunk-bench binaries and save the raw per-message measurements."""
import argparse
import csv
from pathlib import Path
from statistics import median
import subprocess


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("baseline", type=Path)
    parser.add_argument("candidate", type=Path)
    parser.add_argument("--rounds", type=int, default=10)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    binaries = {"upstream": args.baseline.resolve(), "modified": args.candidate.resolve()}
    if args.rounds < 1 or binaries["upstream"].samefile(binaries["modified"]):
        parser.error("provide two different binaries and at least one round")

    samples = {}
    cases = None
    with args.output.open("x", newline="") as out:
        writer = csv.writer(out, lineterminator="\n")
        writer.writerow(["round", "variant", "readers", "history", "iterations", "ns_per_message"])
        for i in range(args.rounds):
            for name in (reversed(binaries) if i % 2 else binaries):
                data = subprocess.check_output([binaries[name]], text=True, timeout=90)
                seen = set()
                for row in csv.DictReader(data.splitlines()):
                    case = tuple(int(row[key]) for key in ("readers", "history", "iterations"))
                    ns = float(row["ns_per_message"])
                    if case in seen or not 0 < ns < float("inf"):
                        raise ValueError(f"invalid measurement: {row}")
                    seen.add(case)
                    samples.setdefault(case, {}).setdefault(name, []).append(ns)
                    writer.writerow([i + 1, name, *case, ns])
                if not seen or (cases is not None and seen != cases):
                    raise ValueError("benchmark configurations differ")
                cases = seen

    print("readers history  upstream_ns  modified_ns  reduction")
    for (readers, history, _), values in samples.items():
        before, after = median(values["upstream"]), median(values["modified"])
        print(f"{readers:7} {history:7} {before:12.1f} {after:12.1f} {1-after/before:9.1%}")


if __name__ == "__main__":
    main()
