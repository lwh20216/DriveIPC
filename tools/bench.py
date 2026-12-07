#!/usr/bin/env python3
"""Run identical paced benchmarks for four Linux transports."""
import argparse
import fcntl
import json
import os
from pathlib import Path
import random
import signal
import subprocess
import tempfile
from run import ROOT, finish, read, redis_store, stop, timestamp, wait_for
import run


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--bin", type=Path, default=ROOT / "build")
    p.add_argument("--roudi", default=os.getenv("ROUDI", "iox-roudi"))
    p.add_argument("--output", type=Path)
    p.add_argument("--redis", type=Path)
    p.add_argument("--bytes", type=int, default=1048576)
    p.add_argument("--hz", type=int, default=100)
    p.add_argument("--samples", type=int, default=80)
    p.add_argument("--consumers", type=int, default=2)
    p.add_argument("--delay-ms", type=int, default=0)
    p.add_argument("--repeat", type=int, default=2)
    p.add_argument("--payload", type=Path)
    a = p.parse_args()
    if not 1 <= a.repeat <= 20:
        p.error("repeat must be 1–20")
    out = (a.output or ROOT / "runs" / ("bench-" + timestamp())).resolve()
    out.mkdir(parents=True, exist_ok=True)
    if any(out.iterdir()):
        p.error("output directory must be empty")
    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    results = []
    result = {"id": out.name, "scenario": "bench", "directory": str(out), "runs": results,
              "config": {key: str(value) if isinstance(value, Path) else value for key, value in vars(a).items()}}
    rng = random.Random(18)
    methods = ["pipe", "uds", "shm", "iceoryx"]
    lockpath = Path(tempfile.gettempdir()) / f"driveipc-{os.getuid()}.lock"
    with lockpath.open("a+") as lock:
        try:
            fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
            with (out / "roudi.log").open("w") as log:
                roudi = subprocess.Popen([a.roudi, "-c", str(ROOT / "config/roudi.toml")], stdout=log,
                                         stderr=subprocess.STDOUT, start_new_session=True)
            try:
                wait_for(lambda: "RouDi is ready for clients" in read(out / "roudi.log")
                         or roudi.poll() is not None, 12, "RouDi startup timeout")
                if roudi.poll() is not None:
                    raise RuntimeError("RouDi exited")
                for rep in range(a.repeat):
                    rng.shuffle(methods)
                    for method in methods:
                        if not run.RUN:
                            raise RuntimeError("stopped")
                        log = out / f"{rep}-{method}.log"
                        args = [str((a.bin / "drive-bench").resolve()), method,
                                "--bytes", str(a.bytes), "--hz", str(a.hz), "--samples", str(a.samples),
                                "--consumers", str(a.consumers), "--delay-ms", str(a.delay_ms)]
                        if a.payload:
                            args.extend(["--payload", str(a.payload.resolve())])
                        print(f"Running {rep+1}/{a.repeat}: {method}", flush=True)
                        with log.open("w") as file:
                            process = subprocess.Popen(args, stdout=file, stderr=subprocess.STDOUT,
                                                       start_new_session=True)
                        try:
                            wait_for(lambda: process.poll() is not None, 240, f"{method} timed out")
                        finally:
                            finish(process)
                        if process.returncode != 0:
                            raise RuntimeError(f"{method} failed; see {log}")
                        record = json.loads(next(line for line in read(log).splitlines() if line.startswith('{"method"')))
                        record["repeat"] = rep + 1
                        results.append(record)
            finally:
                finish(roudi)
            result["status"] = "passed"
        except (RuntimeError, OSError, ValueError, StopIteration) as exc:
            result.update(status="failed" if run.RUN else "stopped", detail=str(exc))
    (out / "result.json").write_text(json.dumps(result, indent=2) + "\n")
    if a.redis:
        redis_store(a.redis, result)
    print(json.dumps(result), flush=True)
    if result["status"] == "failed":
        raise SystemExit(1)


if __name__ == "__main__":
    main()
