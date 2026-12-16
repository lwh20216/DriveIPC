#!/usr/bin/env python3
"""Run identical paced benchmarks for four Linux transports."""
import argparse
import csv
import fcntl
import json
import os
from pathlib import Path
import platform
import random
import signal
import subprocess
import tempfile
from run import ROOT, atomic, finish, read, redis_store, restrict_cpus, stop, timestamp, wait_for
import run


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--bin", type=Path, default=ROOT / "build")
    p.add_argument("--roudi")
    p.add_argument("--output", type=Path)
    p.add_argument("--redis", type=Path)
    p.add_argument("--bytes", type=int, default=1048576)
    p.add_argument("--hz", type=int, default=100)
    length = p.add_mutually_exclusive_group()
    length.add_argument("--samples", type=int, default=80)
    length.add_argument("--seconds", type=int, help="target send window in seconds (samples = hz × seconds)")
    p.add_argument("--warmup", type=int, default=10, help="untimed sends before each run")
    p.add_argument("--consumers", type=int, default=2)
    p.add_argument("--delay-ms", type=int, default=0)
    p.add_argument("--repeat", type=int, default=2)
    inputs=p.add_mutually_exclusive_group()
    inputs.add_argument("--payload", type=Path)
    inputs.add_argument("--manifest", type=Path, help="benchmark the same recorded sequence on all four transports")
    inputs.add_argument("--capture", type=Path, help="benchmark a sensor stream from capture.drive")
    p.add_argument("--stream",choices=("camera","lidar","radar","state"),default="lidar")
    p.add_argument("--cpu-cores",type=int,default=0,help="restrict the experiment and RouDi to N allowed CPUs")
    a = p.parse_args()
    if a.seconds is not None:
        a.samples = a.seconds * a.hz
    if not (2 <= a.samples <= 50000 and 1 <= a.hz <= 50000 and 0 <= a.warmup <= 10000):
        p.error("need 2–50000 measured sends, 1–50000 Hz, 0–10000 warmup sends")
    a.roudi = a.roudi or run.roudi_for(a.bin)
    if not 1 <= a.repeat <= 20:
        p.error("repeat must be 1–20")
    try:
        cpus=restrict_cpus(a.cpu_cores)
    except (OSError,ValueError) as error:
        p.error(str(error))
    if a.capture: a.capture = a.capture.resolve()
    if a.manifest: a.manifest = a.manifest.resolve()
    source = ["--capture", str(a.capture)] if a.capture else ["--manifest", str(a.manifest)] if a.manifest else []
    out = (a.output or ROOT / "runs" / ("bench-" + timestamp())).resolve()
    out.mkdir(parents=True, exist_ok=True)
    if any(out.iterdir()):
        p.error("output directory must be empty")
    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    results = []
    result = {"id": out.name, "scenario": "bench", "directory": str(out), "runs": results,
              "status":"running", "cpu_affinity":cpus,
              "environment": {"kernel": platform.release(), "arch": platform.machine(),
                              "cpu": next((line.split(":",1)[1].strip() for line in read(Path("/proc/cpuinfo")).splitlines()
                                           if line.startswith("model name") and ":" in line), platform.processor())},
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
                                "--warmup", str(a.warmup), "--roudi-pid", str(roudi.pid if method == "iceoryx" else 0),
                                "--consumers", str(a.consumers), "--delay-ms", str(a.delay_ms)]
                        if a.payload:
                            args.extend(["--payload", str(a.payload.resolve())])
                        if source:
                            args.extend([*source,"--stream",a.stream])
                        print(f"Running {rep+1}/{a.repeat}: {method}", flush=True)
                        with log.open("w") as file:
                            process = subprocess.Popen(args, stdout=file, stderr=subprocess.STDOUT,
                                                       start_new_session=True)
                        try:
                            timeout = 45 + (a.samples+a.warmup) * (1/a.hz + a.delay_ms/1000 + .05)
                            wait_for(lambda: process.poll() is not None, timeout, f"{method} timed out")
                        finally:
                            finish(process)
                        if process.returncode != 0:
                            raise RuntimeError(f"{method} failed; see {log}")
                        record = json.loads(next(line for line in read(log).splitlines() if line.startswith('{"method"')))
                        if record["deliveries"] != a.samples*a.consumers:
                            raise RuntimeError("benchmark did not receive all scheduled messages")
                        if results and any(record[k]!=results[0][k] for k in ("payload_signature","delivered_bytes","target_window_ns")):
                            raise RuntimeError("benchmark transports did not process the same payload sequence")
                        record["repeat"] = rep + 1
                        results.append(record)
                        atomic(out/"result.json",json.dumps(result,indent=2)+"\n")
            finally:
                finish(roudi)
            result["status"] = "passed"
        except (RuntimeError, OSError, ValueError, StopIteration) as exc:
            result.update(status="failed" if run.RUN else "stopped", detail=str(exc))
    atomic(out/"result.json",json.dumps(result,indent=2)+"\n")
    if results:
        with (out/"comparison.csv").open("w",newline="") as output:
            csv_writer=csv.DictWriter(output,fieldnames=list(results[0]),lineterminator="\n")
            csv_writer.writeheader()
            csv_writer.writerows(results)
    if a.redis:
        redis_store(a.redis, result)
    print(json.dumps(result), flush=True)
    if result["status"] == "failed":
        raise SystemExit(1)


if __name__ == "__main__":
    main()
