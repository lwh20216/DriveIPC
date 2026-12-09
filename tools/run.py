#!/usr/bin/env python3
"""Headless Linux supervisor. It owns RouDi and the children it starts."""
import argparse
import contextlib
import csv
import fcntl
import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import tempfile
import time
import uuid

ROOT = Path(__file__).resolve().parent.parent
RUN = True


def stop(*_):
    global RUN
    RUN = False


def finish(process, signum=signal.SIGTERM):
    if process.poll() is None:
        os.killpg(process.pid, signum)
    try:
        return process.wait(timeout=3)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGKILL)
        return process.wait(timeout=3)


def timestamp():
    return time.strftime("%Y%m%d-%H%M%S") + "-" + uuid.uuid4().hex[:8]


def atomic(path, contents):
    temp = path.with_name(path.name + ".partial")
    temp.write_text(contents)
    temp.replace(path)


def wait_for(predicate, timeout, failure, *, require_running=True):
    start = time.monotonic()
    while (RUN or not require_running) and time.monotonic() - start < timeout:
        if predicate():
            return
        time.sleep(0.04)
    raise RuntimeError(failure if RUN or not require_running else "stopped")


def read(path):
    return path.read_text(errors="replace") if path.exists() else ""


def restrict_cpus(count):
    available=sorted(os.sched_getaffinity(0))
    if not 0<=count<=len(available):
        raise ValueError(f"cpu-cores must be between 0 and {len(available)}")
    if count:
        available=available[:count]
        os.sched_setaffinity(0,available)
    return available


def redis_store(state, result=None):
    state.mkdir(parents=True, exist_ok=True)
    with (state / "lock").open("a+b") as guard:
        fcntl.flock(guard.fileno(), fcntl.LOCK_EX)
        with tempfile.TemporaryDirectory(prefix="drive-redis-") as tmp:
            addr = str(Path(tmp) / "redis.sock")
            redis = shutil.which("redis-server")
            cli = shutil.which("redis-cli")
            if not redis or not cli:
                raise RuntimeError("redis-server and redis-cli must be on PATH")
            logfile=state/"redis.log"
            with logfile.open("ab") as log:
                start=log.tell()
                process = subprocess.Popen([redis, "--port", "0", "--unixsocket", addr, "--unixsocketperm", "700",
                    "--dir", str(state.resolve()), "--appendonly", "yes", "--appendfsync", "always",
                    "--save", "", "--daemonize", "no"], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            try:
                def ready():
                    if process.poll() is not None:
                        raise RuntimeError("Redis exited; see " + str(state / "redis.log"))
                    with logfile.open("rb") as current:
                        current.seek(start)
                        return b"Ready to accept connections" in current.read()
                wait_for(ready, 10, "Redis startup timed out", require_running=False)
                command = [cli, "-s", addr, "--json"]
                if result is not None:
                    subprocess.run(command + ["LPUSH", "driveipc:history", json.dumps(result)], check=True,
                                   stdout=subprocess.DEVNULL, timeout=8)
                query = subprocess.check_output(command + ["LRANGE", "driveipc:history", "0", "49"], timeout=8)
                return [json.loads(item) for item in json.loads(query)]
            finally:
                finish(process)


def percentile(values, percent):
    if not values:
        return None
    return sorted(values)[max(0, math.ceil(percent * len(values)) - 1)]


def stats(run):
    rows = {}
    for path in sorted(run.glob("trace-*.tsv")):
        with path.open() as f:
            rows[path.stem[6:]] = list(csv.DictReader(f, delimiter="\t"))
    streams = {}
    published = {}
    holders = {}
    for process, entries in rows.items():
        for row in entries:
            event, stream, seq = row["event"], row["stream"], row["seq"]
            if event == "publish":
                published.setdefault(stream, {})[seq] = (row["segment"], row["offset"])
            if event == "take":
                holders.setdefault((stream, seq), []).append((process, row["segment"], row["offset"]))
    for process, entries in rows.items():
        grouped = {}
        for row in entries:
            if row["event"] == "take":
                grouped.setdefault(row["stream"], {})[row["seq"]] = row
        for stream, received in grouped.items():
            observations = [int(row["value"]) for row in received.values()]
            sent = len(published.get(stream, {}))
            nbytes = sum(int(row["bytes"]) for row in received.values())
            period = (max(int(row["ns"]) for row in received.values())
                      - min(int(row["ns"]) for row in received.values())) / 1e9
            streams[f"{process}/{stream}"] = {"received": len(received), "sent": sent,
                "missing_sequences": len(published.get(stream, {}).keys() - received.keys()),
                "bytes": nbytes, "MiB_s_over_receive_span": nbytes / (1024**2 * period) if period > 0 else None,
                "avg_ns": sum(observations) / len(observations), "p95_ns": percentile(observations, .95),
                "p99_ns": percentile(observations, .99), "max_ns": max(observations)}
    same = 0
    for (stream, seq), owners in holders.items():
        origin = published.get(stream, {}).get(seq)
        if origin and len(set(owner[0] for owner in owners)) > 1 and all(owner[1:] == origin for owner in owners):
            same += 1
    return {"streams": streams, "same_chunk_fanout_samples": same,
            "published": {stream: len(items) for stream, items in published.items()},
            "loan_failures": sum(x["event"] == "loan_failed" for group in rows.values() for x in group),
            "overflow_observations": sum(x["event"] == "overflow_observed" for group in rows.values() for x in group),
            "pool_recoveries": sum(x["event"] == "recovered" for group in rows.values() for x in group)}


def supervise(args, out):
    session = out.name.replace("-", "")[-20:]
    children = {}
    dynamic = None
    generation = 0
    action_log = out / "control.log"
    gate = out / "start"
    inspect_run = []
    archived = {}
    control = Path(args.control) if args.control else None
    def spawn(label, argv):
        with (out / f"{label}.log").open("wb") as log:
            process = subprocess.Popen([str(value) for value in argv], stdout=log, stderr=subprocess.STDOUT,
                                       start_new_session=True)
        children[label] = process
        return process
    def node(label, mode, *argv):
        return spawn(label, [args.bin / "driveipc", mode, "--session", session,
                            "--name", label, "--trace", out / f"trace-{label}.tsv", *argv])
    def terminate(label):
        if label in children:
            finish(children[label])
            children.pop(label)
    def ready(labels):
        for label in labels:
            code = children[label].poll()
            if code is not None:
                raise RuntimeError(f"{label} exited before publishing ({code}); see {label}.log")
        return all("READY " in read(out / f"{label}.log") for label in labels)
    def slow():
        nonlocal dynamic, generation
        if dynamic is None:
            generation += 1
            dynamic = f"dynamic-{generation}"
            node(dynamic, "consume", "--role", "slow", "--stream",
                 "stress" if args.scenario == "stress" else "lidar", "--queue", 2, "--delay-ms", args.delay_ms)
    def remove_dynamic(crash=False):
        nonlocal dynamic
        if dynamic is not None:
            if crash:
                finish(children.pop(dynamic), signal.SIGKILL)
            else:
                terminate(dynamic)
            dynamic = None
    def inspect_step(active=False):
        if active:
            for filename in ("ports.tsv", "queues.tsv", "processes.tsv", "maps.tsv", "system.tsv", "throughput.tsv", "discovery.tsv"):
                content = read(out / filename)
                if content and content != archived.get(filename):
                    archived[filename] = content
                    atomic(out / ("active-" + filename), content)
        pools = out / "pools.tsv"
        if pools.exists():
            content = read(pools)
            if not inspect_run or content != inspect_run[-1]:
                inspect_run.append(content)
        if control and control.exists():
            try:
                action = control.read_text().strip()
                control.unlink()
            except FileNotFoundError:
                return
            with action_log.open("a") as log:
                print(time.monotonic_ns(), action, file=log)
            if action == "join":
                slow()
            elif action == "leave":
                remove_dynamic()
            elif action == "crash":
                remove_dynamic(crash=True)
            elif action == "restart":
                remove_dynamic()
                slow()
    try:
        roudi = spawn("roudi", [args.roudi, "-c", ROOT / "config/roudi.toml"])
        (out / "roudi.pid").write_text(str(roudi.pid))
        wait_for(lambda: "RouDi is ready for clients" in read(out / "roudi.log") or
                 roudi.poll() is not None, 12, "RouDi did not become ready")
        if roudi.poll() is not None:
            raise RuntimeError("RouDi exited; see roudi.log")
        node("inspect", "inspect", "--output", out)
        if args.scenario == "pool":
            node("reserve", "reserve", "--bytes", 12 * 1024 * 1024)
            senders = ["reserve"]
        elif args.scenario == "stress":
            node("fast", "consume", "--role", "slow", "--stream", "stress", "--queue", args.queue, "--qos", args.qos)
            node("slow", "consume", "--role", "slow", "--stream", "stress", "--queue", args.queue,
                 "--delay-ms", args.delay_ms, "--qos", args.qos)
            senders = []
            for index in range(args.producers):
                label = f"stress-{index+1}"
                senders.append(label)
                node(label, "stress", "--gate", gate, "--bytes", args.bytes, "--hz", args.hz,
                     "--count", args.samples, "--seq-base", index * args.samples, "--qos", args.qos)
            wait_for(lambda: ready(["fast", "slow", *senders]),
                     12, "stress topology did not connect")
        else:
            consumers = ("vision", "cloud", "radar", "fusion", "planning", "monitor", "record", "scene")
            outputs = {"record": "capture.drive", "scene": "scene.json"}
            for label in consumers:
                switch = ("--output", out / outputs[label]) if label in outputs else ()
                if label == "record":
                    switch += ("--state-queue", args.record_state_queue)
                node(label, "consume", "--role", label, "--queue", args.queue, "--qos", args.qos, *switch)
            senders = ["pub-" + sensor for sensor in ("camera", "lidar", "radar", "state")]
            for label in senders:
                node(label, "publish", "--stream", label[4:], "--manifest", args.manifest,
                     "--gate", gate, "--loops", args.loops, "--qos", args.qos)
            wait_for(lambda: ready([*consumers, *senders]),
                     13, "real-world topology did not connect")
        atomic(gate, str(time.monotonic_ns() + 500_000_000))
        print("Publishing", out, flush=True)
        while RUN and any(children[n].poll() is None for n in senders):
            inspect_step(active=all(children[n].poll() is None for n in senders))
            unexpected = set(child.pid for name, child in children.items() if name != "roudi")
            for line in read(out / "roudi.log").splitlines():
                if "not responding" in line and any(f"-{pid} not responding" in line for pid in unexpected):
                    raise RuntimeError("RouDi removed an active runtime after a missed heartbeat; see roudi.log")
            for name, child in children.items():
                code = child.poll()
                if code is not None and (name not in senders or code != 0):
                    raise RuntimeError(f"{name} exited prematurely ({code}); see {name}.log")
            time.sleep(.06)
        if RUN and any(children[n].poll() != 0 for n in senders):
            raise RuntimeError("producer failed; see process logs")
        if RUN:
            for _ in range(12):
                inspect_step()
                for name, child in children.items():
                    if name not in senders and child.poll() is not None:
                        raise RuntimeError(f"{name} exited while draining; see {name}.log")
                if not RUN:
                    break
                time.sleep(.08)
        return "passed" if RUN else "stopped"
    finally:
        for label in reversed(list(children)):
            terminate(label)
        (out / "pool-history.tsv").write_text("".join(inspect_run))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--bin", type=Path, default=ROOT / "build")
    p.add_argument("--roudi", default=os.getenv("ROUDI", shutil.which("iox-roudi") or "iox-roudi"))
    default_manifest = ROOT / "data/truckscenes/city-mixed/manifest.tsv"
    if not default_manifest.is_file():
        default_manifest = ROOT / "data/truckscenes/manifest.tsv"
    p.add_argument("--manifest", type=Path, default=default_manifest)
    p.add_argument("--output", type=Path)
    p.add_argument("--control", type=Path)
    p.add_argument("--redis", type=Path)
    p.add_argument("--history", action="store_true")
    p.add_argument("--scenario", choices=("replay", "stress", "pool"), default="replay")
    p.add_argument("--loops", type=int, default=1)
    p.add_argument("--queue", type=int, default=8)
    p.add_argument("--record-state-queue", type=int, default=64,
                   help="replay recorder's separate vehicle-state FIFO (1–64)")
    p.add_argument("--qos", choices=("drop", "block"), default="drop")
    p.add_argument("--delay-ms", type=int, default=40)
    p.add_argument("--bytes", type=int, default=1024 * 1024)
    p.add_argument("--hz", type=int, default=70)
    p.add_argument("--samples", type=int, default=300)
    p.add_argument("--producers", type=int, choices=range(1, 5), default=1)
    a = p.parse_args()
    if a.history:
        if not a.redis: p.error("--history requires --redis")
        print(json.dumps(redis_store(a.redis)))
        return
    if not 1 <= a.record_state_queue <= 64:
        p.error("--record-state-queue must be between 1 and 64")
    a.bin = a.bin.resolve()
    a.manifest = a.manifest.resolve()
    out = (a.output or ROOT / "runs" / timestamp()).resolve()
    out.mkdir(parents=True, exist_ok=True)
    if any(out.iterdir()):
        p.error("output directory must be empty")
    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    print("Output", out, flush=True)
    result = {"scenario": a.scenario, "directory": str(out), "id": out.name,
              "config": {k: str(v) if isinstance(v, Path) else v for k, v in vars(a).items()}}
    with (Path(tempfile.gettempdir()) / f"driveipc-{os.getuid()}.lock").open("a+") as lock:
        try:
            fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
            result["status"] = supervise(a, out)
        except (OSError, RuntimeError) as exc:
            result.update(status="failed" if RUN else "stopped", detail=str(exc))
    result.update(stats(out))
    if result["status"] == "passed" and a.scenario == "replay":
        raw = {"camera", "lidar", "radar", "state"}
        missing = any(result["streams"].get("record/" + stream, {}).get("missing_sequences", 1) for stream in raw)
        scene = json.loads(read(out / "scene.json") or "{}").get("streams", {})
        if missing or result["loan_failures"] or not {"vision","cloud","radar_summary","pose","decision"} <= set(scene):
            result["status"] = "degraded"
    atomic(out / "result.json", json.dumps(result, indent=2) + "\n")
    if a.redis:
        redis_store(a.redis, result)
    print(json.dumps({k: v for k, v in result.items() if k != "streams"}), flush=True)
    if result["status"] == "failed":
        raise SystemExit(1)


if __name__ == "__main__":
    main()
