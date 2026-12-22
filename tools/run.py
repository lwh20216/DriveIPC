#!/usr/bin/env python3
"""Headless Linux supervisor. It owns RouDi and the children it starts."""
import argparse
from contextlib import suppress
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


def roudi_for(binary_dir):
    if os.getenv("ROUDI"):
        return os.environ["ROUDI"]
    if os.getenv("ICEORYX_PREFIX"):
        return str(Path(os.environ["ICEORYX_PREFIX"]) / "bin/iox-roudi")
    selected = binary_dir / "roudi-path.txt"
    if selected.is_file():
        return selected.read_text().strip()
    return shutil.which("iox-roudi") or str(ROOT / "build-deps/prefix/bin/iox-roudi")


def stop(*_):
    global RUN
    RUN = False


def finish(process, signum=signal.SIGTERM):
    if process.poll() is None:
        with suppress(ProcessLookupError):
            os.killpg(process.pid, signum)
    try:
        return process.wait(timeout=3)
    except subprocess.TimeoutExpired:
        with suppress(ProcessLookupError):
            os.killpg(process.pid, signal.SIGKILL)
        return process.wait(timeout=3)


def timestamp():
    return time.strftime("%Y%m%d-%H%M%S") + "-" + uuid.uuid4().hex[:8]


def atomic(path, contents):
    temp = path.with_name(path.name + ".partial")
    temp.write_text(contents)
    temp.replace(path)


class PlaybackClock:
    def __init__(self, args, directory):
        source = ("--capture", args.capture) if args.capture else ("--manifest", args.manifest)
        info = subprocess.run([str(args.bin/"driveipc"), "source-info", *map(str,source)],
                              text=True, capture_output=True, timeout=30)
        if info.returncode:
            raise RuntimeError(info.stderr.strip() or "could not index replay source")
        bounds = json.loads(info.stdout)
        self.first = bounds["first_us"]
        self.start = self.first+round(args.start*1e6)
        self.end = bounds["last_us"]
        if self.start>self.end:
            raise RuntimeError("seek position is beyond the source range")
        if args.duration:
            self.end = min(self.end,self.start+args.duration*1000000)
        self.period = self.end-self.start+750000
        self.cycles = 0 if args.repeat else args.loops
        self.anchor = 0
        self.media = 0
        self.rate = round(args.speed*1000)
        self.paused = args.paused
        self.path = directory/"playback.tsv"

    def publish(self):
        atomic(self.path, "\t".join(map(str,(self.anchor,self.media,self.rate,int(self.paused),self.first,
                                                  self.start,self.end,self.period,self.cycles)))+"\n")

    def configure(self, command):
        if command in ("pause","resume"):
            rate = self.rate
            pause = command=="pause"
        elif command.startswith("speed "):
            try:
                speed = float(command.split()[1])
                if not 0.1 <= speed <= 4: return
                rate = round(speed*1000)
            except (IndexError, ValueError, OverflowError):
                return
            pause = self.paused
        else:
            return
        now = time.monotonic_ns()
        if not self.paused:
            self.media += max(0,now-self.anchor)*self.rate//1000000
        self.anchor = max(now,self.anchor)
        self.rate, self.paused = rate,pause
        self.publish()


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


def trace_rows(path):
    with path.open() as source:
        yield from csv.DictReader(source, delimiter="\t")


def stats(run):
    paths = sorted(run.glob("trace-*.tsv"))
    published, ingress, read_times, publish_times = {}, {}, {}, {}
    read_blocks = []
    mismatch = set()
    completed = 0
    counts = dict.fromkeys(("loan_failed","loan_wait_ns","overflow_observed","recovered"),0)

    def identity(row):
        return row["segment"], row["offset"], row["bytes"], row.get("crc32",""), row["utc_us"]

    for path in paths:
        loans, pending = {}, {}
        for row in trace_rows(path):
            event = row["event"]
            if event in counts:
                counts[event] += 1
            stream, seq = row["stream"], row["seq"]
            key = (stream, seq)
            if event == "loan":
                loans[key] = (row["pid"], identity(row)[:3], int(row["ns"]))
            elif event == "read_block_ns" and stream == "lidar":
                read_blocks.append(int(row["value"]))
            elif event == "read_ns":
                read_times.setdefault(stream, []).append(int(row["value"]))
            elif event == "publish_done":
                duration = int(row["value"])
                # A looped input's publish_done carries its original dataset UTC for preview.
                expected = pending.pop(key, None)
                if expected != (row["pid"], identity(row)[:4], int(row["ns"])-duration) or duration < 0:
                    mismatch.add(key)
                else:
                    completed += 1
                    publish_times.setdefault(stream, []).append(duration)
            elif event == "publish":
                sent = published.setdefault(stream, {})
                loan = loans.pop(key, None)
                address, stamp = identity(row), int(row["ns"])
                if (seq in sent or not loan or loan[:2] != (row["pid"], address[:3])
                        or loan[2] > stamp or not address[3] or not int(row["segment"])):
                    mismatch.add(key)
                pending[key] = (row["pid"], address[:4], stamp)
                sent[seq] = (address, stamp, row["pid"])
                if stream == "lidar":
                    ingress[seq] = stamp
        mismatch.update(pending)
        if path.stem != "trace-reserve":  # pool exhaustion intentionally holds unpublished loans
            mismatch.update(loans)

    role_metrics = {("vision","result"): "detections", ("fusion","result"): "track_observations",
                    ("fusion","camera_associated"): "camera_associations",
                    ("fusion","radar_associated"): "radar_associations", ("fusion","confirmed"): "confirmed_observations"}
    pipeline_steps = {("planning","publish"): "lidar_to_decision", ("scene","take"): "lidar_to_scene_input"}
    perception = dict.fromkeys(role_metrics.values(),0)
    sync_flags = {1:"pose_frames", 2:"camera_frames", 4:"radar_frames", 16:"sync_deadline_frames",
                  128:"radar_reused_frames", 256:"degraded_frames"}
    perception.update(dict.fromkeys(sync_flags.values(),0))
    durations = {name:[] for name in pipeline_steps.values()}
    inference, streams = [], {}
    holders = {}
    takes = releases = unmatched = 0
    for path in paths:
        process = path.stem[6:]
        received, held, work = {}, {}, {}
        for row in trace_rows(path):
            event, stream, seq = row["event"],row["stream"],row["seq"]
            key = (stream, seq)
            if event == "connected":
                received.setdefault(stream,{})
            if event == "take":
                takes += 1
                readings = received.setdefault(stream,{})
                origin = published.get(stream,{}).get(seq)
                now = int(row["ns"])
                latency = int(row["value"])
                if (not origin or seq in readings or origin[0] != identity(row) or row["pid"] == origin[2]
                        or now-origin[1] != latency):
                    mismatch.add(key)
                readings[seq] = (latency,int(row["bytes"]),now)
                held[key] = (row["pid"], identity(row), now)
            elif event == "release":
                take = held.pop(key,None)
                if not take or take[:2] != (row["pid"],identity(row)) or int(row["ns"]) < take[2]:
                    mismatch.add(key)
                else:
                    releases += 1
                    work.setdefault(stream,[]).append(int(row["value"]))
                    # Count a fan-out only after two distinct readers released the same payload.
                    first = holders.setdefault(key, row["pid"])
                    if first != row["pid"]:
                        holders[key] = None
            metric = role_metrics.get((process,event))
            if metric:
                perception[metric] += int(row["value"])
                if process=="fusion" and event=="result":
                    flags = int(float(row["extra"]))
                    for mask, name in sync_flags.items():
                        if flags & mask:
                            perception[name] += 1
            if event=="inference_ns":
                inference.append(int(row["value"]))
            step = pipeline_steps.get((process,event))
            if step and stream=="decision" and seq in ingress:
                durations[step].append(int(row["ns"])-ingress[seq])
        unmatched += len(held)
        for stream, samples in received.items():
            sent = published.get(stream,{})
            latencies, sizes, times = zip(*samples.values()) if samples else ((),(),())
            period = (max(times)-min(times))/1e9 if times else 0
            total = sum(sizes)
            streams[f"{process}/{stream}"] = {"received":len(samples), "sent":len(sent),
                "missing_sequences":len(sent.keys()-samples.keys()), "bytes":total,
                "MiB_s_over_receive_span":(total-sizes[0])/(1024**2*period) if period>0 else None,
                "avg_ns":sum(latencies)/len(latencies) if latencies else None, "p95_ns":percentile(latencies,.95),
                "p99_ns":percentile(latencies,.99), "max_ns":max(latencies,default=None),
                "handler_p95_ns":percentile(work.get(stream),.95)}
    for step, delays in durations.items():
        perception[step+"_samples"] = len(delays)
        for p in (50,95,99):
            perception[f"{step}_p{p}_ns"] = percentile(delays,p/100)
    perception.update(inference_frames=len(inference),inference_p50_ns=percentile(inference,.5),
                      inference_p95_ns=percentile(inference,.95))
    fanout = {stream:0 for stream in published}
    for key, pid in holders.items():
        if pid is None and key not in mismatch:
            fanout[key[0]] += 1
    # Each sample is the sum of the inspected C++ processes and RouDi.
    # Skip incomplete snapshots, e.g. the first CPU observation per PID.
    usage = [line.split("\t") for line in read(run/"resources.tsv").splitlines()[1:]]
    cpu = [float(row[2]) for row in usage if len(row)>=4]
    pss = [int(row[3]) for row in usage if len(row)>=4]
    return {"streams":streams, "same_chunk_fanout_samples":sum(fanout.values()),
            "resources":{"samples":len(cpu), "cpu_pct_p50":percentile(cpu,.50),
                         "cpu_pct_p95":percentile(cpu,.95), "peak_sampled_pss_kib":max(pss,default=None)},
            "chunk_audit":{"fanout_by_stream":fanout, "completed_publishes":completed, "takes":takes, "releases":releases,
                           "unreleased_takes":unmatched, "mismatches":len(mismatch),
                           "first_mismatches":sorted(mismatch)[:5]},
            "lidar_read_block_p95_ns":percentile(read_blocks,.95),
            "read_p95_ns":{s:percentile(v,.95) for s,v in read_times.items()},
            "publish_call_p95_ns":{s:percentile(v,.95) for s,v in publish_times.items()},
            "perception":perception, "published":{stream:len(items) for stream,items in published.items()},
            "loan_waits":counts["loan_wait_ns"], "loan_failures":counts["loan_failed"], "overflow_observations":counts["overflow_observed"],
            "pool_recoveries":counts["recovered"]}


def supervise(args, out):
    session = out.name.replace("-", "")[-20:]
    children = {}
    dynamic = None
    generation = 0
    action_log = out / "control.log"
    gate = out / "start"
    previous_pool = ""
    archived = {}
    recovery = {}
    recovery_phase = 0
    control = Path(args.control) if args.control else None
    clock = PlaybackClock(args,out) if args.scenario=="replay" else None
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
    def slow(delay=None):
        nonlocal dynamic, generation
        if dynamic is None:
            generation += 1
            dynamic = f"dynamic-{generation}"
            node(dynamic, "consume", "--role", "slow", "--stream",
                 "stress" if args.scenario in ("stress", "recovery") else "lidar", "--queue", 2,
                 "--delay-ms", args.delay_ms if delay is None else delay)
    def remove_dynamic(crash=False):
        nonlocal dynamic
        if dynamic is not None:
            if crash:
                finish(children.pop(dynamic), signal.SIGKILL)
            else:
                terminate(dynamic)
            dynamic = None
    def inspect_step(active=False):
        nonlocal previous_pool
        if active:
            for filename in ("ports.tsv", "queues.tsv", "processes.tsv", "maps.tsv", "system.tsv", "throughput.tsv", "discovery.tsv"):
                content = read(out / filename)
                if content and content != archived.get(filename):
                    archived[filename] = content
                    atomic(out / ("active-" + filename), content)
                    if filename == "processes.tsv":
                        rows = list(csv.DictReader(content.splitlines(), delimiter="\t"))
                        if rows and all(float(r["cpu_one_core_pct"]) >= 0 and int(r["pss_kib"]) >= 0 for r in rows):
                            cpu = sum(float(r["cpu_one_core_pct"]) for r in rows)
                            pss = sum(int(r["pss_kib"]) for r in rows)
                            with (out/"resources.tsv").open("a") as log:
                                if not log.tell():
                                    log.write("monotonic_ns\tprocesses\tcpu_pct\tpss_kib\tshm_bytes\n")
                                system = dict(line.split("\t") for line in read(out/"system.tsv").splitlines() if line.count("\t")==1)
                                shm = system.get("dev_shm_used_bytes", "")
                                log.write(f"{time.monotonic_ns()}\t{len(rows)}\t{cpu:.4f}\t{pss}\t{shm}\n")
        pools = out / "pools.tsv"
        if pools.exists():
            content = read(pools)
            if content and content!=previous_pool:
                with (out/"pool-history.tsv").open("a") as log:
                    log.write(content.split("\n",1)[1] if previous_pool else content)
                previous_pool=content
        if not control:
            return
        pending = [control, *sorted(control.parent.glob(control.name+".[0-9]*"))]
        for request in pending:
            if request != control and not request.suffix[1:].isdecimal():
                continue
            claimed = out/"control.inbox"
            try:
                request.replace(claimed)
            except FileNotFoundError:
                continue
            action = claimed.read_text().strip()
            claimed.unlink()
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
            elif clock:
                clock.configure(action)

    def recovery_step():
        nonlocal recovery_phase
        if recovery_phase == 0:
            if "\ntake\t" not in read(out / "trace-fast.tsv"):
                return
            slow(1600)
            recovery["first_pid"] = children[dynamic].pid
            recovery_phase = 1
            print("Recovery: dynamic subscriber joining", flush=True)
        elif recovery_phase == 1:
            trace = read(out / f"trace-{dynamic}.tsv").splitlines()
            if not trace or not trace[-1].startswith("take\t"):
                return
            sample = trace[-1].split("\t")
            recovery["crashed_while_holding"] = {"sequence": int(sample[5]), "segment": int(sample[8]), "offset": int(sample[9])}
            remove_dynamic(crash=True)
            recovery["exited_ns"] = time.monotonic_ns()
            recovery_phase = 2
            print("Recovery: subscriber killed while holding a Chunk", flush=True)
        elif recovery_phase == 2:
            runtime = f"drv-dynamic-1-{recovery['first_pid']}"
            recovered = next((line for line in read(out / "roudi.log").splitlines()
                              if runtime in line and "removing it" in line), None)
            if not recovered:
                return
            recovery["roudi_removed_runtime"] = True
            slow(0)
            recovery["restarted_pid"] = children[dynamic].pid
            recovery_phase = 3
        elif recovery_phase == 3 and "\nrelease\t" in read(out / f"trace-{dynamic}.tsv"):
            recovery["restarted_subscriber_released"] = True
            remove_dynamic()
            recovery["unsubscribed_cleanly"] = "Shutting down gracefully" in read(out / "dynamic-2.log")
            recovery_phase = 4
            print("Recovery: replacement subscribed, released data and exited", flush=True)

    consumers = ()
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
        elif args.scenario in ("stress", "recovery"):
            recovery_mode = args.scenario == "recovery"
            count = max(args.samples,8*args.hz) if recovery_mode else args.samples
            policy = "drop" if recovery_mode else args.qos
            node("fast", "consume", "--role", "slow", "--stream", "stress",
                 "--queue", max(16,args.queue) if recovery_mode else args.queue, "--qos", policy)
            node("slow", "consume", "--role", "slow", "--stream", "stress", "--queue", 2 if recovery_mode else args.queue,
                 "--delay-ms", max(args.delay_ms,70,3000//args.hz) if recovery_mode else args.delay_ms, "--qos", policy)
            senders = []
            for index in range(1 if recovery_mode else args.producers):
                label = f"stress-{index+1}"
                senders.append(label)
                node(label, "stress", "--gate", gate, "--bytes", args.bytes, "--hz", args.hz,
                     "--count", count, "--seq-base", index * count, "--qos", policy)
            wait_for(lambda: ready(["fast", "slow", *senders]),
                     12, "stress topology did not connect")
        else:
            consumers = ("vision", "cloud", "radar", "vehicle", "fusion", "planning", "monitor", "scene")
            if not args.no_record: consumers += ("record",)
            outputs = {"record": "capture.drive", "scene": "scene.json"}
            source = ("--capture", args.capture) if args.capture else ("--manifest", args.manifest)
            for label in consumers:
                switch = ("--output", out / outputs[label]) if label in outputs else ()
                if label == "record":
                    switch += ("--state-queue", args.record_state_queue)
                if label in ("record", "fusion", "radar"):
                    switch += source
                    if args.calibration:
                        switch += ("--calibration", args.calibration)
                if label == "fusion":
                    switch += ("--sync", args.sync, "--duration", args.duration, "--offset-us", clock.start-clock.first)
                if label == "planning":
                    switch += ("--batch", args.batch)
                if label == "vision":
                    switch += ("--model", args.model, "--vision-threads", args.vision_threads, "--confidence", args.confidence)
                node(label, "consume", "--role", label, "--queue", args.queue, "--qos", args.qos, *switch)
            senders = ["pub-" + sensor for sensor in ("camera", "lidar", "radar", "state")]
            for label in senders:
                node(label, "publish", "--stream", label[4:], *source, "--speed", args.speed,
                     "--gate", gate, "--loops", args.loops, "--duration", args.duration, "--qos", args.qos,
                     "--prefetch", args.prefetch if label == "pub-lidar" else "off",
                     "--offset-us",clock.start-clock.first,"--clock",clock.path,"--repeat",int(args.repeat))
            wait_for(lambda: ready([*consumers, *senders]),
                     13, "real-world topology did not connect")
        anchor = time.monotonic_ns()+500_000_000
        if clock:
            clock.anchor=anchor
            clock.publish()
        atomic(gate,str(anchor))
        print("Publishing", out, flush=True)
        next_disk_check=time.monotonic()+1
        while RUN and any(children[n].poll() is None for n in senders):
            inspect_step(active=all(children[n].poll() is None for n in senders))
            if time.monotonic()>next_disk_check:
                if shutil.disk_usage(out).free<1024**3:
                    raise RuntimeError("stopped receiving new frames to leave 1 GiB of free disk space")
                next_disk_check=time.monotonic()+1
            if args.scenario == "recovery":
                recovery_step()
            unexpected = set(child.pid for name, child in children.items() if name != "roudi")
            for line in read(out / "roudi.log").splitlines():
                if "not responding" in line and any(f"-{pid} not responding" in line for pid in unexpected):
                    raise RuntimeError("RouDi removed an active runtime after a missed heartbeat; see roudi.log")
            for name, child in children.items():
                code = child.poll()
                if code is not None and (name not in senders or code != 0):
                    raise RuntimeError(f"{name} exited prematurely ({code}); see {name}.log")
            time.sleep(.06)
        if clock and not clock.paused:
            clock.configure("pause")
        if RUN and any(children[n].poll() != 0 for n in senders):
            raise RuntimeError("producer failed; see process logs")
        if RUN:
            deadline = time.monotonic() + (12 if consumers else 1.0)
            while time.monotonic() < deadline and RUN:
                inspect_step()
                for name, child in children.items():
                    if name not in senders and child.poll() is not None:
                        raise RuntimeError(f"{name} exited while draining; see {name}.log")
                if consumers and all("DRAINED " in read(out / f"{name}.log") for name in consumers):
                    break
                time.sleep(.08)
            if consumers and RUN:
                pending = [name for name in consumers if "DRAINED " not in read(out / f"{name}.log")]
                if pending:
                    raise RuntimeError("end-of-stream drain timeout: " + ", ".join(pending))
            if args.scenario == "recovery" and RUN:
                atomic(out / "recovery.json", json.dumps(recovery, indent=2) + "\n")
                if recovery_phase != 4 or not recovery["unsubscribed_cleanly"]:
                    raise RuntimeError("recovery sequence did not complete")
        return "passed" if RUN else "stopped"
    finally:
        for label in reversed(list(children)):
            terminate(label)
        (out/"pool-history.tsv").touch(exist_ok=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--bin", type=Path, default=ROOT / "build")
    p.add_argument("--roudi")
    default_manifest = ROOT / "data/boreas/boreas-2024-12-04-14-44/manifest.tsv"
    inputs = p.add_mutually_exclusive_group()
    inputs.add_argument("--manifest", type=Path)
    inputs.add_argument("--capture", type=Path, help="direct replay of a DRVLOG01/02 capture.drive")
    p.add_argument("--calibration", type=Path, help="optional DVCAL01 override for older captures")
    p.add_argument("--model", default=os.getenv("DRIVE_MODEL", str(ROOT / "build-deps/vision/nanodet.onnx")),
                   help="NanoDet ONNX file, or 'off' for IPC-only runs")
    p.add_argument("--vision-threads", type=int, default=2)
    p.add_argument("--confidence", type=float, default=0.35)
    p.add_argument("--speed", type=float, default=1, help="replay clock multiplier (0.1–4); the first pass keeps source UTC")
    p.add_argument("--sync", choices=("strict","indexed","adaptive"), default="strict", help="fusion wait policy")
    p.add_argument("--batch", type=int, choices=range(1,9), default=8, help="max rule inputs per wakeup")
    p.add_argument("--prefetch", choices=("off","on"), default="off", help="two-slot LiDAR read-ahead")
    p.add_argument("--duration", type=int, default=0, help="limit each pass to the first N source seconds; 0 means full input")
    p.add_argument("--start", type=float, default=0, help="seconds from first sensor sample")
    p.add_argument("--paused", action="store_true", help="wait for resume in the control file")
    p.add_argument("--repeat", action="store_true", help="repeat the selected range until stopped")
    p.add_argument("--no-record", action="store_true", help="omit the recorder for long monitoring sessions")
    p.add_argument("--output", type=Path)
    p.add_argument("--control", type=Path)
    p.add_argument("--redis", type=Path)
    p.add_argument("--history", action="store_true")
    p.add_argument("--scenario", choices=("replay", "stress", "pool", "recovery"), default="replay")
    p.add_argument("--loops", type=int, default=1)
    p.add_argument("--queue", type=int, default=8)
    p.add_argument("--record-state-queue", type=int, default=64,
                   help="replay recorder's separate vehicle-state FIFO (1–64)")
    p.add_argument("--qos", choices=("drop", "block"), help="default: block for replay, drop for stress")
    p.add_argument("--delay-ms", type=int, default=40)
    p.add_argument("--bytes", type=int, default=1024 * 1024)
    p.add_argument("--hz", type=int, default=70)
    p.add_argument("--samples", type=int, default=300)
    p.add_argument("--producers", type=int, choices=range(1, 5), default=1)
    a = p.parse_args()
    a.roudi = a.roudi or roudi_for(a.bin)
    if a.qos is None:
        a.qos = "block" if a.scenario=="replay" else "drop"
    if a.history:
        if a.redis:
            print(json.dumps(redis_store(a.redis)))
            return
        directory = Path(os.environ.get("DRIVE_ROOT", ROOT)) / "runs"
        history = []
        for path in sorted(directory.glob("*/result.json"), reverse=True):
            try:
                row = json.loads(path.read_text())
            except (OSError, ValueError):
                continue
            if isinstance(row, dict) and "scenario" in row:
                history.append({"directory":str(path.parent), "id":path.parent.name,
                                "scenario":row["scenario"], "status":row.get("status")})
            if len(history)==50:
                break
        print(json.dumps(history))
        return
    if not (1 <= a.record_state_queue <= 64 and 1 <= a.vision_threads <= 8 and 0.05 <= a.confidence <= 0.95
            and 0.1 <= a.speed <= 4 and 0 <= a.duration <= 86400 and 0<=a.start<=86400 and 1 <= a.hz <= 10000):
        p.error("check queue, inference, source duration and rate ranges")
    if a.paused and not a.control:
        p.error("--paused requires --control")
    a.bin = a.bin.resolve()
    if a.scenario == "replay" and not (a.capture or a.manifest):
        a.manifest = default_manifest
    for key in ("manifest", "capture", "calibration"):
        if getattr(a,key): setattr(a,key,getattr(a,key).resolve())
    if a.scenario == "replay" and a.model != "off":
        a.model = str(Path(a.model).resolve())
        if not Path(a.model).is_file(): p.error("missing model; run tools/prepare_vision.sh or pass --model")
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
        except (OSError, RuntimeError, ValueError, subprocess.SubprocessError) as exc:
            result.update(status="failed" if RUN else "stopped", detail=str(exc))
    result.update(stats(out))
    if result["status"]=="passed" and result["chunk_audit"]["mismatches"]:
        result.update(status="failed", detail="Chunk identity, CRC or event order mismatch")
    if result["status"] == "passed" and a.scenario == "replay":
        raw = {"camera", "lidar", "radar", "state"}
        gaps = {key:info["missing_sequences"] for key,info in result["streams"].items()
                if not key.startswith("dynamic-") and info["missing_sequences"]}
        result["delivery_gaps"] = gaps
        missing = bool(gaps) or not raw.issubset(result["published"])
        scene = json.loads(read(out / "scene.json") or "{}").get("streams", {})
        actual = result["published"]
        chain = (("vision","camera"),("cloud","lidar"),("radar_summary","radar"),("pose","state"),
                 ("tracks","lidar"),("decision","lidar"))
        missed_stage = [label for label,source in chain if actual.get(label,0) != actual.get(source,0)]
        if missing or missed_stage or result["chunk_audit"]["unreleased_takes"] or result["loan_failures"] or not {label for label,_ in chain} <= set(scene):
            result["status"] = "degraded"
            result["missed_stage"] = missed_stage
    if a.scenario == "pool" and result["status"] == "passed":
        with (out / "trace-reserve.tsv").open() as file:
            entries = list(csv.DictReader(file, delimiter="\t"))
        held = {(row["segment"],row["offset"]) for row in entries if row["event"] == "loan"}
        recovered = next(row for row in entries if row["event"] == "recovered")
        witness = (recovered["segment"],recovered["offset"])
        pools = [line.split("\t") for line in read(out / "pool-history.tsv").splitlines()]
        used = [int(row[3]) for row in pools if len(row) == 6 and row[1] == "1" and row[4] == "4"]
        result["pool"] = {"held_chunks": len(held), "same_chunk_reused": witness in held,
                          "segment": int(witness[0]), "offset": int(witness[1]),
                          "observed_peak_used": max(used,default=None), "last_used": used[-1] if used else None}
        if witness not in held:
            result.update(status="failed",detail="the recovered Chunk was not in the exhausted pool")
    if a.scenario == "recovery" and (out / "recovery.json").exists():
        result["recovery"] = recovery = json.loads(read(out / "recovery.json"))
        # A missing release from the killed PID is expected. Look for the
        # exact payload address on a later loan, not just a new subscription.
        held = recovery.get("crashed_while_holding")
        if held and "exited_ns" in recovery:
            with (out/"trace-stress-1.tsv").open() as log:
                recovery["reused_by_sequence"] = next((int(row["seq"]) for row in csv.DictReader(log,delimiter="\t")
                    if row["event"]=="loan" and int(row["ns"])>recovery["exited_ns"] and
                    int(row["segment"])==held["segment"] and int(row["offset"])==held["offset"]), None)
        fast = result["streams"].get("fast/stress", {})
        slow = result["streams"].get("slow/stress", {})
        result["recovery"]["slow_consumer_isolated"] = (fast.get("missing_sequences") == 0 and slow.get("missing_sequences", 0) > 0)
        atomic(out / "recovery.json", json.dumps(recovery, indent=2) + "\n")
        if result["status"] == "passed" and not result["recovery"]["slow_consumer_isolated"]:
            result.update(status="failed", detail="fast consumer lost data or the slow queue did not overflow")
    atomic(out / "result.json", json.dumps(result, indent=2) + "\n")
    if a.redis:
        redis_store(a.redis, result)
    print(json.dumps({k: v for k, v in result.items() if k != "streams"}), flush=True)
    if result["status"] == "failed":
        raise SystemExit(1)


if __name__ == "__main__":
    main()
