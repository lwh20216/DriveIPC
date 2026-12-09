#!/usr/bin/env python3
"""Compare paced, bounded POSIX SHM and iceoryx fan-out using recorded LiDAR."""
import argparse
import csv
import fcntl
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import tempfile
import time

import run


def csv_ints(value, minimum, maximum):
    try:
        parts = [0 if item == "native" else int(item) for item in value.split(",")]
    except ValueError as error:
        raise argparse.ArgumentTypeError(str(error)) from error
    if not parts or len(set(parts)) != len(parts) or not all(minimum <= item <= maximum for item in parts):
        raise argparse.ArgumentTypeError(f"provide distinct values in {minimum}–{maximum}")
    return parts


def lidar_sizes(manifest):
    sizes = []
    total = 0
    for row in manifest.read_text().splitlines():
        _, kind, file = row.split()
        if kind != "lidar":
            continue
        size = (manifest.parent / file).stat().st_size
        if len(sizes) == 64 or total + size > 96*1024*1024:
            break
        sizes.append(size)
        total += size
    if len(sizes) < 2:
        raise ValueError("a manifest with two or more LiDAR sweeps is required")
    return sizes


def start(command, log):
    with log.open("w") as output:
        return subprocess.Popen(list(map(str, command)), stdout=output, stderr=subprocess.STDOUT,
                                start_new_session=True)


def experiment(args, directory, method, rate, readers, slow, casesize):
    directory.mkdir()
    roudi = inspector = process = None
    peak = None
    try:
        if method == "iceoryx":
            config = directory / "roudi.toml"
            config.write_text(f"[general]\nversion = 1\n\n[[segment]]\n[[segment.mempool]]\n"
                              f"size = {casesize}\ncount = {args.chunks}\n")
            roudi = start([args.roudi, "-c", config], directory / "roudi.log")
            run.wait_for(lambda: roudi.poll() is not None or
                         "RouDi is ready for clients" in run.read(directory / "roudi.log"), 12, "RouDi startup")
            if roudi.poll() is not None:
                raise RuntimeError(f"RouDi exited, see {directory/'roudi.log'}")
            inspector = start([args.bin/"driveipc", "inspect", "--name", "continuous-inspect",
                               "--session", "continuous-inspect", "--output", directory], directory/"inspect.log")
        process = start([args.bin/"drive-continuous", method, "--manifest", args.manifest, "--output", directory,
                         "--hz", rate, "--seconds", args.seconds, "--queue", args.queue, "--chunks", args.chunks,
                         "--consumers", readers, "--slow-ms", slow], directory/"sender.log")
        deadline = time.monotonic() + args.seconds + max(1, args.queue*slow/1000) + 30
        while process.poll() is None and run.RUN and time.monotonic() < deadline:
            time.sleep(.08)
        if process.poll() != 0:
            raise RuntimeError(f"continuous run failed or was interrupted, see {directory/'sender.log'}")
        if inspector is not None:
            # RouDi's min_free is a low-water mark since startup even if samples miss the peak itself.
            deadline = time.monotonic()+1.6
            while time.monotonic() < deadline and run.RUN:
                for row in run.read(directory/"pools.tsv").splitlines()[1:]:
                    epoch, group, size, used, total, minimum = map(int,row.split("\t"))
                    if group==1 and total==args.chunks:
                        peak=max(peak or 0,total-minimum)
                if inspector.poll() is not None:
                    raise RuntimeError(f"pool inspector exited, see {directory/'inspect.log'}")
                time.sleep(.10)
            if peak is None and run.RUN:
                raise RuntimeError(f"missing RouDi payload pool observation, see {directory/'inspect.log'}")
        summary = json.loads(next(line for line in run.read(directory/"sender.log").splitlines()
                                  if line.startswith('{"method"')))
        shm_peak=summary.pop("shm_pool_peak")
        summary.update(consumers=readers, delay_ms=slow, pool_capacity=args.chunks,
                       pool_peak=shm_peak if method=="shm" else peak,
                       rate_label=str(rate) if rate else "native", evidence=directory.name)
        deliveries = []
        for reader in range(1,readers+1):
            item=json.loads((directory/f"reader-{reader}.json").read_text())
            if item["received"]>summary["published"]:
                raise ValueError("reader received more packets than the publisher sent")
            item["subscriber_drops"]=summary["published"]-item["received"]
            item["end_to_end_missing"]=summary["offered"]-item["received"]
            item["mib_s"]=item["bytes"]/(2**20*summary["total_ns"]/1e9)
            deliveries.append(item)
        summary["readers"]=deliveries
        summary["mib_s"]=sum(reader["mib_s"] for reader in deliveries)
        summary["p99_ns"]=max(reader["p99_ns"] for reader in deliveries)
        return summary
    finally:
        for child in (process, inspector, roudi):
            if child is not None:
                run.finish(child)


def report_csv(directory, runs):
    fields = ["method","rate_label","consumers","delay_ms","repeat","offered","published","loan_failures",
              "schedule_misses","pool_capacity","pool_peak","reader","slow","received","subscriber_drops",
              "end_to_end_missing","mib_s","p95_ns","p99_ns","max_ns","cpu_ns","sender_cpu_ns","evidence"]
    with (directory/"readers.csv").open("w", newline="") as output:
        writer=csv.DictWriter(output,fieldnames=fields,extrasaction="ignore")
        writer.writeheader()
        for record in runs:
            for reader in record["readers"]:
                writer.writerow({**record,**reader})


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest",type=Path,required=True)
    parser.add_argument("--output",type=Path)
    parser.add_argument("--bin",type=Path,default=run.ROOT/"build")
    parser.add_argument("--roudi",default=os.environ.get("ROUDI",shutil.which("iox-roudi") or
                        str(run.ROOT/"build-deps/prefix/bin/iox-roudi")))
    parser.add_argument("--rates",default="native,60,180",type=lambda text:csv_ints(text,0,2000))
    parser.add_argument("--readers",default="1,2,4",type=lambda text:csv_ints(text,1,4))
    parser.add_argument("--slow-ms",type=int,default=45)
    parser.add_argument("--seconds",type=int,default=5)
    parser.add_argument("--queue",type=int,default=4)
    parser.add_argument("--chunks",type=int,default=24)
    parser.add_argument("--cpu-cores",type=int,default=0)
    parser.add_argument("--repeat",type=int,default=1)
    parser.add_argument("--redis",type=Path)
    args=parser.parse_args()
    if not (1<=args.seconds<=120 and 1<=args.queue<=64 and 2<=args.chunks<=128 and
            0<=args.slow_ms<=1000 and 1<=args.repeat<=10):
        parser.error("duration 1–120 s, queue 1–64, chunks 2–128, slow delay 0–1000 ms, repeat 1–10")
    try:
        cpus=run.restrict_cpus(args.cpu_cores)
    except (OSError,ValueError) as error:
        parser.error(str(error))
    args.manifest=args.manifest.resolve()
    args.bin=args.bin.resolve()
    out=(args.output or run.ROOT/"runs"/("continuous-"+run.timestamp())).resolve()
    out.mkdir(parents=True,exist_ok=True)
    if any(out.iterdir()):
        parser.error("output directory must be empty")
    sizes=lidar_sizes(args.manifest)
    # Reserve space for the app header, iceoryx ChunkHeader and alignment.
    pool_size=((max(sizes)+256+4095)//4096)*4096
    space=shutil.disk_usage("/dev/shm").free
    if pool_size*args.chunks+100*2**20>space:
        parser.error("insufficient /dev/shm for configured chunk pool and RouDi")
    signal.signal(signal.SIGTERM,run.stop)
    signal.signal(signal.SIGINT,run.stop)
    result={"id":out.name,"scenario":"continuous","status":"running","directory":str(out),
            "config":{k:str(v) if isinstance(v,Path) else v for k,v in vars(args).items()},
            "pool_chunk_bytes":pool_size,"input_frame_count":len(sizes),"cpu_affinity":cpus,"runs":[]}
    lockpath=Path(tempfile.gettempdir())/f"driveipc-{os.getuid()}.lock"
    with lockpath.open("a+") as lock:
        try:
            fcntl.flock(lock.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
            for repeat in range(1,args.repeat+1):
                for rate in args.rates:
                    for readers in args.readers:
                        for slow in (0,args.slow_ms) if args.slow_ms else (0,):
                            methods=("shm","iceoryx") if len(result["runs"])%4==0 else ("iceoryx","shm")
                            for method in methods:
                                if not run.RUN:
                                    raise RuntimeError("interrupted")
                                slug=f"{len(result['runs'])+1:02d}-{method}-{rate or 'native'}hz-{readers}r-{slow}ms"
                                print(f"Running {slug}",flush=True)
                                record=experiment(args,out/slug,method,rate,readers,slow,pool_size)
                                record["repeat"]=repeat
                                result["runs"].append(record)
                                run.atomic(out/"result.json",json.dumps(result,indent=2)+"\n")
            result["status"]="passed"
        except (OSError,RuntimeError,ValueError,StopIteration) as error:
            result.update(status="failed" if run.RUN else "stopped",detail=str(error))
    report_csv(out,result["runs"])
    run.atomic(out/"result.json",json.dumps(result,indent=2)+"\n")
    if args.redis:
        run.redis_store(args.redis,result)
    print(result["status"],out,flush=True)
    if result["status"]=="failed":
        raise SystemExit(result["detail"])


if __name__=="__main__":
    main()
