#!/usr/bin/env python3
"""Real process integration tests. A real dataset is optional in CI."""
import argparse
import csv
import json
from pathlib import Path
import subprocess
import struct
import sys
import tempfile
import time
import zlib
from verify_capture import verify, verify_pipeline, scene_points, check_preview
from run import stats

ROOT = Path(__file__).resolve().parent.parent


def fixture(directory):
    """Tiny deterministic packet fixture for CI without downloads of real sensor records."""
    directory.mkdir()
    events = []
    origin = 1700000000000000

    def write(utc, stream, payload):
        file = f"{stream}-{utc}.bin"
        (directory/file).write_bytes(payload)
        events.append((origin+utc, stream, file))

    def png_chunk(name, data):
        return struct.pack(">I",len(data))+name+data+struct.pack(">I",zlib.crc32(name+data))

    png = (b"\x89PNG\r\n\x1a\n"+png_chunk(b"IHDR",struct.pack(">2I5B",32,16,8,0,0,0,0))
           +png_chunk(b"IDAT",zlib.compress((b"\0"+bytes(range(32)))*16))+png_chunk(b"IEND",b""))
    (directory/"calibration.txt").write_text(
        "DVCAL02 120 120 16 8 0 0 1 -1 0 0 0 -1 0 0 0 1.5 1 0 0 0 -1 0 0 0 -1 0 0 2")
    packed = directory/"states.bin"
    with packed.open("wb") as handle:
        for i,stamp in enumerate(range(0,801000,10000)):
            handle.write(struct.pack("<5d",stamp/1e5,0,0,10,0))
            events.append((origin+stamp,"state",packed.name,i*40,40))
    ground = b"".join(struct.pack("<6f",x,y,0,1,0,0) for x in range(7,42) for y in range(-5,6))
    for stamp in range(0,790000,100000):
        center = 17-stamp/1e5
        obstacle = b"".join(struct.pack("<6f",center+x,y,z,1,0,0) for x in [-.5,-.25,0,.25,.5]
                            for y in [-.4,-.2,0,.2,.4] for z in [.45,.6,.85,1.1,1.4])
        write(stamp,"lidar",ground+obstacle)
        write(stamp+30000,"camera",png)
        radar_x = 17-(stamp+20000)/1e5
        rays = bytearray(400*6860)
        for i in range(400):
            struct.pack_into("<QHB",rays,i*6860+1,origin+stamp+20000,i*14,255 if i%2==0 else 0)
        rays[1+11+int((radar_x+.31)/.04381)] = 240
        rays[1+11+100*6860+int((20+.31)/.04381)] = 235  # +90 degrees -> right after extrinsics
        rays[1+11+201*6860+int((23+.31)/.04381)] = 230  # down-chirp
        rays[1+11+20] = 255  # near-field return
        polar = (b"\x89PNG\r\n\x1a\n"+png_chunk(b"IHDR",struct.pack(">2I5B",6859,400,8,0,0,0,0))
                 +png_chunk(b"IDAT",zlib.compress(rays))+png_chunk(b"IEND",b""))
        write(stamp+20000,"radar",polar)
    manifest = directory/"manifest.tsv"
    manifest.write_text("".join("\t".join(map(str,row))+"\n" for row in sorted(events)))
    return manifest


def check_fanout(directory):
    """Follow the first lidar packet all the way to each local Received destructor."""
    def events(name):
        with (directory / f"trace-{name}.tsv").open() as source:
            return {r["event"]: r for r in csv.DictReader(source, delimiter="\t")
                    if r["stream"] == "lidar" and r["seq"] == "1"}

    def address(row):
        return row["segment"], row["offset"], row["bytes"]

    pub = events("pub-lidar")
    sent = pub["publish"]
    assert int(sent["segment"]) > 0 and address(pub["loan"]) == address(sent)
    assert int(pub["loan"]["ns"]) <= int(sent["ns"]) <= int(pub["publish_done"]["ns"])
    pids = {sent["pid"]}
    for role in ("record", "cloud", "monitor"):
        sub = events(role)
        take, release = sub["take"], sub["release"]
        assert address(take) == address(sent) == address(release)
        assert take["crc32"] == sent["crc32"] == release["crc32"] != ""
        assert take["utc_us"] == sent["utc_us"]
        assert int(take["value"]) == int(take["ns"])-int(sent["ns"])
        assert int(sent["ns"]) <= int(take["ns"]) <= int(release["ns"])
        assert take["pid"] == release["pid"] and take["pid"] not in pids
        pids.add(take["pid"])


def replay_controls(runner, manifest, output):
    run = output/"playback-control"
    controls = output/"playback.cmd"
    process = subprocess.Popen(runner+["--manifest",str(manifest),"--output",str(run),"--model","off",
                                       "--control",str(controls),"--no-record","--repeat","--paused","--start","0.3"])

    def send(text):
        request = controls.with_suffix(".part")
        request.write_text(text)
        request.replace(controls)

    def clock():
        path = run/"playback.tsv"
        return path.read_text().split() if path.is_file() else []

    def sent():
        path = run/"trace-pub-camera.tsv"
        return [row.split("\t") for row in path.read_text().splitlines()
                if row.startswith("publish_done\t")] if path.is_file() else []

    def wait(predicate, seconds=12):
        end = time.monotonic()+seconds
        while not predicate() and process.poll() is None and time.monotonic()<end:
            time.sleep(.025)
        assert predicate(), f"playback control timed out at clock={clock()}"

    try:
        wait(lambda: clock()[3:4]==["1"])
        assert not sent()
        send("speed 0.25")
        wait(lambda: clock()[2:4]==["250","1"])
        send("resume")
        wait(lambda: len(sent())>=2)
        send("pause")
        wait(lambda: clock()[3:4]==["1"])
        time.sleep(.12)
        frozen = sent()
        time.sleep(.22)
        assert sent()==frozen
        assert int(frozen[0][11])==1700000000330000 and frozen[0][5]=="4"
        send("speed 2")
        wait(lambda: clock()[2:4]==["2000","1"])
        send("resume")
        wait(lambda: len(sent())>=8)
        repeated = [int(row[11]) for row in sent()]
        assert any(b<a for a,b in zip(repeated,repeated[1:]))
    finally:
        if process.poll() is None:
            process.terminate()
            process.wait(timeout=12)
    verdict=json.loads((run/"result.json").read_text())
    assert verdict["status"]=="stopped" and not (run/"capture.drive").exists()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--bin", type=Path, required=True)
    p.add_argument("--roudi", required=True)
    p.add_argument("--output", type=Path)
    p.add_argument("--manifest", type=Path)
    args = p.parse_args()
    with tempfile.TemporaryDirectory(prefix="drive-test-") as temp:
        output = (args.output or Path(temp)).resolve()
        output.mkdir(parents=True, exist_ok=True)
        runner = [sys.executable, str(ROOT/"tools/run.py"), "--bin", str(args.bin), "--roudi", args.roudi]
        def json_file(directory):
            return json.loads((directory/"result.json").read_text())
        local_manifest = fixture(output/"fixture")
        conventional = output/"fixture-record"
        subprocess.run(runner+["--manifest",str(local_manifest),"--output",str(conventional),"--model","off"],
                       check=True,timeout=35)
        packet = conventional/"capture.drive"
        counts = verify(packet,local_manifest,1)
        check_fanout(conventional)
        report=json_file(conventional)
        assert report["status"]=="passed" and report["chunk_audit"]["mismatches"]==0
        assert report["chunk_audit"]["completed_publishes"] == sum(report["published"].values())
        assert report["chunk_audit"]["takes"]==report["chunk_audit"]["releases"]>0
        assert report["chunk_audit"]["fanout_by_stream"]["lidar"]==counts["lidar"]
        assert "vehicle/state" in report["streams"] and "fusion/pose" in report["streams"]
        assert report["read_p95_ns"]["lidar"] and report["streams"]["cloud/lidar"]["handler_p95_ns"]
        # Modify a copy of a receiver trace. A bad CRC must invalidate fanout
        # even when all addresses still match.
        tampered=output/"bad-crc"
        tampered.mkdir()
        for name in ("pub-lidar","cloud","monitor"):
            path=conventional/f"trace-{name}.tsv"
            lines=[line for line in path.read_text().splitlines() if line.startswith("event") or "\tlidar\t" in line]
            if name=="monitor":
                index=next(i for i,row in enumerate(lines) if row.startswith("take\t") and "\tlidar\t1\t" in row)
                lines[index]=lines[index].rsplit("\t",1)[0]+"\t123"
            (tampered/path.name).write_text("\n".join(lines)+"\n")
        bad=stats(tampered)
        assert ["lidar","1"] in [list(k) for k in bad["chunk_audit"]["first_mismatches"]]
        assert bad["chunk_audit"]["fanout_by_stream"]["lidar"]==counts["lidar"]-1
        result = json.loads((conventional/"scene.json").read_text())["streams"]
        tracked = result["tracks"]
        assert tracked["pose_valid"] and 0 < tracked["radar_us"]-tracked["utc_us"] < 55001
        target = next(item for item in tracked["objects"] if item["radar_power"] is not None)
        assert abs(target["radar_power"]-240/255)<1e-5 and "radial_mps" not in target
        preview = result["vision"]["thumbnail"]
        assert "jpeg_b64" in preview
        check_preview(preview)
        peaks = scene_points(result["radar_summary"])
        assert len(peaks)==3 and abs(peaks[1][0])<.01 and abs(peaks[1][1]+20)<.03
        assert peaks[2][0]<-22 and abs(peaks[2][3]-230/255)<1e-5
        assert result["pose"]["distance_m"]==8 and len(result["pose"]["history"])>1
        assert result["cloud"]["point_format"]=="xyzi" and result["cloud"]["valid_points"]>0
        assert all(len(point)==4 for point in scene_points(result["cloud"]))
        assert target["id"] == result["decision"]["track_id"] and abs(target["vx_mps"])<.3
        assert result["decision"]["count"] == 2 and result["decision"]["ttc_s"] < 1
        legacy = output/"legacy.drive"
        body = packet.read_bytes()
        legacy.write_bytes(b"DRVLOG01"+body[12+int.from_bytes(body[8:12],"little"):])
        verify(legacy,local_manifest,1)
        binary = args.bin/"driveipc"
        base = [str(binary),"source-info","--verify","1","--capture"]
        assert json.loads(subprocess.check_output(base+[str(legacy)]))["counts"] == counts
        corrupted = output/"corrupted.drive"
        corrupted.write_bytes(body[:-5]+bytes([body[-5]^1])+body[-4:])
        failure = subprocess.run(base+[str(corrupted)],text=True,capture_output=True,timeout=8)
        assert failure.returncode != 0 and "CRC mismatch" in failure.stderr
        corrupted.write_bytes(body[:-5])
        failure = subprocess.run(base+[str(corrupted)],text=True,capture_output=True,timeout=8)
        assert failure.returncode != 0 and "truncated" in failure.stderr
        regress = output/"regression"
        subprocess.run([sys.executable,str(ROOT/"tools/regression.py"),"--bin",str(args.bin),"--roudi",args.roudi,
                        "--capture",str(packet),"--model","off","--output",str(regress)],check=True,timeout=40)
        verdict = json_file(regress)
        assert verdict["status"]=="passed" and verdict["topics"]["tracks"]["samples"]==counts["lidar"]
        # Exercise the real capture reader, a seek, and two loops. All six
        # downstream topics must agree with single-take strict replay.
        from regression import algorithm_rows
        references = []
        for sync, batch in (("strict", "1"), ("indexed", "8")):
            dest = output/("seek-"+sync)
            subprocess.run(runner+["--capture",str(packet),"--output",str(dest),"--model","off",
                                   "--start","0.1","--loops","2","--no-record","--sync",sync,"--batch",batch],
                           check=True,timeout=35)
            result = json_file(dest)
            assert result["status"] == "passed" and result["published"]["tracks"] == 14
            assert not result["perception"]["sync_deadline_frames"]
            references.append(algorithm_rows(dest,result["published"]))
        assert references[0] == references[1], "indexed capture changed downstream outputs"
        replay_controls(runner,local_manifest,output)
        if args.manifest:
            replay = output/"replay"
            # This case checks every recorded byte. Drop policy is exercised by the fixture and stress cases.
            subprocess.run(runner+["--scenario","replay","--qos","block","--output",str(replay),
                                   "--manifest",str(args.manifest)], check=True,timeout=650)
            count=verify(replay/"capture.drive",args.manifest,1)
            verify_pipeline(replay,count)
            sustained=output/"continuous"
            subprocess.run([sys.executable,str(ROOT/"tools/continuous.py"),"--bin",str(args.bin),
                            "--roudi",args.roudi,"--capture",str(replay/"capture.drive"),"--output",str(sustained),
                            "--rates","120","--readers","2","--queue","2","--slow-ms","55","--seconds","2"],
                           check=True,timeout=45)
            load=json_file(sustained)
            assert load["status"]=="passed" and len(load["runs"])==4
            for case in load["runs"]:
                assert case["offered"]==case["published"]+case["schedule_misses"]+case["loan_failures"]
                assert case["total_ns"]>=case["send_window_ns"]>=2e9
                assert 1<=case["pool_peak"]<=case["pool_capacity"]
                assert all(0<reader["received"]<=case["published"] for reader in case["readers"])
                if case["delay_ms"]:
                    fast,slow=case["readers"]
                    assert slow["subscriber_drops"]>0 and fast["received"]>slow["received"]
        pool=output/"pool"
        subprocess.run(runner+["--scenario","pool","--output",str(pool)],check=True,timeout=30)
        assert json_file(pool)["loan_failures"]>=1 and json_file(pool)["pool_recoveries"]==1
        assert json_file(pool)["pool"]["same_chunk_reused"] and json_file(pool)["pool"]["held_chunks"]==4
        assert (pool/"pool-history.tsv").exists()
        stress=output/"stress"
        control=output/"command.txt"
        proc=subprocess.Popen(runner+["--scenario","stress","--output",str(stress),"--control",str(control),
                    "--samples","360","--hz","80","--bytes","262144","--delay-ms","65","--queue","2","--producers","2"])
        try:
            end=time.monotonic()+20
            while not (stress/"start").exists() and proc.poll() is None and time.monotonic()<end:
                time.sleep(.025)
            assert (stress/"start").exists()
            time.sleep(.6)
            for event in ("join","crash","restart","leave"):
                temp_cmd=control.with_suffix(".partial")
                temp_cmd.write_text(event)
                temp_cmd.replace(control)
                time.sleep(.65)
            assert proc.wait(timeout=25)==0
        finally:
            if proc.poll() is None:
                proc.terminate()
                proc.wait(timeout=15)
        result=json_file(stress)
        assert result["overflow_observations"]>0 and result["same_chunk_fanout_samples"]>0
        assert result["published"]["stress"] > 360
        assert (stress/"trace-dynamic-1.tsv").exists() and (stress/"trace-dynamic-2.tsv").exists()
        assert "crash" in (stress/"control.log").read_text()
        assert any("drv-dynamic-1-" in line and "removing it" in line
                   for line in (stress/"roudi.log").read_text().splitlines())
        assert "take" in (stress/"trace-dynamic-2.tsv").read_text()
        block=output/"block"
        subprocess.run(runner+["--scenario","stress","--output",str(block),"--samples","35","--hz","160",
                       "--bytes","65536","--delay-ms","18","--qos","block","--queue","2"],check=True,timeout=35)
        blocking=json_file(block)
        assert blocking["streams"]["slow/stress"]["missing_sequences"]==0
        bench=output/"compare"
        compare=[sys.executable,str(ROOT/"tools/bench.py"),"--bin",str(args.bin),"--roudi",args.roudi,
                 "--output",str(bench),"--samples","20","--repeat","1","--stream","lidar",
                 "--capture",str(replay/"capture.drive" if args.manifest else packet)]
        subprocess.run(compare,check=True,timeout=40)
        records=json_file(bench)["runs"]
        assert len(records)==4 and all(row["deliveries"]==40 for row in records)
        for row in records:
            assert row["warmup"]==10 and row["elapsed_ns"]>=row["target_window_ns"]>0
            assert row["cpu_ns"]>0 and row["pss_kib"]>0 and row["prepare_p95_ns"]>0
            assert (row["roudi_pss_kib"]>0)==(row["method"]=="iceoryx")
            assert 0<row["p50_ns"]<=row["p95_ns"]<=row["p99_ns"]<=row["max_ns"]
            assert row["cycle_p95_ns"]>=row["p95_ns"]
        assert len({row["payload_signature"] for row in records})==1
        assert all(row["recorded_frames"]>1 for row in records)
        recovery=output/"recovery"
        subprocess.run(runner+["--scenario","recovery","--output",str(recovery),"--hz","45","--bytes","262144"],
                       check=True,timeout=35)
        checks=json_file(recovery)["recovery"]
        assert checks["slow_consumer_isolated"] and checks["roudi_removed_runtime"]
        assert checks["reused_by_sequence"] > checks["crashed_while_holding"]["sequence"]
        assert checks["restarted_subscriber_released"] and checks["unsubscribed_cleanly"]
        assert checks["first_pid"] != checks["restarted_pid"] and checks["crashed_while_holding"]["segment"] > 0
        print("DriveIPC integration passed:",output)


if __name__=="__main__":
    main()
