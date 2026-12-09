#!/usr/bin/env python3
"""Real process integration tests. A real dataset is optional in CI."""
import argparse
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import time
from verify_capture import verify

ROOT = Path(__file__).resolve().parent.parent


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
        if args.manifest:
            replay = output/"replay"
            subprocess.run(runner+["--scenario","replay","--output",str(replay),"--manifest",str(args.manifest)],
                           check=True,timeout=60)
            count=verify(replay/"capture.drive",args.manifest,1)
            result=json_file(replay)
            assert result["status"] == "passed"
            assert result["same_chunk_fanout_samples"] >= sum(count.values())
            processed = {"vision","cloud","radar_summary","pose","decision"}
            assert all(result["published"][stream]>0 for stream in processed)
            scene = json.loads((replay/"scene.json").read_text())
            assert scene["observer_pid"] > 0 and processed == scene["streams"].keys()
            vision = scene["streams"]["vision"]["thumbnail"]
            assert len(bytes.fromhex(vision["gray_hex"])) == vision["w"]*vision["h"] > 0
            cloud = scene["streams"]["cloud"]
            assert cloud["points"] and cloud["height_grid"] and "obstacles" in cloud
            preset = args.manifest.parent/"source.json"
            if preset.is_file() and json.loads(preset.read_text()).get("dataset") == "MAN TruckScenes":
                radar = scene["streams"]["radar_summary"]
                assert radar["radial_velocity"] and any(abs(point[3]) > 0.4 for point in radar["points"])
            snapshots = (replay/"scene-history.jsonl").read_text().splitlines()
            assert len(snapshots) > 1
            obstacles = [box for row in snapshots
                         for box in json.loads(row)["streams"].get("cloud",{}).get("obstacles",[])]
            assert all(math.isfinite(box["yaw"]) and min(box["l"],box["w"],box["h"])>0 for box in obstacles)
            if preset.is_file() and json.loads(preset.read_text()).get("dataset") == "MAN TruckScenes":
                assert obstacles
            assert (replay/"processes.tsv").exists() and (replay/"pool-history.tsv").stat().st_size>100
            sustained=output/"continuous"
            subprocess.run([sys.executable,str(ROOT/"tools/continuous.py"),"--bin",str(args.bin),
                            "--roudi",args.roudi,"--manifest",str(args.manifest),"--output",str(sustained),
                            "--rates","120","--readers","2","--queue","2","--slow-ms","55","--seconds","2"],
                           check=True,timeout=45)
            load=json_file(sustained)
            assert load["status"]=="passed" and len(load["runs"])==4
            for case in load["runs"]:
                assert case["offered"]==case["published"]+case["schedule_misses"]+case["loan_failures"]
                assert 1<=case["pool_peak"]<=case["pool_capacity"]
                assert all(0<reader["received"]<=case["published"] for reader in case["readers"])
                if case["delay_ms"]:
                    fast,slow=case["readers"]
                    assert slow["subscriber_drops"]>0 and fast["received"]>slow["received"]
        pool=output/"pool"
        subprocess.run(runner+["--scenario","pool","--output",str(pool)],check=True,timeout=30)
        assert json_file(pool)["loan_failures"]>=1 and json_file(pool)["pool_recoveries"]==1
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
                 "--output",str(bench),"--bytes","131072","--samples","20","--repeat","1"]
        if args.manifest:
            compare.extend(["--manifest",str(args.manifest),"--stream","lidar"])
        subprocess.run(compare,check=True,timeout=40)
        records=json_file(bench)["runs"]
        assert len(records)==4 and all(row["deliveries"]==40 for row in records)
        assert len({row["payload_signature"] for row in records})==1
        if args.manifest:
            assert all(row["recorded_frames"]>1 for row in records)
        print("DriveIPC integration passed:",output)


if __name__=="__main__":
    main()
