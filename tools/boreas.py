#!/usr/bin/env python3
"""Prepare a complete, timestamp-preserving Boreas sequence for DriveIPC."""
import argparse
from collections import Counter
from concurrent.futures import ThreadPoolExecutor, wait, FIRST_COMPLETED
import csv
from decimal import Decimal
from io import BytesIO
import json
import os
from pathlib import Path
import shutil
import threading
import time
from urllib.parse import quote
import xml.etree.ElementTree as ET

import requests
from PIL import Image

os.environ.setdefault("OPENBLAS_NUM_THREADS","1")
try:
    import numpy as np
except ImportError:
    import sys
    # Local, unprivileged Ubuntu dependency tree, if one was prepared for this workspace.
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"build-deps/boreas-python/usr/lib/python3/dist-packages"))
    import numpy as np

BUCKET = "https://boreas.s3.us-west-2.amazonaws.com/"
ROUTES = {"A": "boreas-2024-12-04-14-44", "B": "boreas-2025-02-22-11-24"}
DEFAULT = ROUTES["A"]
CAMERA_SIZE = (1224, 1024)
EGO_HEIGHT_OFFSET = 1.8
STREAMS = {"camera": ".png", "lidar": ".bin", "radar": ".png"}
LOCAL = threading.local()


def get(key="", *, params=None, size=None):
    if not hasattr(LOCAL, "session"):
        LOCAL.session = requests.Session()
    # Reuse a healthy connection. Retry the same public object on AWS's
    # other endpoint if the connection fails. No object is committed piecemeal.
    endpoints = (BUCKET, "https://boreas.s3.amazonaws.com/", "https://s3.us-west-2.amazonaws.com/boreas/")
    for attempt in range(6):
        url = endpoints[getattr(LOCAL, "endpoint", 0)] + quote(key, safe="/-._")
        try:
            with LOCAL.session.get(url, params=params, timeout=(7,25)) as reply:
                reply.raise_for_status()
                data = reply.content
                expected = size if size is not None else int(reply.headers.get("Content-Length",len(data)))
                if len(data) != expected:
                    raise OSError(f"download size mismatch for {key}")
                return data
        except (OSError, requests.RequestException):
            if attempt == 5:
                raise
            LOCAL.endpoint = (getattr(LOCAL, "endpoint", 0)+1) % len(endpoints)
            time.sleep(.5*(attempt+1))


def listing(sequence, stream):
    suffix = STREAMS[stream]
    prefix = f"{sequence}/{stream}/"
    query = {"list-type": "2", "prefix": prefix, "max-keys": 1000}
    result = []
    while True:
        tree = ET.fromstring(get(params=query))
        for entry in tree.findall("{*}Contents"):
            path = entry.findtext("{*}Key")
            size = int(entry.findtext("{*}Size"))
            name = Path(path).stem
            if path.endswith(suffix) and name.isdecimal() and size:
                result.append((int(name), stream, path, size))
        next_token = tree.findtext("{*}NextContinuationToken")
        if not next_token:
            break
        query["continuation-token"] = next_token
    if not result:
        raise ValueError(f"{sequence} has no {stream} frames")
    return result


def put(path,data):
    temp = path.with_name(path.name+".part")
    with temp.open("wb") as target:
        target.write(data)
    temp.replace(path)


def rotation(roll, pitch, heading):
    # pyboreas uses passive roll, pitch and heading matrices, in this order.
    cr,sr = np.cos(roll),np.sin(roll)
    cp,sp = np.cos(pitch),np.sin(pitch)
    ch,sh = np.cos(heading),np.sin(heading)
    return np.asarray([[cp*ch,cp*sh,-sp], [sr*sp*ch-cr*sh,sr*sp*sh+cr*ch,sr*cp],
                       [cr*sp*ch+sr*sh,cr*sp*sh-sr*ch,cr*cp]]).transpose(2,0,1)


def calibration(sequence, output):
    names = ("P_camera.txt", "T_camera_lidar.txt", "T_applanix_lidar.txt", "T_radar_lidar.txt")
    matrices = []
    for name in names:
        source = output/"official"/name
        if not source.is_file():
            put(source,get(f"{sequence}/calib/{name}"))
        value = np.loadtxt(source)
        if value.shape not in ((3,4),(4,4)) or not np.isfinite(value).all():
            raise ValueError(f"invalid Boreas calibration: {name}")
        matrices.append(value)
    intrinsic, cam_lidar, ins_lidar, radar_lidar = matrices
    forward = cam_lidar[2,:2]
    forward = forward / np.linalg.norm(forward)
    lidar_to_ego = np.eye(4)
    lidar_to_ego[:3,:3] = [[*forward,0],[-forward[1],forward[0],0],[0,0,1]]
    lidar_to_ego[2,3] = EGO_HEIGHT_OFFSET
    cam_to_ego = lidar_to_ego @ np.linalg.inv(cam_lidar)
    radar_to_ego = lidar_to_ego @ np.linalg.inv(radar_lidar)
    fields = [intrinsic[0,0]*0.5,intrinsic[1,1]*0.5,intrinsic[0,2]*0.5,intrinsic[1,2]*0.5,
              *cam_to_ego[:3,:3].ravel(),*cam_to_ego[:3,3],*radar_to_ego[:3,:3].ravel(),*radar_to_ego[:3,3]]
    put(output/"calibration.txt",("DVCAL02 "+" ".join(f"{v:.17g}" for v in fields)+"\n").encode())
    return lidar_to_ego, ins_lidar @ np.linalg.inv(lidar_to_ego)


def timestamps_and_state(sequence, output, first, last, ego_to_ins):
    source = output/"official/gps_post_process.csv"
    if not source.is_file():
        put(source,get(f"{sequence}/applanix/gps_post_process.csv"))
    frames = []
    with source.open() as file:
        for row in csv.reader(file):
            if row[0]=="GPSTime":
                continue
            time_field = Decimal(row[0])
            stamp = int(round(time_field*1000000)) if time_field < 10**12 else int(round(time_field))
            if first-6000 <= stamp <= last+6000:
                frames.append((stamp,[float(x) for x in row[1:10]]))
    frames.sort()
    if len(frames)<2 or len({stamp for stamp,_ in frames})!=len(frames):
        raise ValueError("Boreas has missing or non-unique Applanix states")
    samples=np.array([state for _,state in frames])
    transform=rotation(*samples[:,6:9].T)
    xyz = samples[:,:3] + transform @ ego_to_ins[:3,3]
    direction=transform @ ego_to_ins[:3,0]
    speed=np.linalg.norm(samples[:,3:6],axis=1)
    yaw=np.arctan2(direction[:,1],direction[:,0])
    result=np.column_stack((xyz-xyz[0],speed,yaw))
    if not np.isfinite(result).all():
        raise ValueError("Boreas states contain non-finite numbers")
    # Export a single packed file with explicit offsets, so 200 Hz does not create thousands of files.
    put(output/"states.bin",result.astype("<f8").tobytes())
    return [(stamp,"state","states.bin",i*40,40) for i,(stamp,_) in enumerate(frames)]


def endpoints(entries):
    return min(row[0] for row in entries),max(row[0] for row in entries)


def verify(output, sequence):
    """Only report a complete route when every referenced payload is present."""
    info = json.loads((output/"source.json").read_text())
    if info["sequence"] != sequence or info.get("coverage") != "full":
        raise ValueError("the destination holds a different source or range")
    counts = Counter()
    previous = {}
    states = (output/"states.bin").stat().st_size
    if not (output/"calibration.txt").read_text().startswith("DVCAL02 "):
        raise ValueError("missing Boreas calibration")
    with (output/"manifest.tsv").open() as manifest:
        for row in manifest:
            stamp, stream, relative, *region = row.strip().split("\t")
            if int(stamp) <= previous.get(stream, 0):
                raise ValueError(f"out-of-order {stream} sample")
            previous[stream] = int(stamp)
            if stream == "state":
                if relative != "states.bin" or region != [str(counts["state"]*40),"40"]:
                    raise ValueError("invalid packed state offset")
            else:
                suffix = ".jpg" if stream == "camera" else STREAMS[stream]
                if relative != f"{stream}/{stamp}{suffix}" or region:
                    raise ValueError("unexpected sensor path")
                size = (output/relative).stat().st_size
                if not size or (stream == "lidar" and size%24):
                    raise ValueError(f"invalid sensor payload: {relative}")
            counts[stream] += 1
    if dict(counts) != info["counts"] or set(counts) != {*STREAMS, "state"} or counts["state"]*40 != states:
        raise ValueError("incomplete sensor or state coverage")
    print(f"Ready {sequence} · {info['duration_s']:.2f} s · {dict(counts)}", flush=True)


def prepare(output, sequence, workers):
    output.mkdir(parents=True, exist_ok=True)
    if (output/"manifest.tsv").is_file():
        verify(output, sequence)
        return
    job=output/".download.json"
    options=[sequence,0,0,1]
    if job.is_file() and json.loads(job.read_text())!=options:
        raise ValueError("choose a different output directory for a different source")
    put(job,json.dumps(options).encode())
    for sub in (*STREAMS,"official"):
        (output/sub).mkdir(exist_ok=True)

    with ThreadPoolExecutor(max_workers=3) as pool:
        sensors=[event for frames in pool.map(lambda stream: listing(sequence,stream), STREAMS) for event in frames]
    sensors.sort()
    start,end=endpoints(sensors)
    print(f"Boreas {sequence} · {(end-start)/1e6:.2f} s · {len(sensors)} original objects · "
          f"{sum(row[3] for row in sensors)/2**30:.2f} GiB network before conversion",flush=True)

    lidar_to_ego, ego_to_ins=calibration(sequence,output)
    lidar_rotation=lidar_to_ego[:3,:3].astype(np.float32)
    state=timestamps_and_state(sequence,output,start,end,ego_to_ins)
    used=0

    def fetch(event):
        stamp,stream,key,size=event
        dest=output/stream/(f"{stamp}.jpg" if stream=="camera" else Path(key).name)
        if dest.is_file():
            stored=dest.stat().st_size
            if (stream=="radar" and stored==size) or (stream=="camera" and stored>0) or (stream=="lidar" and stored>0 and not stored%24):
                return (stamp,stream,str(dest.relative_to(output))),stored
        if shutil.disk_usage(output).free < 2*2**30:
            raise OSError("Boreas download requires at least 2 GiB remaining disk space")
        try:
            data=get(key,size=size)
        except (requests.RequestException, OSError) as error:
            raise requests.RequestException(f"{key}: {error}") from error
        if stream=="camera":
            with Image.open(BytesIO(data)) as image:
                if image.size!=(2448,2048):
                    raise ValueError(f"unexpected camera size for {key}")
                target=BytesIO()
                image.convert("RGB").resize(CAMERA_SIZE, Image.Resampling.LANCZOS).save(target,format="JPEG",quality=87)
                data=target.getvalue()
        elif stream=="lidar":
            raw=np.frombuffer(data,dtype="<f4").reshape(-1,6)
            xyz=raw[:,:3] @ lidar_rotation.T
            xyz[:,2]+=EGO_HEIGHT_OFFSET
            crop=np.flatnonzero((xyz[:,0]>=-15)&(xyz[:,0]<90)&(np.abs(xyz[:,1])<45)&(xyz[:,2]>-4)&(xyz[:,2]<8))
            keep=crop[::3]
            cloud=raw[keep].copy()
            cloud[:,:3]=xyz[keep]
            if not len(cloud):
                raise ValueError(f"empty calibrated LiDAR ROI for {key}")
            data=cloud.tobytes()
        put(dest,data)
        return (stamp,stream,str(dest.relative_to(output))),len(data)

    manifest=[]
    with ThreadPoolExecutor(max_workers=workers) as pool:
        # Refill slots as they finish. One slow S3 object must not idle the whole batch.
        todo=iter(sensors)
        pending=set()
        failed=[]
        while True:
            while len(pending)<workers*2:
                event=next(todo,None)
                if event is None:
                    break
                pending.add(pool.submit(fetch,event))
            if not pending:
                break
            done,pending=wait(pending,return_when=FIRST_COMPLETED)
            for task in done:
                try:
                    row,size=task.result()
                except requests.RequestException as exc:
                    failed.append(str(exc))
                    print(f"Remote object unavailable: {exc}",flush=True)
                    continue
                manifest.append(row)
                used+=size
                if len(manifest)%50==0 or len(manifest)==len(sensors):
                    print(f"Prepared source members {len(manifest)}/{len(sensors)}",flush=True)
        if failed:
            raise OSError(f"{len(failed)} transfers failed. Rerun to resume. First error: {failed[0]}")
    manifest.extend(state)
    manifest.sort()
    counts=Counter(row[1] for row in manifest)
    rates={}
    for sensor in counts:
        stamps=[row[0] for row in manifest if row[1]==sensor]
        rates[sensor]=(len(stamps)-1)*1e6/(stamps[-1]-stamps[0]) if stamps[-1]>stamps[0] else 0
    metadata={"dataset":"Boreas (UTIAS ASRL)", "sequence":sequence, "label":"完整公开序列",
              "coverage":"full",
              "source_offset_s":0,"source_limit_s":0,"duration_s":(manifest[-1][0]-manifest[0][0])/1e6,
              "source":BUCKET+sequence, "license":"CC BY 4.0", "counts":counts,"rates_hz":rates,
              "point_frame":"ego x forward, y left, z up", "lidar_profile":"ROI x [-15,90) m, |y| < 45 m, z (-4,8) m; retain every third return in the ROI",
              "camera_profile":"1224×1024 JPEG, original exposure timestamps",
              "radar_profile":"original polar PNG, calibrated intensity geometry, no Doppler estimation",
              "state":"native post-processed Applanix in sensor time range", "sensor_disk_bytes":used}
    put(output/"source.json",(json.dumps(metadata,ensure_ascii=False,indent=2)+"\n").encode())
    put(output/"manifest.tsv","".join("\t".join(map(str,row))+"\n" for row in manifest).encode())
    verify(output, sequence)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, nargs="?")
    source=parser.add_mutually_exclusive_group()
    source.add_argument("--route", choices=ROUTES)
    source.add_argument("--sequence",choices=ROUTES.values())
    parser.add_argument("--workers",type=int,default=12)
    parser.add_argument("--verify",action="store_true",help="verify local files without network access")
    args=parser.parse_args()
    if not 1<=args.workers<=32:
        parser.error("worker count must be between 1 and 32")
    sequence=args.sequence or ROUTES[args.route or "A"]
    output=args.output or Path(__file__).resolve().parents[1]/"data/boreas"/sequence
    if args.verify:
        verify(output,sequence)
    else:
        prepare(output,sequence,args.workers)
