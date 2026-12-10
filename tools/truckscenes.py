#!/usr/bin/env python3
"""Prepare one MAN TruckScenes scene with HTTP byte ranges and standard-library Python."""
import argparse
from bisect import bisect_left
from concurrent.futures import ThreadPoolExecutor
import io
import json
import math
from pathlib import Path, PurePosixPath
import struct
import tempfile
import time
import urllib.request
import zipfile
import zlib

ARCHIVE = "https://man-truckscenes.s3.eu-central-1.amazonaws.com/release/mini/"
METADATA = ARCHIVE + "man-truckscenes_metadata_v1.2-mini.zip"
SENSORS = ARCHIVE + "man-truckscenes_sensordata_v1.2-mini.zip"

CAMERA = "CAMERA_LEFT_FRONT"
LIDAR = "LIDAR_TOP_FRONT"
RADARS = ("RADAR_RIGHT_FRONT", "RADAR_LEFT_FRONT", "RADAR_RIGHT_SIDE", "RADAR_LEFT_SIDE",
          "RADAR_RIGHT_BACK", "RADAR_LEFT_BACK")
LIDARS = (LIDAR, "LIDAR_TOP_LEFT", "LIDAR_TOP_RIGHT")
PRESETS = Path(__file__).resolve().parents[1]/"config/truckscenes.json"
RADAR_MAGIC = b"DCR1"
MAX_MEMBER = 16 * 1024 * 1024


def fetch(url, byte_range=None, size=None):
    headers = {}
    if byte_range:
        first, last = byte_range
        headers["Range"] = f"bytes={first}-{last}"
        # The query also distinguishes ranges for HTTP caches.
        url += f"?driveipc-range={first}-{last}"
    for attempt in range(3):
        try:
            with urllib.request.urlopen(urllib.request.Request(url, headers=headers), timeout=35) as reply:
                if byte_range and (reply.status != 206 or
                                   reply.headers.get("Content-Range") != f"bytes {first}-{last}/{size}"):
                    raise ValueError("Official server did not honor the requested ZIP byte range")
                contents = reply.read()
                if byte_range and len(contents) != last - first + 1:
                    raise OSError("short byte range")
                return contents
        except OSError:
            if attempt == 2:
                raise
            time.sleep(attempt + 1)


class RemoteZip(io.RawIOBase):
    """Seekable ZIP directory source with bounded reads. Sensor objects are fetched separately."""

    def __init__(self, url):
        self.url = url
        with urllib.request.urlopen(urllib.request.Request(url, method="HEAD"), timeout=25) as reply:
            self.size = int(reply.headers["Content-Length"])
        self.position = 0
        self.cache = b""
        self.base = 0

    def seekable(self):
        return True

    def readable(self):
        return True

    def tell(self):
        return self.position

    def seek(self, offset, whence=0):
        self.position = (0, self.position, self.size)[whence] + offset
        if self.position < 0:
            raise ValueError("negative ZIP offset")
        return self.position

    def read(self, size=-1):
        start = self.position
        end = min(self.size, start + size) if size >= 0 else self.size
        count = end - start
        if count <= 0:
            return b""
        if count > 32 * 1024 * 1024:
            raise ValueError("oversized ZIP directory request")
        if not self.base <= start or end > self.base + len(self.cache):
            self.base = max(0, start - 32768)
            last = min(self.size, max(end, self.base + 131072)) - 1
            self.cache = fetch(self.url, (self.base, last), self.size)
        self.position = end
        return self.cache[start - self.base:end - self.base]


def member_index():
    source = RemoteZip(SENSORS)
    with zipfile.ZipFile(source) as archive:
        entries = sorted(archive.infolist(), key=lambda entry: entry.header_offset)
        files = {}
        for index, entry in enumerate(entries):
            ending = entries[index + 1].header_offset if index + 1 < len(entries) else archive.start_dir
            key = PurePosixPath(entry.filename)
            # Keep the samples/... or sweeps/... suffix independent of the ZIP root.
            for group in ("samples", "sweeps"):
                if group in key.parts and not entry.is_dir():
                    offset = key.parts.index(group)
                    files[str(PurePosixPath(*key.parts[offset:]))] = (entry, ending)
                    break
        return source.size, files


def unpack_member(entry, data):
    if entry.file_size > MAX_MEMBER or len(data) < 30:
        raise ValueError(f"Invalid ZIP member size for {entry.filename}")
    magic, _, flags, method, _, _, _, _, _, name_len, extra_len = struct.unpack_from("<4s5H3I2H", data)
    if magic != b"PK\x03\x04" or flags & 1 or method != entry.compress_type:
        raise ValueError(f"Invalid ZIP member header for {entry.filename}")
    start = 30 + name_len + extra_len
    block = data[start:start + entry.compress_size]
    if len(block) != entry.compress_size:
        raise ValueError(f"Truncated ZIP member {entry.filename}")
    if method == zipfile.ZIP_STORED:
        result = block
    elif method == zipfile.ZIP_DEFLATED:
        decoder = zlib.decompressobj(-15)
        result = decoder.decompress(block, entry.file_size + 1)
        if not decoder.eof:
            raise ValueError("Invalid ZIP deflate stream")
    else:
        raise ValueError(f"Unsupported ZIP compression {method}")
    if len(result) != entry.file_size or (zlib.crc32(result) & 0xffffffff) != entry.CRC:
        raise ValueError(f"ZIP CRC or length mismatch: {entry.filename}")
    return result


def member_batches(index, keys):
    collection = sorted((index[key][0].header_offset, index[key][1], key, index[key][0]) for key in set(keys))
    group = []
    for item in collection:
        start, end, _, entry = item
        if not 0 < end - start <= MAX_MEMBER or entry.file_size > MAX_MEMBER:
            raise ValueError(f"Unexpected ZIP entry range for {entry.filename}")
        if group and (start - group[-1][1] > 96 * 1024 or end - group[0][0] > 6 * 1024 * 1024):
            yield group
            group = []
        group.append(item)
    if group:
        yield group


def extract_batch(size, group):
    first = group[0][0]
    payload = fetch(SENSORS, (first, group[-1][1] - 1), size)
    return [(key, unpack_member(entry, payload[start-first:end-first])) for start, end, key, entry in group]


def table(archive, name):
    return json.loads(archive.read(next(n for n in archive.namelist() if n.endswith(f"/{name}.json"))))


def indexed(rows):
    return {row["token"]: row for row in rows}


def metadata(cache):
    names = ("scene", "sample", "sample_annotation", "sensor", "calibrated_sensor", "sample_data",
             "ego_pose", "ego_motion_chassis", "instance", "category")
    if cache.is_file():
        try:
            with zipfile.ZipFile(cache) as archive:
                return {name:table(archive,name) for name in names}
        except (zipfile.BadZipFile, UnicodeError, ValueError, StopIteration):
            pass
    contents = fetch(METADATA)
    with zipfile.ZipFile(io.BytesIO(contents)) as archive:
        tables = {name:table(archive,name) for name in names}
    with tempfile.NamedTemporaryFile(dir=cache.parent, delete=False) as staged:
        pending = Path(staged.name)
        try:
            staged.write(contents)
            staged.close()
            pending.replace(cache)
        finally:
            pending.unlink(missing_ok=True)
    return tables


def rotate(q, point):
    w, i, j, k = q
    x, y, z = point
    tx, ty, tz = 2*(j*z-k*y), 2*(k*x-i*z), 2*(i*y-j*x)
    return (x+w*tx+j*tz-k*ty, y+w*ty+k*tx-i*tz, z+w*tz+i*ty-j*tx)


def inverse(q):
    return (q[0], -q[1], -q[2], -q[3])


def yaw(q):
    w, x, y, z = q
    return math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))


def rotation(q):
    x, y, z = (rotate(q, point) for point in ((1,0,0),(0,1,0),(0,0,1)))
    return ((x[0],y[0],z[0]),(x[1],y[1],z[1]),(x[2],y[2],z[2]))


def transform(m, t, x, y, z):
    a, b, c = m
    return (a[0]*x+a[1]*y+a[2]*z+t[0], b[0]*x+b[1]*y+b[2]*z+t[1], c[0]*x+c[1]*y+c[2]*z+t[2])


def unpack_lzf(encoded, expected):
    out = bytearray()
    data = memoryview(encoded)
    i = 0
    while i < len(data):
        control = data[i]
        i += 1
        if control < 32:
            length = control + 1
            if i + length > len(data) or len(out) + length > expected:
                raise ValueError("invalid LZF literal")
            out.extend(data[i:i+length])
            i += length
            continue
        length = control >> 5
        reference = len(out) - ((control & 31) << 8) - 1
        if length == 7:
            if i >= len(data):
                raise ValueError("truncated LZF length")
            length += data[i]
            i += 1
        if i >= len(data):
            raise ValueError("truncated LZF offset")
        reference -= data[i]
        i += 1
        length += 2
        if reference < 0 or len(out)+length > expected:
            raise ValueError("invalid LZF back-reference")
        pattern = out[reference:reference+length]
        if len(pattern) < length:
            pattern = (pattern * ((length+len(pattern)-1)//len(pattern)))[:length]
        out.extend(pattern)
    if len(out) != expected:
        raise ValueError("invalid LZF decompressed size")
    return out


def parse_pcd(data, requested):
    handle = io.BytesIO(data)
    header = {}
    for _ in range(32):
        line = handle.readline().decode("ascii").strip().split()
        if not line or line[0].startswith("#"):
            continue
        header[line[0]] = line[1:]
        if line[0] == "DATA":
            break
    names = header["FIELDS"]
    sizes = [int(s) for s in header["SIZE"]]
    types = header["TYPE"]
    counts = [int(s) for s in header.get("COUNT", ["1"]*len(names))]
    n = int(header["POINTS"][0])
    stride = sum(a*b for a,b in zip(sizes, counts))
    if n < 0 or n * stride > 48 * 1024 * 1024:
        raise ValueError("Invalid point cloud size")
    buffer = data[handle.tell():]
    blockwise = header["DATA"] == ["binary_compressed"]
    if blockwise:
        packed, actual = struct.unpack_from("<II", buffer)
        if packed != len(buffer)-8 or actual != n*stride:
            raise ValueError("Invalid compressed PCD length")
        buffer = unpack_lzf(buffer[8:], actual)
    elif header["DATA"] != ["binary"] or len(buffer) != n*stride:
        raise ValueError("Unsupported PCD storage format")
    code = {("F",4):"f",("F",8):"d",("U",1):"B",("U",2):"H",("U",4):"I",
            ("U",8):"Q",("I",1):"b",("I",2):"h",("I",4):"i",("I",8):"q"}
    result = {}
    offset = 0
    view = memoryview(buffer)
    for field, width, kind, repeat in zip(names,sizes,types,counts):
        if field in requested:
            fmt = code[(kind,width)]
            if blockwise and repeat == 1:
                result[field] = view[offset*n:(offset+width)*n].cast(fmt)
            else:
                unpack = struct.Struct("<"+fmt)
                result[field] = [unpack.unpack_from(buffer, index*(width*repeat if blockwise else stride)
                                                     + offset*(n if blockwise else 1))[0] for index in range(n)]
        offset += width*repeat
    return n,result


def lidar_frame(data, sensor, pose, reference):
    n, fields = parse_pcd(data, {"x","y","z","intensity"})
    out = bytearray(n*24)
    pack = struct.Struct("<6f").pack_into
    r,t = rotation(sensor["rotation"]),sensor["translation"]
    world = rotation(pose["rotation"])
    ego = rotation(inverse(reference["rotation"]))
    delta = [a-b for a,b in zip(pose["translation"],reference["translation"])]
    if pose["token"] != reference["token"]:
        origin = (0,0,0)
        axes = [transform(ego,origin,*transform(world,origin,*axis)) for axis in zip(*r)]
        r = tuple(zip(*axes))
        t = transform(ego,origin,*transform(world,delta,*t))
    for i, (x,y,z,level) in enumerate(zip(*(fields[name] for name in ("x","y","z","intensity")))):
        a,b,c = transform(r,t,x,y,z)
        pack(out,i*24,a,b,c,level,0.0,0.0)
    return out


def radar_frame(data, sensor, pose, reference):
    vlabels = ("vrel_x","vrel_y","vrel_z")
    _, fields = parse_pcd(data, {"x","y","z","rcs",*vlabels})
    sensor_mat = rotation(sensor["rotation"])
    world_mat = rotation(pose["rotation"])
    target_mat = rotation(inverse(reference["rotation"]))
    t = sensor["translation"]
    delta = [x-y for x,y in zip(pose["translation"],reference["translation"])]
    out = bytearray()
    pack = struct.Struct("<8f").pack
    for x,y,z,vx,vy,vz,rcs in zip(*(fields[name] for name in ("x","y","z",*vlabels,"rcs"))):
        if not all(map(math.isfinite, (x,y,z,vx,vy,vz,rcs))):
            continue
        a,b,c = transform(target_mat,(0,0,0),*transform(world_mat,delta,*transform(sensor_mat,t,x,y,z)))
        ux,uy,uz = transform(target_mat,(0,0,0),*transform(world_mat,(0,0,0),*transform(sensor_mat,(0,0,0),vx,vy,vz)))
        distance = math.sqrt(x*x+y*y+z*z)
        if distance > 0.01:
            radial = (x*vx+y*vy+z*vz)/distance
            out += pack(a,b,c,ux,uy,uz,rcs,radial)
    return out


def dump(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, separators=(",", ":"))+"\n")


def write_calibration(output, tables, sample_ids):
    cameras = {row["token"] for row in tables["sensor"] if row["channel"] == CAMERA}
    calibrated = {row["token"]: row for row in tables["calibrated_sensor"] if row["sensor_token"] in cameras}
    tokens = {row["calibrated_sensor_token"] for row in tables["sample_data"] if row["sample_token"] in sample_ids}
    matches = tokens & calibrated.keys()
    if len(matches) != 1:
        raise ValueError(f"expected one {CAMERA} calibration, got {len(matches)}")
    camera = calibrated[matches.pop()]
    k = camera["camera_intrinsic"]
    transform = rotation(camera["rotation"])
    fields = [k[0][0], k[1][1], k[0][2], k[1][2], *(v for row in transform for v in row), *camera["translation"]]
    pending = output/"calibration.txt.partial"
    pending.write_text("DVCAL01 " + " ".join(format(value, ".17g") for value in fields) + "\n")
    pending.replace(output/"calibration.txt")


def refresh_calibration(output):
    info = json.loads((output/"source.json").read_text())
    if info.get("dataset") != "MAN TruckScenes":
        raise ValueError("calibration refresh requires a prepared TruckScenes scene")
    cache = output/".man-truckscenes-metadata-v1.2-mini.zip"
    tab = metadata(cache if cache.is_file() else output.parent/cache.name)
    scene = next(row for row in tab["scene"] if row["name"] == info["sequence"])
    write_calibration(output, tab, {row["token"] for row in tab["sample"] if row["scene_token"] == scene["token"]})
    print(f"Exported official {CAMERA} calibration to {output/'calibration.txt'}", flush=True)


def write_annotations(output, tab, keyframes, origin):
    frames = {round(frame["timestamp"]):[] for frame in keyframes}
    targets = indexed(tab["instance"])
    categories = indexed(tab["category"])
    by_id = indexed(keyframes)
    for item in tab["sample_annotation"]:
        sample = by_id.get(item["sample_token"])
        if not sample:
            continue
        track = item["instance_token"]
        category = categories[targets[track]["category_token"]]["name"]
        if not category.startswith(("vehicle.","human.pedestrian","pedestrian")):
            continue
        x,y,z = (value-base for value,base in zip(item["translation"],origin))
        width,length,height = item["size"]
        frames[round(sample["timestamp"])].append({"id":track,"x":x,"y":y,"z":z,
            "w":width,"l":length,"h":height,"yaw":yaw(item["rotation"]),"class":category})
    pending = output/"annotations.json.partial"
    dump(pending, {"origin":"MAN TruckScenes official annotations", "schema":2,
                   "frames":[{"utc_us":time,"boxes":boxes} for time,boxes in sorted(frames.items())]})
    pending.replace(output/"annotations.json")
    return len(frames)


def refresh_annotations(output):
    info = json.loads((output/"source.json").read_text())
    if info.get("dataset") != "MAN TruckScenes":
        raise ValueError("annotations refresh requires a prepared TruckScenes scene")
    tab = metadata(output.parent/".man-truckscenes-metadata-v1.2-mini.zip")
    scene = next(row for row in tab["scene"] if row["name"] == info["sequence"])
    samples = sorted((row for row in tab["sample"] if row["scene_token"] == scene["token"]),
                     key=lambda row:row["timestamp"])
    # Keep the same origin as the exported poses and the same time range as the manifest.
    end = max(int(row.split("\t",1)[0]) for row in (output/"manifest.tsv").read_text().splitlines())
    poses = indexed(tab["ego_pose"])
    origin = poses[samples[0]["ego_pose_token"]]["translation"]
    count = write_annotations(output,tab,[row for row in samples if round(row["timestamp"])<=end],origin)
    print(f"Updated {count} authentic 3D annotation frames in {output}",flush=True)


def nearest(rows, times, stamp, tolerance):
    index = bisect_left(times, stamp)
    near = min(rows[max(0,index-1):index+1], key=lambda row:abs(row["timestamp"]-stamp))
    return near if abs(near["timestamp"]-stamp) <= tolerance else None


def prepare(output, name, seconds, workers, label=None):
    if output.exists():
        raise FileExistsError(f"Choose a fresh output directory: {output}")
    output.parent.mkdir(parents=True, exist_ok=True)
    tab = metadata(output.parent/".man-truckscenes-metadata-v1.2-mini.zip")
    scene = next((row for row in tab["scene"] if row["name"] == name or row["token"] == name), None)
    if not scene:
        raise ValueError(f"Unknown mini scene: {name}")
    samples = sorted((row for row in tab["sample"] if row["scene_token"] == scene["token"]), key=lambda r:r["timestamp"])
    origin = samples[0]["timestamp"]
    keyframes = [row for row in samples if row["timestamp"] < origin+seconds*1e6]
    ids = {row["token"] for row in samples}
    end = min(samples[-1]["timestamp"] + 250000, origin + int(seconds*1e6))
    sensor, cal = indexed(tab["sensor"]), indexed(tab["calibrated_sensor"])
    poses = indexed(tab["ego_pose"])
    motion = indexed(tab["ego_motion_chassis"])
    selected = {channel:[] for channel in (CAMERA,*LIDARS,*RADARS)}
    for row in tab["sample_data"]:
        if row["sample_token"] not in ids or not origin <= row["timestamp"] < end:
            continue
        channel = sensor[cal[row["calibrated_sensor_token"]]["sensor_token"]]["channel"]
        if channel in selected:
            selected[channel].append(row)
    for channel, rows in selected.items():
        if not rows:
            raise ValueError(f"Missing selected channel {channel}")
        rows.sort(key=lambda row:row["timestamp"])
    print(f"Selected {scene['name']}: " + ", ".join(f"{key} {len(rows)}" for key,rows in selected.items()), flush=True)
    size, catalog = member_index()
    lookup = {row["filename"]:row for group in selected.values() for row in group}
    groups = list(member_batches(catalog,lookup))
    byte_count = sum(group[-1][1]-group[0][0] for group in groups)
    print(f"Downloading {len(lookup)} official ZIP members ({byte_count/1048576:.1f} MiB in {len(groups)} ranges)", flush=True)
    with tempfile.TemporaryDirectory(dir=output.parent, prefix=".truckscenes-") as scratch:
        root = Path(scratch)/"scene"
        for kind in ("camera","lidar","radar","state"):
            (root/kind).mkdir(parents=True)
        root_pose = poses[keyframes[0]["ego_pose_token"]]
        start_translation = root_pose["translation"]
        manifest = []
        raw = {}
        done = 0
        # Keep only a bounded number of HTTP batches in memory.
        with ThreadPoolExecutor(max_workers=workers) as work:
            for pos in range(0,len(groups),workers*2):
                for results in work.map(lambda group:extract_batch(size,group), groups[pos:pos+workers*2]):
                    for key,data in results:
                        row = lookup[key]
                        stamp = round(row["timestamp"])
                        calibration = cal[row["calibrated_sensor_token"]]
                        channel = sensor[calibration["sensor_token"]]["channel"]
                        if channel == CAMERA:
                            dst = f"camera/{stamp}.jpg"
                            if not data.startswith(b"\xff\xd8"):
                                raise ValueError("Expected original JPEG")
                            (root/dst).write_bytes(data)
                            manifest.append((stamp,"camera",dst))
                        else:
                            raw[key] = data
                        done += 1
                        if done % 80 == 0 or done == len(lookup):
                            print(f"Prepared source members {done}/{len(lookup)}", flush=True)

        timestamps = {channel:[row["timestamp"] for row in selected[channel]] for channel in (*LIDARS,*RADARS)}
        matching = {}
        for kind,channels,tolerance,convert in (("lidar",LIDARS,35000,lidar_frame),("radar",RADARS,30000,radar_frame)):
            total = {channel:0 for channel in channels}
            for row in selected[channels[0]]:
                stamp = round(row["timestamp"])
                reference = poses[row["ego_pose_token"]]
                bundle = bytearray()
                for channel in channels:
                    near = row if channel == channels[0] else nearest(selected[channel],timestamps[channel],stamp,tolerance)
                    if near is None:
                        continue
                    total[channel] += 1
                    bundle.extend(convert(raw[near["filename"]],cal[near["calibrated_sensor_token"]],
                                          poses[near["ego_pose_token"]],reference))
                payload = RADAR_MAGIC+struct.pack("<I",len(bundle)//32)+bundle if kind=="radar" else bundle
                dst = f"{kind}/{stamp}.bin"
                (root/dst).write_bytes(payload)
                manifest.append((stamp,kind,dst))
            if not all(total.values()):
                raise ValueError(f"{kind} channels could not be time-aligned: {total}")
            matching[kind] = total
            for channel in channels:
                for row in selected[channel]:
                    del raw[row["filename"]]

        # Use the published ~100 Hz chassis records, aligned to nearby official ego poses.
        state_rows = sorted((item for item in motion.values() if origin <= item["timestamp"] < end),
                            key=lambda item:item["timestamp"])
        pose_rows = sorted((item for item in poses.values() if origin-12000 <= item["timestamp"] <= end+12000),
                           key=lambda item:item["timestamp"])
        pose_times = [item["timestamp"] for item in pose_rows]
        state_times = set()
        for state in state_rows:
            stamp = round(state["timestamp"])
            pose = nearest(pose_rows,pose_times,stamp,12000)
            if pose is None or stamp in state_times:
                continue
            p = [a-b for a,b in zip(pose["translation"],start_translation)]
            speed = math.sqrt(sum(state[key]**2 for key in ("vx","vy","vz")))
            dst = f"state/{stamp}.bin"
            (root/dst).write_bytes(struct.pack("<5d",*p,speed,yaw(pose["rotation"])))
            manifest.append((stamp,"state",dst))
            state_times.add(stamp)
        annotations = write_annotations(root,tab,keyframes,start_translation)
        write_calibration(root, tab, ids)
        turns = [yaw(poses[row["ego_pose_token"]]["rotation"]) for row in keyframes]
        turn = sum(abs(math.remainder(b-a,2*math.pi)) for a,b in zip(turns,turns[1:]))
        counts = {kind:sum(row[1]==kind for row in manifest) for kind in ("camera","lidar","radar","state")}
        by_kind = {kind:sorted(stamp for stamp,stream,_ in manifest if stream==kind) for kind in counts}
        rates = {kind:round((len(t)-1)*1e6/(t[-1]-t[0]),3) for kind,t in by_kind.items() if len(t)>1}
        info = {"label":label or scene["name"],"rates_hz":rates,"dataset":"MAN TruckScenes","version":"v1.2-mini","sequence":scene["name"],
                "description":scene["description"],"license":"CC BY-NC-SA 4.0","source":ARCHIVE,
                "camera_channel":CAMERA,"lidar_channels":list(LIDARS),"radar_channels":list(RADARS),
                "paired_frames_by_channel":matching,
                "state":"native chassis time; nearest official ego pose within 12 ms; local ENU origin",
                "point_frame":"ego x forward, y left, z up","lidar_fields":"calibrated XYZ and intensity",
                "radar_velocity":"signed uncorrected relative radial speed (m/s)",
                "counts":counts,"duration_s":(max(row[0] for row in manifest)-min(row[0] for row in manifest))/1e6,
                "absolute_yaw_change_deg":math.degrees(turn),"annotations_keyframes":annotations}
        dump(root/"source.json",info)
        (root/"manifest.tsv").write_text("".join(f"{stamp}\t{kind}\t{file}\n" for stamp,kind,file in sorted(manifest)))
        root.rename(output)
    print(json.dumps(info, ensure_ascii=False), flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    choice = parser.add_mutually_exclusive_group()
    choice.add_argument("--scene")
    choice.add_argument("--preset", choices=[item["id"] for item in json.loads(PRESETS.read_text())["scenes"]])
    choice.add_argument("--refresh-annotations",action="store_true",help="add 3D dimensions to existing local annotations")
    choice.add_argument("--refresh-calibration",action="store_true",help="export camera calibration without re-downloading sensor data")
    parser.add_argument("--seconds", type=float, default=20)
    parser.add_argument("--workers", type=int, default=12)
    args = parser.parse_args()
    if not 1 <= args.seconds <= 20 or not 1 <= args.workers <= 16:
        parser.error("seconds must be 1–20 and workers 1–16")
    if args.refresh_annotations:
        refresh_annotations(args.output)
    elif args.refresh_calibration:
        refresh_calibration(args.output)
        raise SystemExit(0)
    presets = json.loads(PRESETS.read_text())
    selection = next((item for item in presets["scenes"] if item["id"] == (args.preset or presets["default"])),None)
    prepare(args.output,args.scene or selection["scene"],args.seconds,args.workers,
            selection["label"] if not args.scene else None)
