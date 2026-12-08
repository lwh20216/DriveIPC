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
SCENE = "scene-fb64d203d417452f830ca73efed80c41-11"
CAMERA = "CAMERA_LEFT_FRONT"
LIDAR = "LIDAR_TOP_FRONT"
RADARS = ("RADAR_RIGHT_FRONT", "RADAR_LEFT_FRONT")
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


def metadata():
    with zipfile.ZipFile(io.BytesIO(fetch(METADATA))) as archive:
        return {name: table(archive, name) for name in ("scene", "sample", "sample_annotation",
                 "sensor", "calibrated_sensor", "sample_data", "ego_pose", "ego_motion_chassis",
                 "instance", "category")}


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


def lidar_frame(data, sensor):
    n, fields = parse_pcd(data, {"x","y","z","intensity"})
    out = bytearray(n*24)
    pack = struct.Struct("<6f").pack_into
    r,t = rotation(sensor["rotation"]),sensor["translation"]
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


def prepare(output, name, seconds, workers):
    tab = metadata()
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
    selected = {channel:[] for channel in (CAMERA,LIDAR,*RADARS)}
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
    if output.exists():
        raise FileExistsError(f"Choose a fresh output directory: {output}")
    output.parent.mkdir(parents=True, exist_ok=True)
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
        saved_radars = {}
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
                        elif channel == LIDAR:
                            dst = f"lidar/{stamp}.bin"
                            (root/dst).write_bytes(lidar_frame(data,calibration))
                            manifest.append((stamp,"lidar",dst))
                        else:
                            saved_radars[key] = data
                        done += 1
                        if done % 40 == 0 or done == len(lookup):
                            print(f"Prepared source members {done}/{len(lookup)}", flush=True)
        left_rows = selected[RADARS[1]]
        left_times = [row["timestamp"] for row in left_rows]
        radar_pairs = 0
        for row in selected[RADARS[0]]:
            stamp = round(row["timestamp"])
            near = bisect_left(left_times,stamp)
            candidates = left_rows[max(0,near-1):near+1]
            other = min(candidates, key=lambda x:abs(x["timestamp"]-stamp))
            rows = (row,other) if abs(other["timestamp"]-stamp) <= 40000 else (row,)
            radar_pairs += len(rows)==2
            pose = poses[row["ego_pose_token"]]
            body = b"".join(radar_frame(saved_radars[x["filename"]],cal[x["calibrated_sensor_token"]],
                                       poses[x["ego_pose_token"]],pose) for x in rows)
            dst = f"radar/{stamp}.bin"
            (root/dst).write_bytes(RADAR_MAGIC+struct.pack("<I",len(body)//32)+body)
            manifest.append((stamp,"radar",dst))

        # Use the published vehicle-state records paired with front LiDAR sweeps.
        state_times = set()
        for row in selected[LIDAR]:
            pose = poses[row["ego_pose_token"]]
            state = motion[row["ego_motion_chassis_token"]]
            stamp = round(pose["timestamp"])
            p = [a-b for a,b in zip(pose["translation"],start_translation)]
            speed = math.sqrt(sum(state[key]**2 for key in ("vx","vy","vz")))
            if stamp not in state_times:
                dst = f"state/{stamp}.bin"
                (root/dst).write_bytes(struct.pack("<5d",*p,speed,yaw(pose["rotation"])))
                manifest.append((stamp,"state",dst))
                state_times.add(stamp)
        annotations, targets = {}, indexed(tab["instance"])
        categories = indexed(tab["category"])
        key_by_id = indexed(keyframes)
        for item in tab["sample_annotation"]:
            sample = key_by_id.get(item["sample_token"])
            if not sample:
                continue
            category = categories[targets[item["instance_token"]]["category_token"]]["name"]
            if not category.startswith(("vehicle.","human.pedestrian", "pedestrian")):
                continue
            p = [x-y for x,y in zip(item["translation"],start_translation)]
            size = item["size"]
            annotations.setdefault(round(sample["timestamp"]), []).append(
                {"x":p[0],"y":p[1],"w":size[0],"l":size[1],"yaw":yaw(item["rotation"]),"class":category})
        dump(root/"annotations.json", {"origin":"MAN TruckScenes official annotations",
                                       "frames":[{"utc_us":stamp,"boxes":boxes} for stamp,boxes in sorted(annotations.items())]})
        turns = [yaw(poses[row["ego_pose_token"]]["rotation"]) for row in keyframes]
        turn = sum(abs(math.remainder(b-a,2*math.pi)) for a,b in zip(turns,turns[1:]))
        counts = {kind:sum(row[1]==kind for row in manifest) for kind in ("camera","lidar","radar","state")}
        info = {"dataset":"MAN TruckScenes","version":"v1.2-mini","sequence":scene["name"],
                "description":scene["description"],"license":"CC BY-NC-SA 4.0","source":ARCHIVE,
                "camera_channel":CAMERA,"lidar_channel":LIDAR,"radar_channels":list(RADARS),
                "radar_pairs_within_40_ms":radar_pairs,"state":"official ego pose and chassis velocity; local ENU origin",
                "point_frame":"ego x forward, y left, z up","lidar_fields":"calibrated XYZ and intensity",
                "radar_velocity":"signed uncorrected relative radial speed (m/s)",
                "counts":counts,"duration_s":(max(row[0] for row in manifest)-min(row[0] for row in manifest))/1e6,
                "absolute_yaw_change_deg":math.degrees(turn),"annotations_keyframes":len(annotations)}
        dump(root/"source.json",info)
        (root/"manifest.tsv").write_text("".join(f"{stamp}\t{kind}\t{file}\n" for stamp,kind,file in sorted(manifest)))
        root.rename(output)
    print(json.dumps(info, ensure_ascii=False), flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--scene", default=SCENE)
    parser.add_argument("--seconds", type=float, default=20)
    parser.add_argument("--workers", type=int, default=12)
    args = parser.parse_args()
    if not 1 <= args.seconds <= 20 or not 1 <= args.workers <= 16:
        parser.error("seconds must be 1–20 and workers 1–16")
    prepare(args.output, args.scene, args.seconds, args.workers)
