"""Independent reader used by recording verification and algorithm regression."""
import hashlib
import struct
import zlib

HEADER = struct.Struct("<IIQQQII")
U32 = struct.Struct("<I")
TYPES = ("camera", "lidar", "radar", "state")
MAX_BYTES = 14*1024*1024


def read_capture(path, consume):
    previous = [0]*len(TYPES)
    with path.open("rb") as recording:
        magic = recording.read(8)
        if magic == b"DRVLOG02":
            length, = U32.unpack(exact(recording, U32.size))
            if length > 4096:
                raise ValueError("invalid calibration size")
            calibration = exact(recording, length)
        elif magic == b"DRVLOG01":
            calibration = b""
        else:
            raise ValueError("invalid capture magic")
        while block := recording.read(HEADER.size):
            if len(block) != HEADER.size:
                raise ValueError("truncated capture header")
            kind_magic, kind, seq, utc, sent, size, flags = HEADER.unpack(block)
            if (kind_magic != 0x44524956 or kind >= len(TYPES) or size < 1 or size > MAX_BYTES
                    or seq <= previous[kind] or sent <= 0):
                raise ValueError("invalid capture frame header")
            previous[kind] = seq
            payload = exact(recording, size)
            crc, = U32.unpack(exact(recording, U32.size))
            if zlib.crc32(payload) != crc:
                raise ValueError(f"CRC mismatch at {TYPES[kind]}/{seq}")
            consume(TYPES[kind], seq, utc, flags, payload)
        if not any(previous):
            raise ValueError("empty capture")
    return magic, calibration


def exact(recording, size):
    data = recording.read(size)
    if len(data) != size:
        raise ValueError("truncated capture")
    return data


def fingerprint_capture(path):
    frames = {stream: [] for stream in TYPES}

    def fingerprint(stream, seq, utc, flags, body):
        frames[stream].append([seq, utc, flags, len(body), hashlib.sha256(body).hexdigest()])

    magic, calibration = read_capture(path, fingerprint)
    return magic, calibration, frames
