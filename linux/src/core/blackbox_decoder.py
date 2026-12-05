# core/blackbox_decoder.py
"""
Post-flight decoder for the onboard UAVX Blackbox raw SD image.

This is deliberately independent of the telemetry path: no FrameDecoder, no
packet_parser, no Qt. The image is a linear byte stream written by the FC in
512-byte sectors, with a 512-byte header followed by back-to-back records:

    u32 seq | u64 time_us | u8 type | u8 flags | u16 length | payload | u32 CRC

CRC-32 is reflected IEEE-802.3 (poly 0xEDB88320, init/final 0xFFFFFFFF),
identical to the FC implementation. Decoding stops at the first bad or
incomplete record: that is the log end after power loss, not an error to
repair. Sequence gaps are reported as explicit drops and are never filled in.

The field names reuse tag-13/14/82/83 telemetry semantics but not the wire
packets. Every three-axis array is ordered pitch, roll, yaw (ePitch=0).

The FC-side format authority is
UAVXArmQ/wiki/Session_Report_BlackboxLogger_Nov30.md.
"""

import binascii
import os
import struct
from array import array
from dataclasses import dataclass, field

MAGIC = b"UAVXBB01"
VERSION = 1
SECTOR = 512
HEADER_SIZE = SECTOR
P_LEN, S_LEN, E_LEN = 184, 224, 10
P_SIZE, S_SIZE, E_SIZE = 16 + P_LEN + 4, 16 + S_LEN + 4, 16 + E_LEN + 4
RATE_HZ = 500

MANIFEST_MAGIC = b"UAVXBBID"
MANIFEST_VERSION = 1
MANIFEST_COPY_BLOCKS = 8
MANIFEST_COPY_SIZE = MANIFEST_COPY_BLOCKS * SECTOR
MANIFEST_SLOTS = 64
MANIFEST_HEADER_SIZE = 16
MANIFEST_ENTRY_SIZE = 36

TYPE_P, TYPE_S, TYPE_E = 0x50, 0x53, 0x45
TYPE_NAMES = {TYPE_P: "P", TYPE_S: "S", TYPE_E: "E"}

EVENT_NAMES = {
    1: "ARM", 2: "DISARM", 3: "MODE", 4: "FAILSAFE",
    5: "GPS_FIX_LOSS", 6: "MAG_DISAGREE", 7: "EXCESS_LIFT",
    8: "BUFFER_DROP", 9: "CARD_STOP", 10: "LOG_END",
}

_HEADER = struct.Struct("<8sHHHHIIIIII32sIQ")
_REC = struct.Struct("<IQBBH")
_P = struct.Struct("<4f" + "3f" * 8 + "2f8f6f4H")
_S = struct.Struct("<4f2i4f4f2i6f4f3f8f7f5I10B3I2HBx")
_E = struct.Struct("<HHHI")


@dataclass(frozen=True)
class Header:
    version: int
    record_size: int
    rate_hz: int
    flags: int
    param_crc: int
    af_type: int
    cfg: tuple
    config_magic: int
    airframe_name: str
    start_block: int
    start_us: int


@dataclass(frozen=True)
class Frame:
    seq: int
    time_us: int
    kind: int
    flags: int
    payload: dict
    offset: int

    @property
    def type_name(self):
        return TYPE_NAMES.get(self.kind, "?")


@dataclass(frozen=True)
class Drop:
    last_seq: int
    next_seq: int
    time_us: int


@dataclass(frozen=True)
class FlightEntry:
    id: int
    start_block: int
    length_blocks: int
    status: int
    start_us: int
    end_us: int

    @property
    def status_name(self):
        return {0: "FREE", 1: "OPEN", 2: "CLOSED", 3: "ABANDONED"}.get(
            self.status, f"?{self.status}")


@dataclass(frozen=True)
class Manifest:
    generation: int
    copy: int
    entries: tuple

    def flights(self):
        return tuple(e for e in self.entries if e.status != 0)


@dataclass(frozen=True)
class BlackboxLog:
    header: Header
    frames: list = field(default_factory=list)
    drops: list = field(default_factory=list)
    complete: bool = False
    end_offset: int = 0
    error: str = ""

    @property
    def duration_us(self):
        if not self.frames:
            return 0
        return self.frames[-1].time_us - self.frames[0].time_us

    def events(self):
        return [f for f in self.frames if f.kind == TYPE_E]


class DecodeError(ValueError):
    pass


class FileImage:
    """Read-only seek-backed image; no mmap and no whole-file copy."""

    def __init__(self, fh):
        self.fh = fh
        self.size = os.fstat(fh.fileno()).st_size

    def __len__(self):
        return self.size

    def __getitem__(self, key):
        if isinstance(key, slice):
            start, stop, step = key.indices(self.size)
            if step != 1 or stop < start:
                return b""
            self.fh.seek(start)
            return self.fh.read(stop - start)
        if key < 0:
            key += self.size
        if not 0 <= key < self.size:
            raise IndexError(key)
        self.fh.seek(key)
        return self.fh.read(1)


def crc32(data):
    return binascii.crc32(data) & 0xFFFFFFFF


def _header_fields(data, offset=0):
    (magic, version, hsize, rsize, rate, flags, pcrc, aft, cfg0, cfg1,
     cmagic, name, block, start_us) = _HEADER.unpack(
        data[offset:offset + _HEADER.size])
    if magic != MAGIC:
        raise DecodeError(f"bad magic {magic!r}")
    if version != VERSION:
        raise DecodeError(f"unsupported version {version}")
    if hsize != HEADER_SIZE:
        raise DecodeError(f"bad header size {hsize}")
    if rsize != P_SIZE:
        raise DecodeError(f"bad fast record size {rsize}")
    if rate != RATE_HZ:
        raise DecodeError(f"unsupported rate {rate}")
    want = crc32(data[offset:offset + 84])
    got = struct.unpack("<I", data[offset + 84:offset + 88])[0]
    if want != got:
        raise DecodeError(f"header CRC {got:08x} != {want:08x}")
    return Header(version, rsize, rate, flags, pcrc, aft, (cfg0, cfg1),
                  cmagic, name.split(b"\0", 1)[0].decode("ascii", "replace"),
                  block, start_us)


def _payload(kind, raw):
    if kind == TYPE_P:
        v = _P.unpack(raw)
        return {
            "q": v[0:4], "rate": v[4:7], "rate_des": v[7:10],
            "att_des": v[10:13], "int_e": v[13:16], "d_term": v[16:19],
            "angle": v[19:22], "acc": v[22:25], "out": v[25:28],
            "throttle": v[28], "desired_throttle": v[29],
            "actuator": v[30:38], "alt": v[38], "roc": v[39],
            "desired_alt": v[40], "alt_hold": v[41], "tilt_ff": v[42],
            "acc_conf": v[43], "rc": v[44:48],
        }
    if kind == TYPE_S:
        v = _S.unpack(raw)
        return {
            "battery": v[0:4], "lat": v[4], "lon": v[5],
            "gps_alt": v[6], "gps_altitude": v[7],
            "gps_speed": v[8], "cog": v[9], "gps_acc": v[10:14],
            "gps_raw_pos": v[14:16], "nav_dist": v[16],
            "nav_bearing": v[17], "wp_bearing": v[18],
            "cross_track": v[19], "nav_pos_e": v[20:22],
            "heading": v[22], "desired_heading": v[23],
            "mag_heading": v[24], "mag_var": v[25],
            "nav_corr": v[26:28], "yaw_error": v[28],
            "baro": v[29:32], "rf_alt": v[32],
            "cruise_throttle_ff": v[33], "batt_thr_ff": v[34],
            "desired_alt": v[35], "stick_throttle": v[36],
            "kf": v[37:41], "imu_temperature": v[41],
            "fw_glide_angle": v[42], "gps_dt": v[43],
            "gps_hw_version": v[44], "nav_timeout_ms": v[45],
            "gps_rx_bytes": v[46], "gps_rx_packets": v[47],
            "gps_rx_drops": v[48], "state": v[49], "alarm_state": v[50],
            "sats": v[51], "fix": v[52], "nav_state": v[53],
            "wp": v[54], "ubx_major": v[55], "port_wired": v[56],
            "throttle_rule": v[57], "throttle_cut_open": v[58],
            "cfg": v[59:61], "param_crc": v[61],
            "cal_flags": v[62], "drops": v[63], "card_stop": v[64],
        }
    eid, prev, new, value = _E.unpack(raw)
    return {"event": eid, "event_name": EVENT_NAMES.get(eid, str(eid)),
            "prev": prev, "new": new, "value": value}


def _zero_tail(image, start, end):
    """First byte of a trailing all-zero run, scanned in bounded chunks."""
    tail = end
    while tail > start:
        n = min(tail - start, 65536)
        chunk = image[tail - n:tail]
        stripped = len(chunk) - len(chunk.rstrip(b"\0"))
        if stripped < n:
            return tail - stripped
        tail -= n
    return start


def _records(image, offset, end, state):
    """Yield validated records; stop at a torn tail and report why."""
    off = offset + HEADER_SIZE
    tail = _zero_tail(image, offset, end)
    expected, last = None, None
    drops = []
    state["drops"] = drops
    state["error"] = ""

    while off < end:
        left = end - off
        if off >= tail:
            break
        if left < _REC.size:
            state["error"] = f"incomplete record header at {off} ({left} B)"
            break
        seq, tus, kind, flags, plen = _REC.unpack(image[off:off + _REC.size])
        if kind not in TYPE_NAMES:
            state["error"] = f"unknown record type 0x{kind:02x} at {off}"
            break
        want_len = {TYPE_P: P_LEN, TYPE_S: S_LEN, TYPE_E: E_LEN}[kind]
        if plen != want_len:
            state["error"] = f"record {seq} length {plen} != {want_len} at {off}"
            break
        total = _REC.size + plen + 4
        if left < total:
            state["error"] = f"incomplete record {seq} at {off} ({left} B)"
            break
        block = image[off:off + total]
        got = struct.unpack("<I", block[total - 4:total])[0]
        if crc32(block[:-4]) != got:
            state["error"] = f"record {seq} CRC mismatch at {off}"
            break
        if expected is None:
            expected = seq
        elif seq != expected:
            drops.append(Drop(last, seq, tus))
            expected = seq
        yield off, seq, tus, kind, flags, total, block
        expected += 1
        last = seq
        off += total

    state["off"] = off


def _frame(rec):
    off, seq, tus, kind, flags, total, block = rec
    return Frame(seq, tus, kind, flags,
                 _payload(kind, block[_REC.size:-4]), off)


def _extent(image, offset, end):
    if end is None:
        end = len(image)
    if end - offset < HEADER_SIZE:
        raise DecodeError(f"image too short ({end - offset} B)")
    return _header_fields(image, offset), end


def decode(image, offset=0, end=None):
    """Decode one extent into frames. A torn tail ends the log cleanly."""
    hdr, end = _extent(image, offset, end)
    state = {}
    frames = [_frame(rec) for rec in _records(image, offset, end, state)]
    return BlackboxLog(hdr, frames, state["drops"], not state["error"],
                       state["off"], state["error"])


def iter_frames(image, offset=0, end=None):
    """Stream one extent with constant memory (no frame list)."""
    _extent(image, offset, end)
    state = {}
    for rec in _records(image, offset, end, state):
        yield _frame(rec)


@dataclass
class FlightIndex:
    """Compact per-record offsets; payloads are decoded only on demand."""

    image: object
    header: Header
    offset: int
    end: int
    offsets: array
    drops: list
    events: list
    complete: bool
    end_offset: int
    error: str

    @property
    def count(self):
        return len(self.offsets)

    @property
    def duration_us(self):
        if not self.count:
            return 0
        off = self.offset + self.offsets[self.count - 1]
        seq, tus, *_ = _REC.unpack(self.image[off:off + _REC.size])
        first = self.image[self.offset + HEADER_SIZE:
                           self.offset + HEADER_SIZE + _REC.size]
        return tus - _REC.unpack(first)[1]

    def frame(self, i):
        off = self.offset + self.offsets[i]
        seq, tus, kind, flags, plen = _REC.unpack(
            self.image[off:off + _REC.size])
        total = _REC.size + plen + 4
        block = self.image[off:off + total]
        return Frame(seq, tus, kind, flags,
                     _payload(kind, block[_REC.size:-4]), off)


def scan(image, offset=0, end=None):
    """Index one extent without retaining its frames."""
    hdr, end = _extent(image, offset, end)
    state = {}
    offsets = array("Q")
    events = []
    for rec in _records(image, offset, end, state):
        i = len(offsets)
        offsets.append(rec[0] - offset)
        if rec[3] == TYPE_E:
            events.append((i, _frame(rec)))
    return FlightIndex(image, hdr, offset, end, offsets, state["drops"],
                       events, not state["error"], state["off"],
                       state["error"])


def decode_file(path):
    with open(path, "rb") as fh:
        return decode(fh.read())


def _manifest_copy(image, copy):
    base = copy * MANIFEST_COPY_SIZE
    if len(image) < base + MANIFEST_COPY_SIZE:
        return None
    block = bytes(image[base:base + MANIFEST_COPY_SIZE])
    magic, version, slots = struct.unpack_from("<8sHH", block, 0)
    if magic != MANIFEST_MAGIC or version != MANIFEST_VERSION:
        return None
    if slots != MANIFEST_SLOTS:
        return None
    if crc32(block[:MANIFEST_COPY_SIZE - 4]) != struct.unpack_from(
            "<I", block, MANIFEST_COPY_SIZE - 4)[0]:
        return None

    generation = struct.unpack_from("<I", block, 12)[0]
    entries = []
    for i in range(MANIFEST_SLOTS):
        off = MANIFEST_HEADER_SIZE + i * MANIFEST_ENTRY_SIZE
        e = block[off:off + MANIFEST_ENTRY_SIZE]
        if crc32(e[:MANIFEST_ENTRY_SIZE - 4]) != struct.unpack_from(
                "<I", e, MANIFEST_ENTRY_SIZE - 4)[0]:
            continue
        eid, start, length, status = struct.unpack_from("<IIIB", e, 0)
        start_us, end_us = struct.unpack_from("<QQ", e, 16)
        entries.append(FlightEntry(eid, start, length, status,
                                   start_us, end_us))

    return generation, tuple(entries)


def decode_manifest(image):
    """Read the newer of the two raw flight-index copies."""
    copies = []
    for copy in range(2):
        parsed = _manifest_copy(image, copy)
        if parsed is not None:
            copies.append((parsed[0], copy, parsed[1]))
    if not copies:
        raise DecodeError("no valid flight index")
    generation, copy, entries = max(copies, key=lambda c: c[0])
    return Manifest(generation, copy, entries)


def decode_flight(image, entry):
    """Decode one manifest extent from a whole-card dump."""
    start = entry.start_block * SECTOR
    end = min(len(image), start + entry.length_blocks * SECTOR)
    return decode(image, start, end)
