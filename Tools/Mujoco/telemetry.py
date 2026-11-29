"""Receive-only SC2 stream decoder. No serial or motor output APIs."""
from __future__ import annotations

from dataclasses import dataclass, field
import json
import math
from pathlib import Path
import re
import struct

HEADER = re.compile(r"^SC2 (\S+) seq=(\d+) ms=(\d+) mode=(\S+)\s+(.*)$")
JOINT = re.compile(
    r"^J([1-6]) id=(\d{1,3}) on=([01]) v=([01]) mdeg=(-?\d{1,10}) "
    r"mrpm=(-?\d{1,10}) mNm=(-?\d{1,10}) age=(\d{1,10})(?: goal=-?\d{1,10})?$")
FAST = re.compile(r"^P3 seq=(\d{1,10}) ms=(\d{1,10}) mode=(\S+) on=([0-9A-F]{2}) "
                  r"valid=([0-9A-F]{2}) set=([0-9A-F]{2}) age=(\d{1,10}) mdeg=([-\d,]+)$")


@dataclass(frozen=True)
class Joint:
    can_id: int
    online: bool
    valid: bool
    angle_deg: float
    speed_rpm: float
    torque_nm: float
    age_ms: int


@dataclass
class Packet:
    firmware: str
    seq: int
    ms: int
    mode: str
    flags: dict[str, str]
    joints: dict[int, Joint] = field(default_factory=dict)
    gc: dict[str, str] = field(default_factory=dict)
    kind: str = ""
    damaged: bool = False
    angles: tuple[float, ...] | None = None
    age_ms: int = 0
    limits: tuple[tuple[int, ...], ...] | None = None
    cal: dict[str, str] = field(default_factory=dict)
    info: dict[int, dict] = field(default_factory=dict)

    def cal_model_native(self):
        if self.cal.get('model') != '1':
            return None
        signs = int(self.cal['sign'], 16)
        return tuple(int(x) / 1000 * (1 if signs & (1 << i) else -1)
                     for i, x in enumerate(self.cal['g'].split(',')))

    @property
    def usable(self):
        if self.kind == "fast":
            return (not self.damaged and self.angles is not None and self.age_ms <= 60 and
                    all(self.flags.get(x) == "3F" for x in ("on", "valid", "set")))
        return (not self.damaged and len(self.joints) == 6 and
                all(self.flags.get(x) == "3F" for x in ("on", "valid", "set")) and
                all(j.can_id == i and j.online and j.valid and j.age_ms <= 60
                    for i, j in self.joints.items()))

    def values(self, name):
        if self.kind == "fast" and name == "angle_deg":
            return self.angles
        return tuple(getattr(self.joints[i], name) for i in range(1, 7))

    def vector(self, name):
        try:
            values = tuple(float(x) / 1000 for x in self.gc[name].split(","))
            if len(values) == 6 and all(math.isfinite(x) for x in values):
                return values
        except (KeyError, ValueError):
            pass
        return None


class Decoder:
    """Arbitrary byte chunks; emit only whole six-axis or whole GC packets.

    A GC packet does not contain a pose. Consumers must retain its separate
    timestamp and must not pretend the preceding pose was sampled with it.
    """
    def __init__(self):
        self.buffer = b""
        self.current = None
        self.rejected = 0
        self.lines = 0

    def feed(self, data: bytes):
        self.buffer += data
        output = []
        while b"\n" in self.buffer:
            line, self.buffer = self.buffer.split(b"\n", 1)
            if len(line) > 8192:
                if self.current is not None:
                    self.current.damaged = True
                self.rejected += 1
                continue
            try:
                text = line.rstrip(b"\r").decode("ascii")
            except UnicodeDecodeError:
                if self.current is not None:
                    self.current.damaged = True
                self.rejected += 1
                continue
            packet = self.line(text)
            if packet is not None:
                output.append(packet)
        if len(self.buffer) > 8192:
            self.buffer = b""
            self.current = None
            self.rejected += 1
        return output

    def line(self, line):
        self.lines += 1
        fast = FAST.fullmatch(line)
        if fast:
            values = fast[8].split(",")
            if (max(int(fast[1]), int(fast[2]), int(fast[7])) > 0xFFFFFFFF or len(values) != 6 or
                    any(not re.fullmatch(r"-?\d{1,10}", x) for x in values)):
                self.rejected += 1
                return None
            integers = tuple(map(int, values))
            if any(x < -0x80000000 or x > 0x7FFFFFFF for x in integers):
                self.rejected += 1
                return None
            if self.current is not None:
                self.rejected += 1
                self.current = None
            return Packet("P3", int(fast[1]), int(fast[2]), fast[3],
                          {"on": fast[4], "valid": fast[5], "set": fast[6]},
                          kind="fast", angles=tuple(x / 1000 for x in integers), age_ms=int(fast[7]))
        # A damaged header must end the preceding packet. Never attach later
        # joint rows to a header from a different time after a truncated line.
        if line.count("SC2 ") > 1 or ("SC2 " in line and not line.startswith("SC2 ")):
            self.current = None
            self.rejected += 1
            return None
        h = HEADER.fullmatch(line)
        if h:
            if self.current is not None:
                self.rejected += 1
            if len(h[2]) > 10 or len(h[3]) > 10 or max(int(h[2]), int(h[3])) > 0xFFFFFFFF:
                self.current = None
                self.rejected += 1
                return None
            fields = dict(re.findall(r"(\w+)=([^\s]+)", h[5]))
            if any(not re.fullmatch(r"[0-9A-F]{2}", fields.get(x, "")) for x in ("on", "valid", "set")):
                self.current = None
                self.rejected += 1
                return None
            self.current = Packet(h[1], int(h[2]), int(h[3]), h[4], fields)
            return None
        if line.startswith(("SC2", "P3")):
            self.current = None
            self.rejected += 1
            return None
        p = self.current
        if p is None:
            return None
        if line.startswith('CAL '):
            fields = dict(re.findall(r'(\w+)=([^\s]+)', line[4:]))
            try:
                integers = {k: int(fields[k]) for k in ('p', 'd', 's', 'w', 'done', 'n', 'model', 'us', 'fail')}
                if not (0 <= integers['p'] < 7 and integers['d'] in (-1, 1) and 0 <= integers['s'] <= 7): raise ValueError("Invalid CAL fields")
                if not (0 <= integers['n'] <= 14 and integers['model'] in (0, 1)): raise ValueError("Invalid CAL fields")
                if not (all(0 <= integers[k] <= 0xFFFFFFFF for k in ('w', 'done', 'us', 'fail'))): raise ValueError("Invalid CAL fields")
                if not (integers['done'] <= integers['w']): raise ValueError("Invalid CAL fields")
                if not (re.fullmatch(r'[0-3][0-9A-F]', fields['sign'])): raise ValueError("Invalid CAL fields")
                for key, count in (('target', 3), ('g', 6)):
                    if key == 'g' and integers['model'] == 0:
                        if not (fields[key] == 'NA'): raise ValueError("Invalid CAL fields")
                        continue
                    values = fields[key].split(',')
                    if not (len(values) == count and all(re.fullmatch(r'-?\d{1,10}', x) for x in values)): raise ValueError("Invalid CAL fields")
                    if not (all(-0x80000000 <= int(x) <= 0x7FFFFFFF for x in values)): raise ValueError("Invalid CAL fields")
                if not (not p.cal and not p.joints): raise ValueError("Invalid CAL fields")
                p.cal = fields
            except (KeyError, ValueError, AssertionError):
                p.damaged = True
            return None
        if line.startswith('INFO '):
            match = re.fullmatch(r'INFO id=([235]) state=([012]) err=([0-7]) valid=([0][0-9A-F]) bits=([0-9A-F]{8}(?:,[0-9A-F]{8}){3})', line)
            if not match:
                p.damaged = True
                return None
            node, state, error, mask = int(match[1]), int(match[2]), int(match[3]), int(match[4], 16)
            values = tuple(struct.unpack('<f', struct.pack('<I', int(x, 16)))[0] for x in match[5].split(','))
            if node in p.info or (state == 1 and (error != 0 or mask != 15)):
                p.damaged = True
            for i, value in enumerate(values):
                if mask & (1 << i) and (math.isnan(value) or value < 0 or (i < 2 and (not math.isfinite(value) or value == 0))):
                    p.damaged = True
            p.info[node] = {'state': state, 'error': error, 'valid_mask': mask, 'values': values}
            if len(p.info) == 3:
                self.current = None
                if p.damaged or p.joints:
                    self.rejected += 1
                    return None
                p.kind = 'info'
                return p
            return None
        j = JOINT.fullmatch(line)
        if j:
            slot, can_id, online, valid, angle, speed, torque, age = map(int, j.groups())
            if (slot in p.joints or slot != can_id or age > 0xFFFFFFFF or
                    any(value < -0x80000000 or value > 0x7FFFFFFF for value in (angle, speed, torque))):
                p.damaged = True
            p.joints[slot] = Joint(can_id, bool(online), bool(valid), angle / 1000,
                                   speed / 1000, torque / 1000, age)
            if len(p.joints) == 6:
                p.kind = "pose"
                self.current = None
                return p
        elif line.startswith("J"):
            p.damaged = True
        elif line.startswith("LIMITS "):
            match = re.fullmatch(r"LIMITS j1=([-\d/]+) j2=([-\d/]+)", line)
            rows = []
            if match:
                for value in match.groups():
                    parts = value.split("/")
                    if len(parts) != 8 or any(not re.fullmatch(r"-?\d{1,10}", x) for x in parts):
                        break
                    row = tuple(map(int, parts))
                    if (not 0 <= row[0] <= 2 or not 0 <= row[1] <= 9 or not 0 <= row[2] <= 7 or
                            any(x not in (0, 1) for x in row[3:5]) or not 0 <= row[5] <= 63 or
                            any(not -0x80000000 <= x <= 0x7FFFFFFF for x in row[6:]) or
                            (row[0] == 1 and (row[1] != 6 or row[2] != 0 or row[3] != 1 or row[6] >= row[7]))):
                        break
                    rows.append(row)
            self.current = None
            if len(rows) != 2 or p.damaged or p.joints:
                self.rejected += 1
                return None
            p.kind, p.limits = "limits", tuple(rows)
            return p
        elif line.startswith("GC "):
            fields = dict(re.findall(r"(\w+)=([^\s]+)", line[3:]))
            if any(key in p.gc for key in fields):
                p.damaged = True
            p.gc.update(fields)
            if "stack_B" in fields:
                self.current = None
                if (p.vector("native_mNm") is None or p.vector("model_mNm") is None or
                        ('gain' in p.gc and (p.vector('gain') is None or any(x < 0 for x in p.vector('gain')))) or
                        p.gc.get("state") not in {str(i) for i in range(8)} or
                        not p.gc.get("age_ms", "").isdigit() or
                        len(p.gc["age_ms"]) > 10 or int(p.gc["age_ms"]) > 0xFFFFFFFF or
                        p.damaged):
                    self.rejected += 1
                    return None
                p.kind = "gc"
                return p
        return None


def read_packets(path: Path):
    decoder = Decoder()
    packets = []
    with path.open("rb") as stream:
        while chunk := stream.read(65536):
            packets.extend(decoder.feed(chunk))
    return packets, decoder.rejected


def elapsed_ms(new, old):
    return (new - old) & 0xFFFFFFFF


def device_restarted(new: Packet, old: Packet):
    # Ordinary uptime/sequence wrap is supported; a backwards boot timestamp
    # outside that wrap clears the old pose and all comparisons.
    return new.ms < old.ms and elapsed_ms(new.ms, old.ms) > 0x7FFFFFFF


class Replay:
    def __init__(self, packets):
        if not packets or not any(p.usable for p in packets):
            raise ValueError("日志没有完整、有效的六轴 SC2 姿态。")
        self.packets = packets
        self.times = [0]
        for previous, current in zip(packets, packets[1:]):
            gap = 120 if device_restarted(current, previous) else elapsed_ms(current.ms, previous.ms)
            self.times.append(self.times[-1] + gap)
        self.duration = self.times[-1]


class LogTail:
    """Read an existing logger's latest.json/log, without opening its COM port."""
    def __init__(self, path):
        self.index = Path(path)
        self.path = None
        self.offset = 0
        self.decoder = Decoder()
        self.modified = None
        self.identity = None
        self.generation = 0

    def poll(self):
        path = self.index
        if path.suffix.lower() == ".json":
            status = json.loads(path.read_text(encoding="utf-8-sig"))
            if not status.get("raw_log"):
                return []
            path = Path(status["raw_log"])
        stat = path.stat()
        identity = (stat.st_dev, stat.st_ino)
        if path != self.path or identity != self.identity or stat.st_size < self.offset:
            self.generation += 1
            self.path, self.identity = path, identity
            self.offset = max(0, stat.st_size - 131072)
            self.decoder = Decoder()
        with path.open("rb") as stream:
            stream.seek(self.offset)
            data = stream.read(65536)
            self.offset = stream.tell()
        self.modified = stat.st_mtime
        return self.decoder.feed(data)
