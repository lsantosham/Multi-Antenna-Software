"""
Decode the AoA master's USB stream (format 3) into Python objects, and read
and write the raw .bin logs.

Written with AI assistance (Claude). Review before relying on it.

On the wire every frame is   0x00 | COBS( type | x | payload | crc32 ) | 0x00
(see master/main/stream_frame.h). Console text can sit between frames; it
never contains 0x00. This is the same framing as "CSI over SPI", plus 'E'
calibration events (format 3) and the CSIL_REC_CAL record flag.
"""
import re
import struct
import zlib
from dataclasses import dataclass

REC_HDR = struct.Struct("<IIbbBBBBBBH")                     # csil_rec_hdr_t, 18 bytes
STATUS = struct.Struct("<6sBBBBHIIIhhhhHHBBIIIIII18s")       # csil_status_t, 80 bytes
LINK = struct.Struct("<B13I")                               # sf_link_t, 53 bytes
MASTER = struct.Struct("<BBBBIIIIIIHH")                     # sf_master_t, 32 bytes
EVENT = struct.Struct("<BBBBHHI")                           # sf_event_t, 12 bytes
assert (REC_HDR.size, STATUS.size, LINK.size, MASTER.size, EVENT.size) == (18, 80, 53, 32, 12)

LAYOUT_FULL, LAYOUT_HT = 0, 1
REC_FWI, REC_SEQ_PAYLOAD, REC_MANUAL, REC_CAL = 0x01, 0x02, 0x04, 0x08

# calibration events (sf_event_t.kind)
EV_SEQ_START, EV_PASS_START, EV_PASS_DONE, EV_PASS_TIMEOUT, EV_PASS_SKIPPED, EV_SEQ_DONE = 1, 2, 3, 4, 5, 6
EV_NAMES = {1: "SEQ_START", 2: "PASS_START", 3: "PASS_DONE", 4: "PASS_TIMEOUT", 5: "PASS_SKIPPED", 6: "SEQ_DONE"}
WHY_NAMES = {0: "command", 1: "boot", 2: "transceiver reset", 3: "periodic"}

BIN_LOG_MAGIC = b"MULTIANT-RAW1\n"
BIN_ENTRY = struct.Struct("<dI")                            # host time, byte count
_NOT_TEXT = re.compile(rb"[^\t\r\n\x20-\x7e]")

STREAM_ON = b"\r\nstream on\r\ncsi ht\r\n"
STREAM_OFF = b"\r\nstream off\r\n"


@dataclass
class Record:
    """One CSI capture from transceiver x (0..3 = T1..T4)."""
    x: int
    seq: int                # AP packet number, or session << 16 | frame for calibration
    rssi: int
    flags: int
    channel: int
    timestamp: int          # transceiver's local microseconds
    ht: bytes               # 128 bytes: HT-LTF, imag/real int8 per sub-carrier slot
    host_t: float = 0.0

    @property
    def is_cal(self):
        return bool(self.flags & REC_CAL)

    @property
    def session(self):
        return self.seq >> 16

    @property
    def frame_idx(self):
        return self.seq & 0xFFFF

    @property
    def shift(self):
        """Fixed CSI scaling shift, or None for automatic scaling."""
        return (self.flags >> 4) & 0x0F if self.flags & REC_MANUAL else None


@dataclass
class Event:
    """A calibration step reported by the master."""
    x: int                  # transceiver it concerns (the pass's transmitter)
    kind: int
    pass_no: int            # 0 = pass A, 1 = pass B
    session: int
    result: int             # CSIL_RES_* for PASS_DONE, why for SEQ_START
    frames: int
    seq_no: int
    uptime_ms: int
    host_t: float = 0.0

    @property
    def name(self):
        return EV_NAMES.get(self.kind, "?")


@dataclass
class Status:
    """A transceiver's once-a-second checks."""
    x: int
    verdict: str
    received: int
    expected: int
    rssi: float
    channel: int
    mac: str
    reason: str
    host_t: float = 0.0


@dataclass
class Link:
    x: int
    linked: bool
    counters: tuple
    host_t: float = 0.0

    @property
    def resyncs(self):
        return self.counters[6]


@dataclass
class Text:
    line: str
    host_t: float = 0.0


def cobs_decode(data):
    out = bytearray()
    i, n = 0, len(data)
    while i < n:
        code = data[i]
        if code == 0:
            raise ValueError("zero inside a COBS block")
        end = i + code
        if end > n:
            raise ValueError("COBS block runs past the end")
        out += data[i + 1:end]
        i = end
        if code < 0xFF and i < n:
            out.append(0)
    return bytes(out)


def cobs_encode(data):
    out = bytearray([0])
    code_at, code = 0, 1
    for b in data:
        if b == 0:
            out[code_at] = code
            code_at = len(out)
            out.append(0)
            code = 1
        else:
            out.append(b)
            code += 1
            if code == 0xFF:
                out[code_at] = code
                code_at = len(out)
                out.append(0)
                code = 1
    out[code_at] = code
    return bytes(out)


def encode_frame(kind, x, payload):
    """type | x | payload, with CRC, COBS and delimiters (what the master sends)."""
    body = bytes([ord(kind), x]) + payload
    body += struct.pack("<I", zlib.crc32(body) & 0xFFFFFFFF)
    return b"\x00" + cobs_encode(body) + b"\x00"


def frame_to_object(raw, host_t=0.0):
    """Decoded frame bytes -> Record / Event / Status / Link / None."""
    if len(raw) < 6:
        return None
    body = raw[:-4]
    if zlib.crc32(body) & 0xFFFFFFFF != struct.unpack_from("<I", raw, len(raw) - 4)[0]:
        return None
    kind, x, p = body[0], body[1], body[2:]
    if kind == ord("R"):
        if len(p) < 1 + REC_HDR.size:
            return None
        layout = p[0]
        seq, ts, rssi, _nf, _sig, _mcs, _cwb, _stbc, ch, flags, length = REC_HDR.unpack_from(p, 1)
        csi = p[1 + REC_HDR.size:]
        if layout == LAYOUT_HT:
            if len(csi) != 128:
                return None
            ht = csi
        else:
            if len(csi) != length or length < 256:
                return None             # not an HT20 capture: no HT-LTF to use
            ht = csi[128:256]
        return Record(x, seq, rssi, flags, ch, ts, bytes(ht), host_t)
    if kind == ord("E"):
        if len(p) != EVENT.size:
            return None
        k, pass_no, session, result, frames, seq_no, up = EVENT.unpack(p)
        return Event(x, k, pass_no, session, result, frames, seq_no, up, host_t)
    if kind == ord("S"):
        if len(p) != STATUS.size:
            return None
        (mac, _node, _fw, ch, verdict, _rate, _win, expected, received, rssi, *_rest) = STATUS.unpack(p)
        reason = _rest[-1].split(b"\0", 1)[0].decode("ascii", "replace")
        return Status(x, ("PASS", "WARN", "FAIL")[min(verdict, 2)], received, expected,
                      rssi / 10.0, ch, mac.hex(":"), reason, host_t)
    if kind == ord("L"):
        if len(p) != LINK.size:
            return None
        linked, *c = LINK.unpack(p)
        return Link(x, bool(linked), tuple(c), host_t)
    return None                         # 'M' and anything newer: not needed here


class StreamDecoder:
    """Feed it bytes from the master's USB port; get objects back
    (Record, Event, Status, Link, Text)."""

    def __init__(self):
        self.buf = bytearray()
        self.frames_ok = 0
        self.frames_bad = 0
        self._synced = False            # the first chunk may be the tail of a frame

    def feed(self, data, host_t=0.0):
        self.buf += data
        out = []
        while True:
            i = self.buf.find(0)
            if i < 0:
                break
            chunk = bytes(self.buf[:i])
            del self.buf[:i + 1]
            synced, self._synced = self._synced, True
            if chunk:
                self._chunk(chunk, out, synced, host_t)
        if len(self.buf) >= 3 and not _NOT_TEXT.search(self.buf):
            j = self.buf.rfind(b"\n")
            if j >= 0:
                self._text(bytes(self.buf[:j + 1]), out, host_t)
                del self.buf[:j + 1]
        if len(self.buf) > 65536:
            self.buf.clear()
        return out

    def _chunk(self, chunk, out, synced, host_t):
        try:
            obj = frame_to_object(cobs_decode(chunk), host_t)
        except ValueError:
            obj = None
        if obj is not None:
            self.frames_ok += 1
            out.append(obj)
        elif not _NOT_TEXT.search(chunk):
            self._text(chunk, out, host_t)
        elif synced:
            self.frames_bad += 1

    @staticmethod
    def _text(chunk, out, host_t):
        for ln in chunk.decode("ascii", "replace").splitlines():
            ln = ln.strip()
            if ln:
                out.append(Text(ln, host_t))


class BinLog:
    """Raw USB bytes with PC timestamps (same format as CSI over SPI's .bin logs)."""

    def __init__(self, path):
        self.f = open(path, "wb")
        self.f.write(BIN_LOG_MAGIC)

    def write(self, t, data):
        if data:
            self.f.write(BIN_ENTRY.pack(t, len(data)))
            self.f.write(data)

    def close(self):
        self.f.close()


def read_bin_log(path):
    """Yield (host_time, bytes) chunks from a .bin log."""
    with open(path, "rb") as f:
        if f.read(len(BIN_LOG_MAGIC)) != BIN_LOG_MAGIC:
            raise ValueError(f"{path} is not a Multi_Ant .bin log")
        while True:
            head = f.read(BIN_ENTRY.size)
            if len(head) < BIN_ENTRY.size:
                return
            t, n = BIN_ENTRY.unpack(head)
            yield t, f.read(n)


def replay_objects(path):
    """Decoded objects from a .bin log, in order."""
    dec = StreamDecoder()
    for t, data in read_bin_log(path):
        yield from dec.feed(data, t)
