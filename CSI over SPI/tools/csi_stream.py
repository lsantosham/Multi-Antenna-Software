"""
csi_stream.py - read the Multi_Ant master's USB stream and the logs made from it.
Shared by master_monitor.py and csi_timeline.py (keep it in the same folder).

Written with AI assistance (Claude). Review before relying on it.

The master (firmware with stream format 2) sends binary frames:
    0x00 | COBS( type | x | payload | crc32 ) | 0x00
See master/main/stream_frame.h for the layout. Console text can appear
between frames; it never contains 0x00, so the two are easy to tell apart.

StreamDecoder turns whatever arrives (binary frames, text, or a mix) into
text lines, so the tools only ever deal with lines:
    CSH,T1,seq,src,rssi,nf,sig,mcs,cwb,stbc,ch,ts,len,fwi,scale,<hex>   HT-LTF only (128 bytes)
    CSX,T1,...same...,<hex>                                               whole CSI buffer
    STAT,T1,...,mac,scale=<scale>,reason   LINK,T1,...
  scale = "auto" (the chip picks a power of two per packet) or "s4" (fixed
  left shift of 4). Lines from older firmware have no scale field: that's auto.
    MSTR,fmt,layout,uptime_ms,spi_hz,poll_hz,usb_Bps,usb_frames_s,usb_fail_total,q_peak,q_len
Older master firmware (text CSX lines) and directly connected transceivers
(text CSI lines) pass straight through, so the tools work with either.

Logs:
    *.bin  raw bytes from the USB port with PC timestamps. Compact (about a third
           the size of .csv) and lossless; replay decodes it the same way.
    *.csv  host_time,line - one decoded line per row, like the old logs.
"""
import collections
import math
import re
import struct
import zlib

STREAM_CMD = b"\r\nstream on\r\n"
STREAM_OFF_CMD = b"\r\nstream off\r\n"

LINK_FIELDS = ["polls", "replies_ok", "replies_bad", "no_reply", "stale", "out_of_order",
               "resyncs", "records", "xcvr_polls_bad", "xcvr_resends", "xcvr_buffer_drops",
               "xcvr_queue_drops", "master_usb_drops", "linked"]
MSTR_FIELDS = ["fmt", "layout", "uptime_ms", "spi_hz", "poll_hz", "usb_Bps", "usb_frames_s",
               "usb_fail_total", "q_peak", "q_len"]
VERDICT = ("PASS", "WARN", "FAIL")

REC_HDR = struct.Struct("<IIbbBBBBBBH")                     # csil_rec_hdr_t, 18 bytes
STATUS = struct.Struct("<6sBBBBHIIIhhhhHHBBIIIIII18s")       # csil_status_t, 80 bytes
LINK = struct.Struct("<B13I")                               # sf_link_t, 53 bytes
MASTER = struct.Struct("<BBBBIIIIIIHH")                     # sf_master_t, 32 bytes
assert (REC_HDR.size, STATUS.size, LINK.size, MASTER.size) == (18, 80, 53, 32)

LAYOUT_FULL, LAYOUT_HT = 0, 1
REC_FWI, REC_SEQ_PAYLOAD, REC_MANUAL = 0x01, 0x02, 0x04
SCALE_AUTO, SCALE_MANUAL = 0x40, 0x80          # status byte (csil_status_t.csi_scale)

BIN_LOG_MAGIC = b"MULTIANT-RAW1\n"
_BIN_ENTRY = struct.Struct("<dI")                           # host time, byte count
_NOT_TEXT = re.compile(rb"[^\t\r\n\x20-\x7e]")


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


def status_scale_token(b):
    if b & SCALE_MANUAL:
        return f"s{b & 0x0F}"
    return "auto" if b == SCALE_AUTO else "?"


def _rec_line(prefix, name, h, csi):
    seq, ts, rssi, nf, sig, mcs, cwb, stbc, ch, flags, length = h
    src = "p" if flags & REC_SEQ_PAYLOAD else "s"
    scale = f"s{(flags >> 4) & 0x0F}" if flags & REC_MANUAL else "auto"
    return (f"{prefix},{name},{seq},{src},{rssi},{nf},{sig},{mcs},{cwb},{stbc},{ch},{ts},{length},"
            f"{1 if flags & REC_FWI else 0},{scale},{csi.hex()}")


def frame_to_line(raw):
    """Decoded frame bytes -> one text line, or None if the frame is invalid."""
    if len(raw) < 6:
        return None
    body = raw[:-4]
    if zlib.crc32(body) & 0xFFFFFFFF != struct.unpack_from("<I", raw, len(raw) - 4)[0]:
        return None
    kind, x, p = body[0], body[1], body[2:]
    name = f"T{x + 1}"
    if kind == ord("R"):
        if len(p) < 1 + REC_HDR.size:
            return None
        layout = p[0]
        h = REC_HDR.unpack_from(p, 1)
        csi = p[1 + REC_HDR.size:]
        if layout == LAYOUT_HT:
            return _rec_line("CSH", name, h, csi) if len(csi) == 128 else None
        return _rec_line("CSX", name, h, csi) if len(csi) == h[-1] else None
    if kind == ord("S"):
        if len(p) != STATUS.size:
            return None
        (mac, node, _fw, ch, verdict, ap_rate, window, expected, received, rssi, nf, null, agree,
         cv, sat, fmt, scale, *_counters, reason) = STATUS.unpack(p)
        reason = reason.split(b"\0", 1)[0].decode("ascii", "replace").replace(",", ";")
        return (f"STAT,{name},{window},{VERDICT[min(verdict, 2)]},{received},{expected},{rssi},{nf},"
                f"{null},{agree},{cv},{sat},{fmt},{ch},{ap_rate},{node},{mac.hex(':')},"
                f"scale={status_scale_token(scale)},{reason}")
    if kind == ord("L"):
        if len(p) != LINK.size:
            return None
        linked, *c = LINK.unpack(p)
        return "LINK," + name + "," + ",".join(map(str, c)) + f",{linked}"
    if kind == ord("M"):
        if len(p) != MASTER.size:
            return None
        fmt, layout, _n, _r, up, spi, poll, ubps, ufps, ufail, qpk, qlen = MASTER.unpack(p)
        return f"MSTR,{fmt},{layout},{up},{spi},{poll},{ubps},{ufps},{ufail},{qpk},{qlen}"
    return None


class StreamDecoder:
    """Feed it bytes from the master's USB port; get text lines back."""

    def __init__(self):
        self.buf = bytearray()
        self.frames_ok = 0
        self.frames_bad = 0
        self.bytes_in = 0
        self._synced = False        # first chunk may be the tail of a frame

    def feed(self, data):
        self.bytes_in += len(data)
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
                self._chunk(chunk, out, synced)
        # No delimiter pending: if what's left is plain text, hand over its
        # complete lines now (the master sends only text when not streaming).
        # Every frame has a non-text byte within its first 3 bytes, so 3 or
        # more text bytes can't be the start of a frame.
        if len(self.buf) >= 3 and not _NOT_TEXT.search(self.buf):
            j = self.buf.rfind(b"\n")
            if j >= 0:
                self._text(bytes(self.buf[:j + 1]), out)
                del self.buf[:j + 1]
        if len(self.buf) > 65536:                   # junk with no delimiter: start over
            self.buf.clear()
        return out

    def _chunk(self, chunk, out, synced):
        try:
            line = frame_to_line(cobs_decode(chunk))
        except ValueError:
            line = None
        if line is not None:
            self.frames_ok += 1
            out.append(line)
        elif not _NOT_TEXT.search(chunk):
            self._text(chunk, out)
        elif synced:
            self.frames_bad += 1

    @staticmethod
    def _text(chunk, out):
        for ln in chunk.decode("ascii", "replace").splitlines():
            ln = ln.strip()
            if ln:
                out.append(ln)


# --------------------------------------------------------------------------
# logs

class Logger:
    """--log FILE: .bin keeps the raw USB bytes, anything else writes CSV lines."""

    def __init__(self, path):
        self.path = path
        self.binary = path.lower().endswith(".bin")
        if self.binary:
            self.f = open(path, "wb")
            self.f.write(BIN_LOG_MAGIC)
        else:
            self.f = open(path, "w", encoding="ascii", errors="replace")
            self.f.write("host_time,line\n")

    def raw(self, t, data):
        if self.binary and data:
            self.f.write(_BIN_ENTRY.pack(t, len(data)))
            self.f.write(data)

    def line(self, t, line):
        if not self.binary:
            self.f.write(f"{t:.4f},{line}\n")

    def close(self):
        self.f.close()


def is_binary_log(path):
    with open(path, "rb") as f:
        return f.read(len(BIN_LOG_MAGIC)) == BIN_LOG_MAGIC


def read_log(path, decoder=None):
    """Yield (host_time, label_or_None, line) from any log: binary (.bin),
    master/CSI-over-SPI CSV (host_time,line) or CSI Testing CSV
    (host_time,port_label,line)."""
    if is_binary_log(path):
        dec = decoder or StreamDecoder()
        with open(path, "rb") as f:
            f.read(len(BIN_LOG_MAGIC))
            while True:
                head = f.read(_BIN_ENTRY.size)
                if len(head) < _BIN_ENTRY.size:
                    return
                t, n = _BIN_ENTRY.unpack(head)
                for line in dec.feed(f.read(n)):
                    yield t, None, line
    with open(path, encoding="ascii", errors="replace") as f:
        header = f.readline().strip()
        three = header.startswith("host_time,port_label")
        for row in f:
            row = row.rstrip("\n")
            if three:
                parts = row.split(",", 2)
                if len(parts) != 3:
                    continue
                t, label, line = parts
            else:
                parts = row.split(",", 1)
                if len(parts) != 2:
                    continue
                (t, line), label = parts, None
            try:
                yield float(t), label, line
            except ValueError:
                continue


def ht_bytes_from_record(line):
    """For CSX/CSH lines: (fields, 128 int8 HT-LTF bytes as raw bytes) or None.
    CSX needs a 256-byte HT20 buffer; CSH already is the HT-LTF.
    Accepts v1 lines (15 fields) and v2 lines with the scale field (16)."""
    p = line.split(",")
    if len(p) not in (15, 16) or p[0] not in ("CSX", "CSH"):
        return None
    hexs = p[-1]
    try:
        if int(p[12]) < 256:
            return None
        if p[0] == "CSH":
            raw = bytes.fromhex(hexs)
            return (p, raw) if len(raw) == 128 else None
        raw = bytes.fromhex(hexs[:512])
        return (p, raw[128:256]) if len(raw) == 256 else None
    except ValueError:
        return None


def record_scale(fields):
    """Scale token of a parsed CSX/CSH line: 'auto' or 's<shift>'."""
    return fields[14] if len(fields) == 16 else "auto"


# --------------------------------------------------------------------------
# undoing the chip's automatic CSI scaling

class Descaler:
    """Undo the ESP32-S3's automatic CSI scaling for one transceiver.

    With wifi_csi_config_t.manu_scale = false (the default, scale "auto"),
    the chip multiplies each packet's CSI by its own power of two so the
    numbers fill the 8-bit range. Near a boundary it flips between two
    scales, and |H| jumps by exactly 2x (or 4x) from one packet to the next.

    For each auto-scaled packet this compares the packet's mean |H| with the
    median of the last 31 (already corrected) packets, and divides out the
    nearest power of two (2x, 4x, 1/2...) of that ratio. Changes smaller than
    about 1.4x (3 dB) relative to that median pass through untouched.

    Limits - the chip never reports its scale, so this is a best guess:
      - The level is relative to the start of the recording.
      - A real change of more than ~1.4x against the recent median (a deep,
        fast fade) can be mistaken for a scale step, and the level stays 2x
        off from there on. In simulations with 20-30 dB fades lasting 30-100
        ms and 30% of packets missed, about 1-3% of packets ended up 2x off;
        on run2.bin the result is clean.
    A fixed scale on the transceivers (`scale <shift>` on the master) avoids
    the guessing entirely.

    Packets captured with a fixed shift ("s<n>") are divided by 2**n so
    that changing the shift mid-run doesn't change the level; no guessing.
    """

    def __init__(self, history=31):
        self.hist = collections.deque(maxlen=history)
        self.steps = 0          # packets corrected so far

    def factor(self, mean_amp, scale="auto"):
        """Multiply this packet's CSI by the returned factor."""
        if scale.startswith("s") and scale[1:].isdigit():
            self.hist.clear()
            return 2.0 ** -int(scale[1:])
        if not (mean_amp > 0 and math.isfinite(mean_amp)):
            return 1.0
        f = 1.0
        if self.hist:
            ref = sorted(self.hist)[len(self.hist) // 2]
            k = round(math.log2(mean_amp / ref))
            if k != 0:
                f = 2.0 ** -k
                self.steps += 1
        self.hist.append(mean_amp * f)
        return f
