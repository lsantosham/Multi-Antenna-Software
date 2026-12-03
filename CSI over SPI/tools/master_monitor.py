#!/usr/bin/env python3
"""
master_monitor.py - live view of CSI from all four Multi_Ant transceivers,
collected by the master over the SPI bus and read from the master's USB port.

Written with AI assistance (Claude). Review before relying on it.

Same plots as CSI Testing/tools/csi_monitor.py, but only the master (USB6)
is plugged into the PC. Per transceiver (T1..T4 = CS1..CS4):
  - top row:    HT-LTF amplitude per sub-carrier (latest in colour, recent in grey)
  - bottom row: HT-LTF phase per sub-carrier, slope removed
  - title:      the transceiver's own once-a-second CSI verdict
Every few seconds the console shows, per transceiver: CSI/s, rx %, its own
checks, SPI link health (bad replies, resends, drops), packets captured by
all transceivers, and the exploratory common-phase spread. With the binary
stream (master stream format 2) it also shows how much of the USB link is in
use and whether anything was dropped on the way to the PC, and each
transceiver's CSI scaling. Amplitudes have the chip's 2x auto-scale steps
undone (csi_stream.Descaler) unless you pass --no-descale.

Examples
  python master_monitor.py COM9 --log run2.bin      (.bin = compact raw log)
  python master_monitor.py COM9 --log run2.csv      (.csv = one text line per row)
  python master_monitor.py /dev/ttyACM0
  python master_monitor.py --replay run2.bin
  python master_monitor.py --replay run2.bin --log run2.csv   (convert)
  python master_monitor.py --replay ../run1.csv --no-plot
  python master_monitor.py --replay run2.bin --snapshot csi.png

Needs: pip install pyserial numpy matplotlib, and csi_stream.py in this folder.
"""
import argparse
import collections
import math
import queue
import sys
import threading
import time

import numpy as np

import csi_stream
from csi_stream import LINK_FIELDS, MSTR_FIELDS

HT_USED = [k for k in range(-28, 29) if k != 0]
HT_SLOTS = [k if k >= 0 else k + 64 for k in HT_USED]
NAMES = ["T1", "T2", "T3", "T4"]
VERDICT_COLOUR = {"PASS": "tab:green", "WARN": "tab:orange", "FAIL": "tab:red"}


# --------------------------------------------------------------------------
# parsing

class Capture:
    __slots__ = ("name", "seq", "rssi", "h", "t", "scale")

    def __init__(self, name, seq, rssi, h, t, scale="auto"):
        self.name, self.seq, self.rssi, self.h, self.t, self.scale = name, seq, rssi, h, t, scale


def parse_csx(line, t):
    """CSX/CSH,T1,seq,src,rssi,nf,sig,mcs,cwb,stbc,ch,ts,len,fwi,[scale,]hex
    (CSX = whole CSI buffer, CSH = HT-LTF only)"""
    r = csi_stream.ht_bytes_from_record(line.strip())
    if r is None:
        return None
    p, ht_raw = r
    ht = np.frombuffer(ht_raw, dtype=np.int8).astype(np.float32)
    imag, real = ht[0::2], ht[1::2]
    h = real[HT_SLOTS] + 1j * imag[HT_SLOTS]
    try:
        return Capture(p[1], int(p[2]), int(p[4]), h, t, csi_stream.record_scale(p))
    except ValueError:
        return None


def parse_stat(line):
    """STAT,T1,window,verdict,received,expected,rssi10,nf10,null10,agree10,cv10,sat100,
       fmt,channel,ap_rate,node,mac,[scale=..,]reason"""
    p = line.strip().split(",", 17)
    if len(p) < 17 or p[0] != "STAT":
        return None
    scale, reason = "?", (p[17] if len(p) > 17 else "")
    if reason.startswith("scale="):
        scale, _, reason = reason[6:].partition(",")

    def db(v):
        v = int(v)
        return None if v == -32768 else v / 10

    try:
        rec, exp = int(p[4]), int(p[5])
        return {
            "name": p[1], "verdict": p[3], "received": rec, "expected": exp,
            "rx_pct": 100.0 * rec / exp if exp else 0.0,
            "rssi": int(p[6]) / 10, "nf": int(p[7]) / 10,
            "null_db": db(p[8]), "agree_db": db(p[9]),
            "amp_cv": int(p[10]) / 10, "sat": int(p[11]) / 100, "fmt": int(p[12]),
            "channel": int(p[13]), "ap_rate": int(p[14]), "node": int(p[15]),
            "mac": p[16], "reason": reason, "scale": scale,
        }
    except ValueError:
        return None


def parse_link(line):
    p = line.strip().split(",")
    if len(p) != 2 + len(LINK_FIELDS) or p[0] != "LINK":
        return None
    try:
        return p[1], dict(zip(LINK_FIELDS, map(int, p[2:])))
    except ValueError:
        return None


def parse_mstr(line):
    p = line.strip().split(",")
    if len(p) != 1 + len(MSTR_FIELDS) or p[0] != "MSTR":
        return None
    try:
        return dict(zip(MSTR_FIELDS, map(int, p[1:])))
    except ValueError:
        return None


def detrended_phase(h):
    ph = np.unwrap(np.angle(h))
    k = np.array(HT_USED, dtype=np.float32)
    a, b = np.polyfit(k, ph, 1)
    return ph - (a * k + b)


# --------------------------------------------------------------------------
# sources

class SerialSource(threading.Thread):
    def __init__(self, port, out_q, logger=None):
        super().__init__(daemon=True)
        self.port, self.out_q, self.logger = port, out_q, logger
        self.decoder = csi_stream.StreamDecoder()
        self.done = threading.Event()
        self.ser = None

    def run(self):
        import serial
        try:
            self.ser = ser = serial.Serial(self.port, 115200, timeout=0.05)
        except serial.SerialException as e:
            print(f"cannot open {self.port}: {e}")
            self.done.set()
            return
        time.sleep(0.3)
        ser.write(csi_stream.STREAM_CMD)
        while True:
            try:
                chunk = ser.read(max(1, min(ser.in_waiting, 65536)))
            except serial.SerialException as e:
                print(f"serial error: {e}")
                self.done.set()
                return
            if not chunk:
                continue
            t = time.time()
            if self.logger:
                self.logger.raw(t, chunk)
            for line in self.decoder.feed(chunk):
                self.out_q.put((t, line))

    def stop(self):
        try:
            if self.ser:
                self.ser.write(csi_stream.STREAM_OFF_CMD)
        except Exception:
            pass


class ReplaySource(threading.Thread):
    def __init__(self, path, out_q, fast):
        super().__init__(daemon=True)
        self.path, self.out_q, self.fast = path, out_q, fast
        self.decoder = csi_stream.StreamDecoder()   # used for .bin logs
        self.done = threading.Event()

    def run(self):
        t0_log = t0_wall = None
        for t, _label, line in csi_stream.read_log(self.path, self.decoder):
            if not self.fast:
                if t0_log is None:
                    t0_log, t0_wall = t, time.time()
                delay = (t - t0_log) - (time.time() - t0_wall)
                if delay > 0:
                    time.sleep(delay)
            self.out_q.put((t, line))
        self.done.set()

    def stop(self):
        pass


# --------------------------------------------------------------------------
# state

class State:
    def __init__(self, decoder, live, descale=True, keep=400):
        self.decoder = decoder
        # undo the chip's per-packet 2x scale steps (see csi_stream.Descaler)
        self.descale = {n: csi_stream.Descaler() for n in NAMES} if descale else None
        self.steps_prev = {n: 0 for n in NAMES}
        self.live = live            # PC-side kB/s only means something live
        self.keep = keep
        self.master = None
        self.master_t = None
        self.pc_prev = None
        self.recent = {n: collections.deque(maxlen=20) for n in NAMES}
        self.by_seq = {n: collections.OrderedDict() for n in NAMES}
        self.win = {n: [] for n in NAMES}
        self.stat = {}
        self.link = {}
        self.link_prev = {}
        self.lock = threading.Lock()

    def add(self, c):
        with self.lock:
            if c.name not in self.recent:
                return
            if self.descale is not None:
                c.h = c.h * self.descale[c.name].factor(float(np.mean(np.abs(c.h))), c.scale)
            self.recent[c.name].append(c)
            d = self.by_seq[c.name]
            d[c.seq] = c
            while len(d) > self.keep:
                d.popitem(last=False)
            self.win[c.name].append(c)

    def report(self):
        with self.lock:
            out = []
            for n in NAMES:
                w = self.win[n]
                lk = self.link.get(n)
                st = self.stat.get(n)
                if lk is not None and not lk["linked"]:
                    out.append(f"  {n}: NO REPLY on CS{n[1]} - flashed with the CSI-over-SPI transceiver firmware? powered?")
                    self.win[n] = []
                    continue
                if w:
                    seqs = sorted({c.seq for c in w})
                    span = seqs[-1] - seqs[0] + 1
                    rx = 100.0 * len(seqs) / span if span else 0.0
                    dt = w[-1].t - w[0].t
                    rate = (len(w) - 1) / dt if dt > 0 else float(len(w))
                    part = f"  {n}: {rate:6.1f} CSI/s  rx {rx:5.1f}%"
                else:
                    part = f"  {n}:  no CSI    "
                if st:
                    nd = "n/a" if st["null_db"] is None else f"{st['null_db']:.1f}"
                    ag = "n/a" if st["agree_db"] is None else f"{st['agree_db']:.1f}"
                    part += (f" | own check {st['verdict']} (rx {st['rx_pct']:.1f}%, RSSI {st['rssi']:.0f}, "
                             f"null {nd} dB, LLTF~HT {ag} dB, sat {st['sat']:.1f}%)"
                             f"{' ' + st['reason'] if st['reason'] else ''}")
                    scale = st["scale"] if st["scale"] != "?" else "auto (older transceiver firmware)"
                    part += f" | scale {scale}"
                if self.descale is not None:
                    steps = self.descale[n].steps
                    part += f", 2x steps undone +{steps - self.steps_prev[n]}"
                    self.steps_prev[n] = steps
                    if st["node"] and st["node"] != int(n[1]):
                        part += f"  !! built as #{st['node']} - CS lines swapped?"
                if lk:
                    prev = self.link_prev.get(n, lk)
                    d = {k: lk[k] - prev[k] for k in lk}
                    part += (f" | SPI bad {d['replies_bad']} noreply {d['no_reply']} "
                             f"resend {d['xcvr_resends']} drops {d['xcvr_buffer_drops']}+{d['master_usb_drops']}")
                    self.link_prev[n] = lk
                out.append(part)
                self.win[n] = []

            out.extend(self._usb_report())

            names = [n for n in NAMES if self.by_seq[n]]
            if len(names) >= 2:
                common = set(self.by_seq[names[0]])
                union = set(self.by_seq[names[0]])
                for n in names[1:]:
                    common &= set(self.by_seq[n])
                    union |= set(self.by_seq[n])
                out.append(f"  Packets captured by all {len(names)}: {len(common)}/{len(union)} "
                           f"(last {self.keep} per transceiver)")
                spread = self._phase_spread(names, sorted(common)[-200:])
                if spread:
                    txt = ", ".join(f"{n} {s:.1f} deg" for n, s in spread.items())
                    out.append(f"  Common-phase spread vs {names[0]} (exploratory): {txt}")
            return out

    def _usb_report(self):
        """How busy the master -> PC link is (binary stream only)."""
        d = self.decoder
        now = (d.bytes_in, d.frames_ok, d.frames_bad, time.time())
        prev, self.pc_prev = self.pc_prev, now
        m = self.master
        if m is None:
            if d.frames_ok == 0 and any(self.recent[n] for n in NAMES):
                return ["  USB: text stream (master has older firmware) - reflash it for the binary stream"]
            return []
        what = "HT-LTF only" if m["layout"] == csi_stream.LAYOUT_HT else "full CSI"
        line = (f"  USB master -> PC: {m['usb_Bps'] / 1000:6.1f} kB/s, {m['usb_frames_s']} frames/s "
                f"(format {m['fmt']}, {what}) | master queue peak {m['q_peak']}/{m['q_len']}, "
                f"USB buffer full {m['usb_fail_total']} since boot")
        if self.live and prev and now[3] > prev[3]:
            dt = now[3] - prev[3]
            line += (f" | PC got {(now[0] - prev[0]) / dt / 1000:.1f} kB/s, "
                     f"bad frames +{now[2] - prev[2]}")
        return [line]

    def _phase_spread(self, names, seqs):
        if len(seqs) < 20:
            return {}
        ref = names[0]
        k = np.array(HT_USED, dtype=np.float64)
        out = {}
        for n in names[1:]:
            theta = []
            for s in seqs:
                d = np.unwrap(np.angle(self.by_seq[n][s].h * np.conj(self.by_seq[ref][s].h)))
                _, b = np.polyfit(k, d, 1)
                theta.append(np.exp(1j * b))
            r = float(np.clip(np.abs(np.mean(theta)), 1e-9, 1.0))
            out[n] = math.degrees(math.sqrt(-2.0 * math.log(r)))
        return out


# --------------------------------------------------------------------------

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port", nargs="?", help="the master's serial port (USB6)")
    ap.add_argument("--log", help="save the stream: FILE.bin = raw bytes (compact), FILE.csv = text lines")
    ap.add_argument("--replay", help="play back a log saved with --log (.bin or .csv)")
    ap.add_argument("--fast", action="store_true", help="replay as fast as possible")
    ap.add_argument("--no-plot", action="store_true", help="console only")
    ap.add_argument("--no-descale", action="store_true",
                    help="show |H| exactly as received, without undoing the chip's 2x auto-scale steps")
    ap.add_argument("--snapshot", help="save the plot to this image (after a replay, or on exit)")
    ap.add_argument("--report-every", type=float, default=2.0, help="seconds between console reports")
    args = ap.parse_args()
    if not args.port and not args.replay:
        ap.error("give the master's serial port, or --replay FILE")

    if args.log and args.replay and args.log.lower().endswith(".bin"):
        ap.error("with --replay, --log can only write .csv (it converts the replay to text lines)")
    q = queue.Queue()
    logger = csi_stream.Logger(args.log) if args.log else None
    if args.replay:
        src = ReplaySource(args.replay, q, args.fast or args.no_plot)
    else:
        src = SerialSource(args.port, q, logger)
    state = State(src.decoder, live=not args.replay, descale=not args.no_descale)

    def finish():
        src.stop()          # tells the master to stop streaming
        if logger:
            logger.close()

    def pump():
        while True:
            try:
                t, line = q.get_nowait()
            except queue.Empty:
                return
            if logger:
                logger.line(t, line)
            if line.startswith(("CSX,", "CSH,")):
                c = parse_csx(line, t)
                if c:
                    state.add(c)
            elif line.startswith("STAT,"):
                s = parse_stat(line)
                if s:
                    with state.lock:
                        state.stat[s["name"]] = s
            elif line.startswith("LINK,"):
                lk = parse_link(line)
                if lk:
                    with state.lock:
                        state.link[lk[0]] = lk[1]
            elif line.startswith("MSTR,"):
                m = parse_mstr(line)
                if m:
                    with state.lock:
                        state.master = m
            elif not line.startswith("#"):
                print(f"[master] {line}")

    src.start()
    last = time.time()

    def maybe_report(force=False):
        nonlocal last
        now = time.time()
        if force or now - last >= args.report_every:
            print(f"\n--- {time.strftime('%H:%M:%S')} ---")
            for ln in state.report():
                print(ln)
            last = now

    if args.no_plot:
        try:
            while True:
                pump()
                maybe_report()
                if src.done.is_set() and q.empty():
                    maybe_report(force=True)
                    break
                time.sleep(0.05)
        except KeyboardInterrupt:
            pass
        finish()
        return

    import matplotlib
    if args.snapshot and args.replay:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation

    fig, axs = plt.subplots(2, 4, figsize=(15, 7), sharex=True)
    fig.suptitle("Multi_Ant CSI via master (HT-LTF) - amplitude (top), phase with slope removed (bottom)")

    def draw(_frame=None):
        pump()
        maybe_report()
        with state.lock:
            for i, n in enumerate(NAMES):
                a1, a2 = axs[0][i], axs[1][i]
                a1.cla()
                a2.cla()
                if i == 0:
                    a1.set_ylabel("|H| (HT-LTF)")
                    a2.set_ylabel("phase, slope removed (rad)")
                a2.set_xlabel("sub-carrier")
                a2.set_ylim(-math.pi, math.pi)
                rec = list(state.recent[n])
                st = state.stat.get(n)
                lk = state.link.get(n)
                if lk is not None and not lk["linked"]:
                    a1.set_title(f"{n}: no reply on CS{n[1]}", color="tab:red")
                    continue
                if not rec:
                    a1.set_title(f"{n}: no CSI yet")
                    continue
                for c in rec[:-1]:
                    a1.plot(HT_USED, np.abs(c.h), color="0.8", lw=0.8)
                    a2.plot(HT_USED, detrended_phase(c.h), color="0.8", lw=0.8)
                last_c = rec[-1]
                a1.plot(HT_USED, np.abs(last_c.h), "C0", lw=2)
                a2.plot(HT_USED, detrended_phase(last_c.h), "C1", lw=2)
                title = f"{n}  {last_c.rssi} dBm"
                colour = "black"
                if st:
                    title += f"  {st['verdict']}  rx {st['rx_pct']:.0f}%"
                    colour = VERDICT_COLOUR.get(st["verdict"], "black")
                a1.set_title(title, color=colour)
        return []

    if args.snapshot and args.replay:
        src.join()
        time.sleep(0.2)
        draw()
        maybe_report(force=True)
        fig.tight_layout()
        fig.savefig(args.snapshot, dpi=110)
        print(f"saved {args.snapshot}")
        finish()
        return

    anim = FuncAnimation(fig, draw, interval=250, cache_frame_data=False)
    try:
        plt.show()
        del anim
    finally:
        if args.snapshot:
            fig.savefig(args.snapshot, dpi=110)
        finish()


if __name__ == "__main__":
    sys.exit(main())
