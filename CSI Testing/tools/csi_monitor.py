#!/usr/bin/env python3
"""
csi_monitor.py - live view of CSI from several Multi_Ant transceivers at once.

Written with AI assistance (Claude). Review before relying on it.

Opens each transceiver's USB serial port, turns on its raw CSI stream
(`raw on`) and shows, side by side for every transceiver:
  - top row:    HT-LTF amplitude per sub-carrier (latest packet in colour,
                recent packets in grey)
  - bottom row: HT-LTF phase per sub-carrier with the linear slope removed
Every few seconds it prints, per transceiver, packets per second and RSSI,
how many AP packets were captured by *all* transceivers, and an exploratory
phase-difference spread between transceivers (see README).

Examples
  python csi_monitor.py COM5 COM6 COM7 COM8 --names T1 T2 T3 T4 --log run1.csv
  python csi_monitor.py /dev/ttyACM0 /dev/ttyACM1
  python csi_monitor.py --replay run1.csv               # look at a saved run
  python csi_monitor.py --replay run1.csv --no-plot     # numbers only
  python csi_monitor.py --replay run1.csv --snapshot csi.png

Needs: pip install pyserial numpy matplotlib
"""
import argparse
import collections
import math
import queue
import sys
import threading
import time

import numpy as np

HT_USED = [k for k in range(-28, 29) if k != 0]          # 56 sub-carriers
LLTF_BYTES = 128                                         # LLTF comes first in the buffer


# --------------------------------------------------------------------------
# parsing

class Capture:
    __slots__ = ("name", "seq", "rssi", "nf", "length", "h", "t")

    def __init__(self, name, seq, rssi, nf, length, h, t):
        self.name, self.seq, self.rssi, self.nf = name, seq, rssi, nf
        self.length, self.h, self.t = length, h, t


def parse_csi_line(line, t):
    """Parse one 'CSI,...' line from the transceiver firmware.
    Returns a Capture, or None if the line isn't a usable HT20 capture."""
    parts = line.strip().split(",", 14)
    if len(parts) != 15 or parts[0] != "CSI":
        return None
    try:
        name = parts[1]
        seq = int(parts[2])
        rssi = int(parts[4])
        nf = int(parts[5])
        length = int(parts[12])
        vals = np.array(parts[14].split(), dtype=np.int16)
    except ValueError:
        return None
    if length < 256 or vals.size < 256:
        return None
    ht = vals[LLTF_BYTES:LLTF_BYTES + 128].astype(np.float32)
    imag, real = ht[0::2], ht[1::2]                 # 64 slots: 0..31, -32..-1
    slots = [k if k >= 0 else k + 64 for k in HT_USED]
    h = real[slots] + 1j * imag[slots]
    return Capture(name, seq, rssi, nf, length, h, t)


def detrended_phase(h):
    """Unwrapped phase with the best-fit line across sub-carriers removed.
    The slope comes from timing offset and differs packet to packet; what's
    left is the shape of the channel's phase response."""
    ph = np.unwrap(np.angle(h))
    k = np.array(HT_USED, dtype=np.float32)
    a, b = np.polyfit(k, ph, 1)
    return ph - (a * k + b)


# --------------------------------------------------------------------------
# sources

class SerialSource(threading.Thread):
    def __init__(self, port, name, out_q, log):
        super().__init__(daemon=True)
        self.port, self.name, self.out_q, self.log = port, name, out_q, log

    def run(self):
        import serial  # pyserial
        try:
            ser = serial.Serial(self.port, 115200, timeout=0.2)
        except serial.SerialException as e:
            print(f"[{self.name}] cannot open {self.port}: {e}")
            return
        time.sleep(0.3)
        ser.write(b"\r\nraw on\r\n")
        buf = b""
        while True:
            try:
                chunk = ser.read(4096)
            except serial.SerialException as e:
                print(f"[{self.name}] serial error: {e}")
                return
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode("ascii", "replace").strip()
                if line:
                    self.out_q.put((time.time(), self.name, line))


class ReplaySource(threading.Thread):
    def __init__(self, path, out_q, fast):
        super().__init__(daemon=True)
        self.path, self.out_q, self.fast = path, out_q, fast
        self.done = threading.Event()

    def run(self):
        t0_log = t0_wall = None
        with open(self.path, encoding="ascii", errors="replace") as f:
            for row in f:
                parts = row.rstrip("\n").split(",", 2)
                if len(parts) != 3:
                    continue
                try:
                    t = float(parts[0])
                except ValueError:
                    continue            # header
                if not self.fast:
                    if t0_log is None:
                        t0_log, t0_wall = t, time.time()
                    delay = (t - t0_log) - (time.time() - t0_wall)
                    if delay > 0:
                        time.sleep(delay)
                self.out_q.put((t, parts[1], parts[2]))
        self.done.set()


# --------------------------------------------------------------------------
# state + statistics

class State:
    def __init__(self, names, keep=400):
        self.names = list(names)
        self.recent = {n: collections.deque(maxlen=20) for n in self.names}
        self.by_seq = {n: collections.OrderedDict() for n in self.names}
        self.keep = keep
        self.win = {n: [] for n in self.names}        # captures since last report
        self.lock = threading.Lock()

    def add(self, c):
        with self.lock:
            if c.name not in self.recent:            # a name we didn't expect
                self.names.append(c.name)
                self.recent[c.name] = collections.deque(maxlen=20)
                self.by_seq[c.name] = collections.OrderedDict()
                self.win[c.name] = []
            self.recent[c.name].append(c)
            d = self.by_seq[c.name]
            d[c.seq] = c
            while len(d) > self.keep:
                d.popitem(last=False)
            self.win[c.name].append(c)

    def report(self, elapsed):
        with self.lock:
            names = [n for n in self.names if self.by_seq[n]]
            lines = []
            for n in self.names:
                w = self.win[n]
                if w:
                    seqs = sorted({c.seq for c in w})
                    span = seqs[-1] - seqs[0] + 1
                    rx = 100.0 * len(seqs) / span if span else 0
                    rssi = sum(c.rssi for c in w) / len(w)
                    span_t = w[-1].t - w[0].t          # capture timestamps, so replays are right too
                    rate = (len(w) - 1) / span_t if span_t > 0 else len(w) / elapsed
                    lines.append(f"  {n:>6}: {rate:6.1f} CSI/s  rx {rx:5.1f}%  "
                                 f"RSSI {rssi:5.1f} dBm")
                else:
                    lines.append(f"  {n:>6}: no CSI")
                self.win[n] = []

            if len(names) >= 2:
                common = set(self.by_seq[names[0]])
                for n in names[1:]:
                    common &= set(self.by_seq[n])
                union = set()
                for n in names:
                    union |= set(self.by_seq[n])
                lines.append(f"  Packets captured by all {len(names)}: "
                             f"{len(common)}/{len(union)} of the last {self.keep} per transceiver")
                spread = self._phase_spread(names, sorted(common)[-200:])
                if spread:
                    ref = names[0]
                    txt = ", ".join(f"{n} {s:.1f} deg" for n, s in spread.items())
                    lines.append(f"  Common-phase spread vs {ref} (exploratory): {txt}")
            return lines

    def _phase_spread(self, names, seqs):
        """Exploratory receiver-coherence check, for packets every transceiver
        captured. Per packet: phase of H_n * conj(H_ref) across sub-carriers,
        fit a line, keep the intercept (common phase offset between the two
        receivers; the slope is their timing difference and is discarded).
        Returns the circular spread of that intercept over packets, degrees.
        Receivers locked to a common reference should give a small, steady
        value; free-running receivers give a large one."""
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
# main

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("ports", nargs="*", help="serial ports of the transceivers")
    ap.add_argument("--names", nargs="*", help="labels for the ports (default: name the firmware reports)")
    ap.add_argument("--log", help="save every line to this CSV file")
    ap.add_argument("--replay", help="play back a CSV saved with --log instead of opening ports")
    ap.add_argument("--fast", action="store_true", help="replay as fast as possible")
    ap.add_argument("--no-plot", action="store_true", help="console statistics only")
    ap.add_argument("--snapshot", help="save the plot to this image (after a replay, or on exit)")
    ap.add_argument("--report-every", type=float, default=2.0, help="seconds between console reports")
    args = ap.parse_args()

    if not args.ports and not args.replay:
        ap.error("give one or more serial ports, or --replay FILE")

    q = queue.Queue()
    sources = []
    if args.replay:
        src = ReplaySource(args.replay, q, args.fast or args.no_plot)
        sources.append(src)
    else:
        names = args.names or [None] * len(args.ports)
        for port, name in zip(args.ports, names + [None] * (len(args.ports) - len(names))):
            sources.append(SerialSource(port, name or port, q, None))
    state = State([])
    logf = open(args.log, "w", encoding="ascii") if args.log else None
    if logf:
        logf.write("host_time,port_label,line\n")

    def pump():
        n = 0
        while True:
            try:
                t, src_name, line = q.get_nowait()
            except queue.Empty:
                return n
            c = parse_csi_line(line, t) if line.startswith("CSI,") else None
            # Label: what was logged (replay), the user's --names, or the
            # name the firmware reports.
            label = src_name if (args.replay or args.names or not c) else c.name
            if logf:
                logf.write(f"{t:.4f},{label},{line}\n")
            if c:
                c.name = label
                state.add(c)
                n += 1
            elif not line.startswith("CSI,") and not line.startswith("# CSI,node"):
                print(f"[{label}] {line}")

    for s in sources:
        s.start()

    last_report = time.time()

    def maybe_report(force=False):
        nonlocal last_report
        now = time.time()
        if force or now - last_report >= args.report_every:
            print(f"\n--- {time.strftime('%H:%M:%S')} ---")
            for ln in state.report(max(now - last_report, 1e-3)):
                print(ln)
            last_report = now

    if args.no_plot:
        try:
            while True:
                pump()
                maybe_report()
                if args.replay and sources[0].done.is_set() and q.empty():
                    maybe_report(force=True)
                    break
                time.sleep(0.05)
        except KeyboardInterrupt:
            pass
        if logf:
            logf.close()
        return

    import matplotlib
    if args.snapshot and args.replay:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation

    fig = plt.figure(figsize=(14, 7))
    fig.suptitle("Multi_Ant CSI (HT-LTF) - amplitude (top) and detrended phase (bottom)")
    axes = {}

    def layout():
        fig.clf()
        fig.suptitle("Multi_Ant CSI (HT-LTF) - amplitude (top) and detrended phase (bottom)")
        names = state.names or ["(waiting)"]
        n = len(names)
        for i, name in enumerate(names):
            a1 = fig.add_subplot(2, n, i + 1)
            a2 = fig.add_subplot(2, n, n + i + 1, sharex=a1)
            a1.set_ylabel("|H|" if i == 0 else "")
            a2.set_ylabel("phase (rad)" if i == 0 else "")
            a2.set_xlabel("sub-carrier")
            axes[name] = (a1, a2)

    def draw(_frame=None):
        pump()
        maybe_report()
        with state.lock:
            if set(axes) != set(state.names) and state.names:
                axes.clear()
                layout()
            for i, (name, (a1, a2)) in enumerate(axes.items()):
                rec = list(state.recent.get(name, []))
                a1.cla()
                a2.cla()
                if i == 0:
                    a1.set_ylabel("|H| (HT-LTF)")
                    a2.set_ylabel("phase, slope removed (rad)")
                if not rec:
                    a1.set_title(f"{name}: no CSI yet")
                    continue
                for c in rec[:-1]:
                    a1.plot(HT_USED, np.abs(c.h), color="0.8", lw=0.8)
                    a2.plot(HT_USED, detrended_phase(c.h), color="0.8", lw=0.8)
                last = rec[-1]
                a1.plot(HT_USED, np.abs(last.h), "C0", lw=2)
                a2.plot(HT_USED, detrended_phase(last.h), "C1", lw=2)
                a1.set_title(f"{name}  seq {last.seq}  {last.rssi} dBm")
                a2.set_ylim(-math.pi, math.pi)
                a2.set_xlabel("sub-carrier")
        return []

    layout()
    if args.snapshot and args.replay:
        sources[0].join()
        time.sleep(0.2)
        draw()
        maybe_report(force=True)
        fig.tight_layout()
        fig.savefig(args.snapshot, dpi=110)
        print(f"saved {args.snapshot}")
        return

    anim = FuncAnimation(fig, draw, interval=250, cache_frame_data=False)  
    try:
        plt.show()
        del anim
    finally:
        if args.snapshot:
            fig.savefig(args.snapshot, dpi=110)
        if logf:
            logf.close()


if __name__ == "__main__":
    sys.exit(main())
