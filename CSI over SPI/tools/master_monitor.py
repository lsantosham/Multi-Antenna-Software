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
all transceivers, and the exploratory common-phase spread.

Examples
  python master_monitor.py COM9 --log run1.csv
  python master_monitor.py /dev/ttyACM0
  python master_monitor.py --replay run1.csv
  python master_monitor.py --replay run1.csv --no-plot
  python master_monitor.py --replay run1.csv --snapshot csi.png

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

HT_USED = [k for k in range(-28, 29) if k != 0]
HT_SLOTS = [k if k >= 0 else k + 64 for k in HT_USED]
NAMES = ["T1", "T2", "T3", "T4"]
VERDICT_COLOUR = {"PASS": "tab:green", "WARN": "tab:orange", "FAIL": "tab:red"}

LINK_FIELDS = ["polls", "replies_ok", "replies_bad", "no_reply", "stale", "out_of_order",
               "resyncs", "records", "xcvr_polls_bad", "xcvr_resends", "xcvr_buffer_drops",
               "xcvr_queue_drops", "master_usb_drops", "linked"]


# --------------------------------------------------------------------------
# parsing

class Capture:
    __slots__ = ("name", "seq", "rssi", "h", "t")

    def __init__(self, name, seq, rssi, h, t):
        self.name, self.seq, self.rssi, self.h, self.t = name, seq, rssi, h, t


def parse_csx(line, t):
    """CSX,T1,seq,src,rssi,nf,sig,mcs,cwb,stbc,ch,ts,len,fwi,hex"""
    p = line.strip().split(",")
    if len(p) != 15 or p[0] != "CSX":
        return None
    try:
        length = int(p[12])
        raw = bytes.fromhex(p[14])
    except ValueError:
        return None
    if length < 256 or len(raw) < 256:
        return None
    v = np.frombuffer(raw, dtype=np.int8).astype(np.float32)
    ht = v[128:256]
    imag, real = ht[0::2], ht[1::2]
    h = real[HT_SLOTS] + 1j * imag[HT_SLOTS]
    return Capture(p[1], int(p[2]), int(p[4]), h, t)


def parse_stat(line):
    """STAT,T1,window,verdict,received,expected,rssi10,nf10,null10,agree10,cv10,sat100,
       fmt,channel,ap_rate,node,mac,reason"""
    p = line.strip().split(",", 17)
    if len(p) < 17 or p[0] != "STAT":
        return None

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
            "mac": p[16], "reason": p[17] if len(p) > 17 else "",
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


def detrended_phase(h):
    ph = np.unwrap(np.angle(h))
    k = np.array(HT_USED, dtype=np.float32)
    a, b = np.polyfit(k, ph, 1)
    return ph - (a * k + b)


# --------------------------------------------------------------------------
# sources

class SerialSource(threading.Thread):
    def __init__(self, port, out_q):
        super().__init__(daemon=True)
        self.port, self.out_q = port, out_q
        self.done = threading.Event()

    def run(self):
        import serial
        try:
            ser = serial.Serial(self.port, 115200, timeout=0.2)
        except serial.SerialException as e:
            print(f"cannot open {self.port}: {e}")
            self.done.set()
            return
        time.sleep(0.3)
        ser.write(b"\r\nstream on\r\n")
        buf = b""
        while True:
            try:
                chunk = ser.read(16384)
            except serial.SerialException as e:
                print(f"serial error: {e}")
                self.done.set()
                return
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode("ascii", "replace").strip()
                if line:
                    self.out_q.put((time.time(), line))


class ReplaySource(threading.Thread):
    def __init__(self, path, out_q, fast):
        super().__init__(daemon=True)
        self.path, self.out_q, self.fast = path, out_q, fast
        self.done = threading.Event()

    def run(self):
        t0_log = t0_wall = None
        with open(self.path, encoding="ascii", errors="replace") as f:
            for row in f:
                parts = row.rstrip("\n").split(",", 1)
                if len(parts) != 2:
                    continue
                try:
                    t = float(parts[0])
                except ValueError:
                    continue
                if not self.fast:
                    if t0_log is None:
                        t0_log, t0_wall = t, time.time()
                    delay = (t - t0_log) - (time.time() - t0_wall)
                    if delay > 0:
                        time.sleep(delay)
                self.out_q.put((t, parts[1]))
        self.done.set()


# --------------------------------------------------------------------------
# state

class State:
    def __init__(self, keep=400):
        self.keep = keep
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
                             f"null {nd} dB, LLTF~HT {ag} dB){' ' + st['reason'] if st['reason'] else ''}")
                    if st["node"] and st["node"] != int(n[1]):
                        part += f"  !! built as #{st['node']} - CS lines swapped?"
                if lk:
                    prev = self.link_prev.get(n, lk)
                    d = {k: lk[k] - prev[k] for k in lk}
                    part += (f" | SPI bad {d['replies_bad']} noreply {d['no_reply']} "
                             f"resend {d['xcvr_resends']} drops {lk['xcvr_buffer_drops']}+{lk['master_usb_drops']}")
                    self.link_prev[n] = lk
                out.append(part)
                self.win[n] = []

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
    ap.add_argument("--log", help="save every line to this CSV file")
    ap.add_argument("--replay", help="play back a CSV saved with --log")
    ap.add_argument("--fast", action="store_true", help="replay as fast as possible")
    ap.add_argument("--no-plot", action="store_true", help="console only")
    ap.add_argument("--snapshot", help="save the plot to this image (after a replay, or on exit)")
    ap.add_argument("--report-every", type=float, default=2.0, help="seconds between console reports")
    args = ap.parse_args()
    if not args.port and not args.replay:
        ap.error("give the master's serial port, or --replay FILE")

    q = queue.Queue()
    src = ReplaySource(args.replay, q, args.fast or args.no_plot) if args.replay else SerialSource(args.port, q)
    state = State()
    logf = open(args.log, "w", encoding="ascii") if args.log else None
    if logf:
        logf.write("host_time,line\n")

    def pump():
        while True:
            try:
                t, line = q.get_nowait()
            except queue.Empty:
                return
            if logf:
                logf.write(f"{t:.4f},{line}\n")
            if line.startswith("CSX,"):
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
        if logf:
            logf.close()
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
