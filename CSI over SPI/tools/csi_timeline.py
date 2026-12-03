#!/usr/bin/env python3
"""
csi_timeline.py - scrolling view of how each transceiver's CSI changes over time.

Written with AI assistance (Claude). Review before relying on it.

For every transceiver, a waterfall (spectrogram-style) image:
    x = time, y = HT-LTF sub-carrier (-28..28), colour = amplitude |H|
plus two shared panels underneath: RSSI vs time, and |H| at one chosen
sub-carrier vs time, one line per transceiver.

Time comes from the test AP's packet numbers (seq / packets-per-second), not
the PC clock, so all transceivers line up packet-for-packet and a packet a
transceiver missed shows up as a blank column.

Reads every format:
  - the master's binary stream and .bin logs (stream format 2, HT-LTF only)
  - older master text streams / CSI over SPI .csv logs (CSX lines, hex)
  - transceiver raw streams / CSI Testing logs (CSI lines, decimal)

Examples
  Live, through the master (USB6), optionally saving a log:
      python csi_timeline.py COM9
      python csi_timeline.py COM9 --log run2.bin
  Live, transceivers plugged in directly (CSI Testing firmware):
      python csi_timeline.py COM5 COM6 --names T1 T3
  Replay a saved log, scrolling (optionally faster than real time):
      python csi_timeline.py --replay "../run1.csv" --speed 4
  Whole log as one image you can zoom/pan (or save):
      python csi_timeline.py --replay "../run1.csv" --whole
      python csi_timeline.py --replay "../run1.csv" --whole --start 60 --end 120 --snapshot part.png

Options worth knowing: --window (seconds shown while scrolling), --scale
(raw | norm | db), --subcarrier (which one the bottom panel tracks),
--no-descale (show |H| exactly as received: see "CSI scaling" below).

CSI scaling: with automatic scaling (the ESP-IDF default) the transceiver's
chip multiplies each packet's CSI by its own power of two, so |H| jumps 2x
between packets and the waterfalls get stripes. By default this tool undoes
those steps (csi_stream.Descaler, a best guess). Setting a fixed scale on
the transceivers (`scale <shift>` on the master) removes the guessing.

Needs: pip install pyserial numpy matplotlib, and csi_stream.py in this folder.
"""
import argparse
import collections
import math
import queue
import sys
import threading
import time
import warnings

import numpy as np

import csi_stream

KS = list(range(-28, 29))                         # rows of the image, DC (0) left blank
HT_USED = [k for k in KS if k != 0]
HT_SLOTS = [k if k >= 0 else k + 64 for k in HT_USED]
ROW_OF = {k: i for i, k in enumerate(KS)}
USED_ROWS = [ROW_OF[k] for k in HT_USED]


# --------------------------------------------------------------------------
# parsing

def _amp_from_ht(ht_bytes):
    """ht_bytes: 128 int values of the HT-LTF (imag, real per slot 0..31,-32..-1).
    Returns 57 amplitudes for sub-carriers -28..28 (NaN at DC)."""
    imag = ht_bytes[0::2].astype(np.float32)
    real = ht_bytes[1::2].astype(np.float32)
    amp = np.full(len(KS), np.nan, dtype=np.float32)
    amp[USED_ROWS] = np.hypot(real[HT_SLOTS], imag[HT_SLOTS])
    return amp


def parse_line(line, label=None):
    """Return (name, seq, rssi, amp57, scale) for a CSI capture line, else None.
    scale is "auto" or "s<shift>" (see csi_stream.Descaler)."""
    if line.startswith(("CSH,", "CSX,")):          # master stream: hex
        r = csi_stream.ht_bytes_from_record(line)
        if r is None:
            return None
        p, ht_raw = r
        try:
            return (p[1], int(p[2]), int(p[4]), _amp_from_ht(np.frombuffer(ht_raw, dtype=np.int8)),
                    csi_stream.record_scale(p))
        except ValueError:
            return None
    if line.startswith("CSI,"):                    # transceiver raw: decimal
        p = line.split(",", 14)
        if len(p) != 15:
            return None
        try:
            if int(p[12]) < 256:
                return None
            vals = np.array(p[14].split()[:256], dtype=np.int16)
            if vals.size < 256:
                return None
            return (label or p[1]), int(p[2]), int(p[4]), _amp_from_ht(vals[128:256]), "auto"
        except ValueError:
            return None
    return None


def ap_rate_from_line(line):
    """Pick the AP packet rate out of STAT lines or '[name chN 100/s]' summaries."""
    if line.startswith("STAT,"):
        p = line.split(",")
        if len(p) > 14 and p[14].isdigit() and int(p[14]) > 0:
            return int(p[14])
    elif "/s]" in line and line.lstrip("# ").startswith("["):
        try:
            return int(line.split("/s]")[0].split()[-1])
        except ValueError:
            pass
    return None


def read_log_rows(path):
    """Yield (host_time, label_or_None, line) from any log format (.bin or .csv)."""
    return csi_stream.read_log(path)


# --------------------------------------------------------------------------
# data store

class Store:
    def __init__(self, rate, keep_s, descale=True):
        self.rate = rate
        self.descalers = {} if descale else None   # name -> csi_stream.Descaler
        self.keep = int(keep_s * rate) + 50
        self.data = collections.OrderedDict()   # name -> OrderedDict(seq -> (rssi, amp))
        self.newest = None
        self.first = None           # time 0 = first packet seen
        self.lock = threading.Lock()

    def add(self, name, seq, rssi, amp, scale="auto"):
        """Records must arrive in order per transceiver (they do: the master
        delivers each one once, in order) for the 2x-step correction."""
        if self.descalers is not None:
            d = self.descalers.setdefault(name, csi_stream.Descaler())
            amp = amp * d.factor(float(np.nanmean(amp)), scale)
        with self.lock:
            d = self.data.setdefault(name, collections.OrderedDict())
            d[seq] = (rssi, amp)
            while len(d) > self.keep:
                d.popitem(last=False)
            if self.newest is None or seq > self.newest:
                self.newest = seq
            if self.first is None or seq < self.first:
                self.first = seq

    def names(self):
        with self.lock:
            return sorted(self.data)

    def window(self, name, seq_lo, seq_hi):
        """Arrays for seq_lo..seq_hi inclusive: image (57 x N), rssi (N)."""
        n = seq_hi - seq_lo + 1
        img = np.full((len(KS), n), np.nan, dtype=np.float32)
        rssi = np.full(n, np.nan, dtype=np.float32)
        with self.lock:
            d = self.data.get(name, {})
            for s, (r, a) in d.items():
                if seq_lo <= s <= seq_hi:
                    img[:, s - seq_lo] = a
                    rssi[s - seq_lo] = r
        return img, rssi


def apply_scale(img, mode):
    if mode == "norm":                       # each packet divided by its mean: shape only
        with warnings.catch_warnings(), np.errstate(invalid="ignore", divide="ignore"):
            warnings.simplefilter("ignore", RuntimeWarning)       # missing packets
            return img / np.nanmean(img, axis=0, keepdims=True)
    if mode == "db":
        with np.errstate(divide="ignore"):
            return 20 * np.log10(np.maximum(img, 1e-3))
    return img


def smooth(x, n):
    """NaN-aware moving average over n packets. Short gaps (missed packets)
    are bridged; gaps longer than the window stay gaps."""
    if n <= 1:
        return x
    ok = np.isfinite(x)
    k = np.ones(n, dtype=np.float32)
    num = np.convolve(np.where(ok, x, 0), k, mode="same")
    den = np.convolve(ok.astype(np.float32), k, mode="same")
    with np.errstate(invalid="ignore", divide="ignore"):
        out = num / den
    out[den == 0] = np.nan
    return out


def colour_limits(img):
    v = img[np.isfinite(img)]
    if v.size == 0:
        return 0, 1
    lo, hi = np.percentile(v, [2, 98])
    return (lo, hi) if hi > lo else (lo, lo + 1)


# --------------------------------------------------------------------------
# sources (live serial / replay)

class SerialSource(threading.Thread):
    def __init__(self, port, label, command, stop_command, out_q, logger=None):
        super().__init__(daemon=True)
        self.port, self.label, self.out_q, self.logger = port, label, out_q, logger
        self.command, self.stop_command = command, stop_command
        self.decoder = csi_stream.StreamDecoder()     # binary frames and/or text lines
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
        ser.write(self.command)
        while True:
            try:
                chunk = ser.read(max(1, min(ser.in_waiting, 65536)))
            except serial.SerialException as e:
                print(f"{self.port}: {e}")
                self.done.set()
                return
            if not chunk:
                continue
            t = time.time()
            if self.logger:
                self.logger.raw(t, chunk)
            for line in self.decoder.feed(chunk):
                if self.logger:
                    self.logger.line(t, line)
                self.out_q.put((t, self.label, line))

    def stop(self):
        try:
            if self.ser:
                self.ser.write(self.stop_command)
        except Exception:
            pass


class ReplaySource(threading.Thread):
    def __init__(self, path, out_q, speed, start_s):
        super().__init__(daemon=True)
        self.path, self.out_q, self.speed, self.start_s = path, out_q, speed, start_s
        self.done = threading.Event()

    def run(self):
        t_first = t0_log = t0_wall = None
        for t, label, line in read_log_rows(self.path):
            if t_first is None:
                t_first = t
            if t - t_first < self.start_s:
                if not line.startswith(("CSX", "CSH", "CSI")):
                    self.out_q.put((t, label, line))       # still pick up rate info
                continue
            if self.speed > 0:
                if t0_log is None:
                    t0_log, t0_wall = t, time.time()
                delay = (t - t0_log) / self.speed - (time.time() - t0_wall)
                if delay > 0:
                    time.sleep(delay)
            while self.out_q.qsize() > 20000:                # don't run away from the plot
                time.sleep(0.01)
            self.out_q.put((t, label, line))
        self.done.set()


# --------------------------------------------------------------------------
# plotting

def build_figure(names, args, plt):
    n = len(names)
    heights = [3] * n + [1.6, 1.6]
    fig, axs = plt.subplots(n + 2, 1, figsize=(13, 2.1 * n + 4), sharex=True,
                            gridspec_kw={"height_ratios": heights})
    label = {"raw": "|H|", "norm": "|H| / packet mean", "db": "|H| (dB)"}[args.scale]
    avg = f"; line panels: {args.smooth}-packet moving average" if args.smooth > 1 else ""
    ds = "chip's 2x auto-scale steps undone" if not args.no_descale else "as received (2x auto-scale steps NOT undone)"
    fig.suptitle(f"CSI over time - HT-LTF {label} per sub-carrier, {ds}\n"
                 f"(blank column = packet not received{avg})")
    images = {}
    for i, name in enumerate(names):
        ax = axs[i]
        im = ax.imshow(np.full((len(KS), 2), np.nan), aspect="auto", origin="lower",
                       interpolation="nearest", cmap="viridis", extent=[0, 1, KS[0] - 0.5, KS[-1] + 0.5])
        ax.set_ylabel(f"{name}\nsub-carrier")
        ax.set_yticks([-28, -14, 0, 14, 28])
        fig.colorbar(im, ax=ax, pad=0.01, fraction=0.025)
        images[name] = im
    ax_rssi, ax_sc = axs[n], axs[n + 1]
    ax_rssi.set_ylabel("RSSI\n(dBm)")
    ax_sc.set_ylabel(f"{label}\nk={args.subcarrier}")
    ax_sc.set_xlabel("time (s) since the first packet, from AP packet numbers")
    lines_rssi, lines_sc = {}, {}
    for i, name in enumerate(names):
        (lines_rssi[name],) = ax_rssi.plot([], [], lw=1, color=f"C{i}", label=name)
        (lines_sc[name],) = ax_sc.plot([], [], lw=1, color=f"C{i}", label=name)
    ax_rssi.legend(loc="upper left", ncol=len(names), fontsize=8)
    for ax in (ax_rssi, ax_sc):
        ax.grid(alpha=0.3)
    # colorbar placeholders keep the bottom panels aligned with the images
    for ax in (ax_rssi, ax_sc):
        ax.figure.colorbar(images[names[0]], ax=ax, pad=0.01, fraction=0.025).ax.set_visible(False)
    return fig, axs, images, lines_rssi, lines_sc


def render(store, names, seq_lo, seq_hi, art, args, max_cols=None):
    fig, axs, images, lines_rssi, lines_sc = art
    rate = store.rate
    base = store.first or 0
    t0, t1 = (seq_lo - base) / rate, (seq_hi + 1 - base) / rate
    row_sc = ROW_OF.get(args.subcarrier, ROW_OF[10])
    rssi_all, sc_all = [], []
    for name in names:
        img, rssi = store.window(name, seq_lo, seq_hi)
        img = apply_scale(img, args.scale)
        sc = smooth(img[row_sc].copy(), args.smooth)
        rssi = smooth(rssi, args.smooth)
        t = (seq_lo - base + np.arange(img.shape[1])) / rate
        if max_cols and img.shape[1] > max_cols:            # whole-log view: average into bins
            f = int(math.ceil(img.shape[1] / max_cols))
            pad = (-img.shape[1]) % f
            img = np.pad(img, ((0, 0), (0, pad)), constant_values=np.nan)
            with warnings.catch_warnings():
                warnings.simplefilter("ignore", RuntimeWarning)   # all-NaN bins stay NaN
                img = np.nanmean(img.reshape(img.shape[0], -1, f), axis=2)
        im = images[name]
        im.set_data(img)
        im.set_extent([t0, t1, KS[0] - 0.5, KS[-1] + 0.5])
        im.set_clim(*colour_limits(img))
        lines_rssi[name].set_data(t, rssi)
        lines_sc[name].set_data(t, sc)
        rssi_all.append(rssi)
        sc_all.append(sc)
    for ax, series in ((axs[-2], rssi_all), (axs[-1], sc_all)):
        v = np.concatenate(series) if series else np.array([])
        v = v[np.isfinite(v)]
        if v.size:
            lo, hi = np.percentile(v, [1, 99])
            span = max(hi - lo, 1e-6)
            ax.set_ylim(lo - 0.1 * span, hi + 0.1 * span)
    axs[-1].set_xlim(t0, t1)


# --------------------------------------------------------------------------

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("ports", nargs="*", help="master port, or several transceiver ports (with --direct)")
    ap.add_argument("--direct", action="store_true",
                    help="ports are transceivers running CSI Testing firmware (default if more than one port)")
    ap.add_argument("--names", nargs="*", help="labels for directly connected transceivers")
    ap.add_argument("--replay", help="CSV log from master_monitor.py or csi_monitor.py (--log)")
    ap.add_argument("--speed", type=float, default=1.0, help="replay speed factor (default 1 = real time)")
    ap.add_argument("--start", type=float, default=0.0, help="replay/whole: skip this many seconds of the log")
    ap.add_argument("--end", type=float, default=None, help="whole: stop this many seconds into the log")
    ap.add_argument("--whole", action="store_true", help="draw the whole log (or --start..--end) as one image")
    ap.add_argument("--window", type=float, default=10.0, help="seconds shown while scrolling (default 10)")
    ap.add_argument("--rate", type=int, default=None, help="AP packets/s (default: read from the log, else 100)")
    ap.add_argument("--scale", choices=["raw", "norm", "db"], default="raw",
                    help="raw |H|; norm = each packet divided by its mean (removes gain changes); db")
    ap.add_argument("--subcarrier", type=int, default=10, help="sub-carrier tracked in the bottom panel")
    ap.add_argument("--no-descale", action="store_true",
                    help="show |H| exactly as received, without undoing the chip's 2x auto-scale steps")
    ap.add_argument("--smooth", type=int, default=10,
                    help="moving average (packets) for the two line panels; 1 = off (default 10)")
    ap.add_argument("--snapshot", help="save the figure to this image")
    ap.add_argument("--log", help="live: also save the stream (FILE.bin = raw, compact; FILE.csv = text lines)")
    args = ap.parse_args()
    if args.subcarrier not in HT_USED:
        ap.error("--subcarrier must be -28..28, not 0")
    if not args.ports and not args.replay:
        ap.error("give serial port(s) or --replay FILE")
    if args.log and (args.replay or len(args.ports) != 1):
        ap.error("--log works live with one port (use master_monitor.py --replay X --log Y.csv to convert)")

    import matplotlib
    if args.snapshot and (args.whole or args.replay):
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    # ---------------- whole-log mode ----------------
    if args.whole:
        if not args.replay:
            ap.error("--whole needs --replay FILE")
        rate = args.rate
        store = Store(rate or 100, keep_s=10 ** 7, descale=not args.no_descale)
        t_first = None
        n = 0
        print("reading log...", flush=True)
        for t, label, line in read_log_rows(args.replay):
            if t_first is None:
                t_first = t
            if rate is None:
                r = ap_rate_from_line(line)
                if r:
                    rate = store.rate = r
            if t - t_first < args.start or (args.end is not None and t - t_first > args.end):
                continue
            c = parse_line(line, label)
            if c:
                store.add(*c)
                n += 1
        names = store.names()
        if not names:
            print("no CSI captures found in that range")
            return 1
        lo = min(min(store.data[nm]) for nm in names)
        hi = max(max(store.data[nm]) for nm in names)
        print(f"{n} captures from {', '.join(names)}, {(hi - lo + 1) / store.rate:.1f} s of AP packets "
              f"at {store.rate}/s")
        for nm in names:
            got = len(store.data[nm])
            span = max(store.data[nm]) - min(store.data[nm]) + 1
            print(f"  {nm}: {got} packets, {100.0 * got / span:.1f}% of its span")
        art = build_figure(names, args, plt)
        render(store, names, lo, hi, art, args, max_cols=4000)
        art[0].tight_layout()
        if args.snapshot:
            art[0].savefig(args.snapshot, dpi=110)
            print(f"saved {args.snapshot}")
        else:
            plt.show()
        return 0

    # ---------------- scrolling mode (live or replay) ----------------
    q = queue.Queue()
    sources = []
    logger = csi_stream.Logger(args.log) if args.log else None
    if args.replay:
        sources.append(ReplaySource(args.replay, q, 0 if args.snapshot else args.speed, args.start))
    else:
        direct = args.direct or len(args.ports) > 1
        labels = args.names or []
        for i, port in enumerate(args.ports):
            label = labels[i] if i < len(labels) else None
            if direct:
                cmd, stop = b"\r\nraw on\r\n", b"\r\nraw off\r\n"
            else:
                cmd, stop = csi_stream.STREAM_CMD, csi_stream.STREAM_OFF_CMD
            sources.append(SerialSource(port, label, cmd, stop, q, logger))
    for s in sources:
        s.start()

    store = Store(args.rate or 100, keep_s=args.window * 2, descale=not args.no_descale)
    rate_locked = [args.rate is not None]

    def pump(limit=20000):
        for _ in range(limit):
            try:
                _t, label, line = q.get_nowait()
            except queue.Empty:
                return
            if not rate_locked[0]:
                r = ap_rate_from_line(line)
                if r:
                    store.rate = r
                    rate_locked[0] = True
            if not line.startswith(("CSX,", "CSH,", "CSI,", "STAT,", "LINK,", "MSTR,", "#", "[")):
                print(f"[device] {line}")
            c = parse_line(line, label)
            if c:
                store.add(*c)

    if args.snapshot and args.replay:
        sources[0].join()
        pump(limit=10 ** 9)
    else:
        # Wait for the first captures, then 2 s more so every transceiver
        # that is sending shows up before the figure is laid out.
        print("waiting for CSI...", flush=True)
        first = None
        while True:
            pump()
            if store.names() and first is None:
                first = time.time()
            if first and (time.time() - first > 2.0 or len(store.names()) >= 4):
                break
            if all(s.done.is_set() for s in sources) and q.empty():
                break
            time.sleep(0.05)
    names = store.names()
    if not names:
        print("no CSI captures received")
        return 1
    print(f"showing {', '.join(names)} (AP {store.rate} packets/s)")
    art = build_figure(names, args, plt)

    def draw(_frame=None):
        pump()
        extra = [n for n in store.names() if n not in names]
        if extra and not getattr(draw, "warned", False):
            print(f"note: {', '.join(extra)} started sending later - restart to include it")
            draw.warned = True
        if store.newest is not None:
            hi = store.newest
            lo = hi - int(args.window * store.rate) + 1
            render(store, names, lo, hi, art, args)
        return []

    if args.snapshot and args.replay:
        draw()
        art[0].tight_layout()
        art[0].savefig(args.snapshot, dpi=110)
        print(f"saved {args.snapshot} (last {args.window:.0f} s of the log)")
        return 0

    from matplotlib.animation import FuncAnimation
    art[0].tight_layout()
    anim = FuncAnimation(art[0], draw, interval=200, cache_frame_data=False)
    try:
        plt.show()
    finally:
        del anim
        if args.snapshot:
            art[0].savefig(args.snapshot, dpi=110)
        for s in sources:
            if hasattr(s, "stop"):
                s.stop()
        if logger:
            logger.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
