#!/usr/bin/env python3
"""
aoa.py - angle of arrival for Multi_Ant V1.1 (AoA v1), on the PC.

Written with AI assistance (Claude). Review before relying on it.

Commands
  reference  Once per antenna setup: with a transmitter at a known angle,
             measure the calibration constants (aoa_constants.json).
  run        Live from the master's USB port: angle estimates as they come.
  replay     Same as run, from a .bin log.
  simulate   Write a .bin log from a simulated board (no hardware needed).

Examples
  python aoa.py reference --port COM9 --angle 0
  python aoa.py run --port COM9 --plot
  python aoa.py replay aoa_20270110_1400.bin --plot result.png
  python aoa.py simulate --scenario reference --out sim_ref.bin
  python aoa.py reference --replay sim_ref.bin --angle 0 --constants sim_constants.json
  python aoa.py simulate --scenario sweep --out sim_sweep.bin
  python aoa.py replay sim_sweep.bin --constants sim_constants.json --plot sweep.png

Files (next to this script unless given):
  array.json          where each antenna sits (cm), reference receiver, channel
  aoa_constants.json  made by `reference`; used by `run` and `replay`

Needs: pip install pyserial numpy matplotlib
"""
import argparse
import csv
import math
import os
import queue
import sys
import threading
import time

import numpy as np

from aoa import calibration, pipeline, sim, stream
from aoa.geometry import Geometry

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_ARRAY = os.path.join(HERE, "array.json")
DEFAULT_CONSTANTS = os.path.join(HERE, "aoa_constants.json")


# --------------------------------------------------------------------------
# input sources

class SerialSource:
    """Reads the master's USB port in a thread; logs raw bytes to a .bin."""

    def __init__(self, port, log_path):
        import serial
        self.ser = serial.Serial(port, 115200, timeout=0.05)
        self.q = queue.Queue()
        self.log = stream.BinLog(log_path) if log_path else None
        self.stop = False
        self.ser.write(stream.STREAM_ON)
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while not self.stop:
            try:
                data = self.ser.read(8192)
            except Exception as e:          # port gone
                self.q.put((time.time(), None, e))
                return
            if data:
                t = time.time()
                if self.log:
                    self.log.write(t, data)
                self.q.put((t, data, None))

    def send(self, text):
        self.ser.write(("\r\n" + text + "\r\n").encode("ascii"))

    def objects(self, dec, timeout=0.2):
        """Decoded objects that arrived since the last call."""
        out = []
        try:
            t, data, err = self.q.get(timeout=timeout)
        except queue.Empty:
            return out
        while True:
            if err:
                raise RuntimeError(f"serial port error: {err}")
            out.extend(dec.feed(data, t))
            try:
                t, data, err = self.q.get_nowait()
            except queue.Empty:
                return out

    def close(self):
        try:
            self.ser.write(stream.STREAM_OFF)
        except Exception:
            pass
        self.stop = True
        time.sleep(0.1)
        self.ser.close()
        if self.log:
            self.log.close()


def load_geometry(path):
    if path is None and os.path.exists(DEFAULT_ARRAY):
        path = DEFAULT_ARRAY
    g = Geometry.load(path)
    if not g.max_spacing_ok():
        print(f"warning: antennas too far apart for this layout (line: over {g.wavelength_m * 50:.2f} cm; "
              f"2-D: over {g.wavelength_m * 45:.2f} cm along x or y): some angles will show a false "
              "peak as strong as the real one")
    return g


def load_constants(path, required=False):
    path = path or DEFAULT_CONSTANTS
    if os.path.exists(path):
        return calibration.Constants.load(path), path
    if required:
        sys.exit(f"no constants file at {path}: run `aoa.py reference` first")
    return None, path


def fmt_est(e):
    if not e.calibrated:
        return (f"{e.host_t:12.2f}  (uncalibrated)  music {e.music:+6.1f}  bartlett {e.bartlett:+6.1f}  "
                f"coherence {e.coherence:.2f}")
    sm = "   -  " if math.isnan(e.angle) else f"{e.angle:+6.1f}"
    flag = "" if e.coherence >= 0.5 else "  (low coherence: multipath or weak signal)"
    return (f"{e.host_t:12.2f}  angle {sm} deg   this window {e.raw:+6.1f}  (music {e.music:+6.1f}, "
            f"bartlett {e.bartlett:+6.1f})  coherence {e.coherence:.2f}{flag}")


# --------------------------------------------------------------------------
# run / replay

class LivePlot:
    def __init__(self, geom):
        import matplotlib.pyplot as plt
        self.plt = plt
        plt.ion()
        self.fig, (self.a1, self.a2) = plt.subplots(2, 1, figsize=(9, 7))
        self.t, self.ang, self.raw = [], [], []
        self.last = 0.0

    def update(self, e):
        self.t.append(e.host_t)
        self.ang.append(e.angle)
        self.raw.append(e.raw if e.calibrated else float("nan"))
        if time.time() - self.last < 0.5:
            return
        self.last = time.time()
        a1, a2 = self.a1, self.a2
        a1.clear()
        if e.grid is not None:
            for p, lab in ((e.p_bartlett, "Bartlett"), (e.p_music, "MUSIC")):
                if p is not None:
                    a1.plot(e.grid, 10 * np.log10(p / np.max(p)), label=lab)
            a1.set_ylim(-30, 1)
            a1.set_xlabel("angle (deg)")
            a1.set_ylabel("dB")
            a1.legend(loc="lower right")
            a1.set_title(f"latest window: {e.raw:+.1f} deg, coherence {e.coherence:.2f}"
                         + ("" if e.calibrated else " (UNCALIBRATED)"))
        a2.clear()
        t0 = self.t[0]
        a2.plot([x - t0 for x in self.t], self.raw, ".", ms=3, color="0.6", label="each window")
        a2.plot([x - t0 for x in self.t], self.ang, "-", color="C3", label="smoothed")
        a2.set_ylim(-90, 90)
        a2.set_xlabel("time (s)")
        a2.set_ylabel("angle (deg)")
        a2.legend(loc="upper left")
        self.fig.tight_layout()
        self.plt.pause(0.001)


def save_plot(ests, path, title):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    cal = [e for e in ests if e.calibrated]
    if not cal:
        print("no calibrated estimates to plot")
        return
    t0 = ests[0].host_t
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(11, 6.5), sharex=True, gridspec_kw={"height_ratios": [3, 1]})
    a1.plot([e.host_t - t0 for e in cal], [e.raw for e in cal], ".", ms=3, color="0.55", label="each window")
    a1.plot([e.host_t - t0 for e in cal], [e.angle for e in cal], "-", color="C3", lw=1.5, label="smoothed")
    a1.set_ylabel("angle (deg)")
    a1.set_ylim(-90, 90)
    a1.set_yticks(range(-90, 91, 30))
    a1.grid(alpha=0.3)
    a1.legend(loc="upper left")
    a1.set_title(title)
    a2.plot([e.host_t - t0 for e in ests], [e.coherence for e in ests], ".", ms=3, color="C0")
    a2.axhline(0.5, color="0.6", lw=0.8, ls="--")
    a2.set_ylim(0, 1.02)
    a2.set_ylabel("coherence")
    a2.set_xlabel("time (s)")
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    print(f"plot saved to {path}")


def make_pipeline(args, geom, constants):
    return pipeline.Pipeline(geom, constants, use_direct=args.direct, window=args.window,
                             method=args.method, min_coherence=args.min_coherence,
                             keep_spectrum=bool(args.plot))


def handle(outs, ests, writer, live_plot, quiet, every):
    for r in outs:
        if isinstance(r, pipeline.Message):
            print(f"{r.host_t:12.2f}  # {r.text}")
        else:
            ests.append(r)
            if writer:
                writer.writerow([f"{r.host_t:.3f}", r.seq_first, r.seq_last, r.n_packets, f"{r.angle:.2f}",
                                 f"{r.raw:.2f}", f"{r.music:.2f}", f"{r.bartlett:.2f}", f"{r.coherence:.3f}",
                                 int(r.calibrated), r.cal_source])
            if live_plot:
                live_plot.update(r)
            if not quiet and len(ests) % every == 0:
                print(fmt_est(r))


def open_csv(path):
    if not path:
        return None, None
    f = open(path, "w", newline="")
    w = csv.writer(f)
    w.writerow(["host_t", "seq_first", "seq_last", "packets", "angle_smoothed", "angle_window",
                "music", "bartlett", "coherence", "calibrated", "calibration"])
    return f, w


def cmd_run(args):
    geom = load_geometry(args.array)
    constants, cpath = load_constants(args.constants)
    if not constants:
        print(f"note: no constants file ({cpath}); angles stay uncalibrated until you run `aoa.py reference`")
    pipe = make_pipeline(args, geom, constants)
    log_path = args.log or time.strftime("aoa_%Y%m%d_%H%M%S.bin")
    src = SerialSource(args.port, log_path)
    print(f"Logging to {log_path}. Elements {', '.join(geom.names)}, reference {geom.reference}. Ctrl+C to stop.")
    if args.cal_now:
        time.sleep(1.0)
        src.send("cal now")
    dec = stream.StreamDecoder()
    ests = []
    f, writer = open_csv(args.csv)
    live = LivePlot(geom) if args.plot else None
    try:
        while True:
            for o in src.objects(dec):
                if isinstance(o, stream.Text) and args.verbose:
                    print(f"[master] {o.line}")
                handle(pipe.feed(o), ests, writer, live, args.quiet, args.every)
    except KeyboardInterrupt:
        print("\nstopped")
    finally:
        src.close()
        if f:
            f.close()
    print(f"{len(ests)} estimates. Log: {log_path}  (replay: python aoa.py replay {log_path})")
    return 0


def cmd_replay(args):
    geom = load_geometry(args.array)
    constants, cpath = load_constants(args.constants)
    if not constants:
        print(f"note: no constants file ({cpath}); angles stay uncalibrated")
    pipe = make_pipeline(args, geom, constants)
    ests = []
    f, writer = open_csv(args.csv)
    for o in stream.replay_objects(args.file):
        handle(pipe.feed(o), ests, writer, None, args.quiet, args.every)
    if f:
        f.close()
    st = pipe.stats
    print(f"{len(ests)} estimates from {st['packets']} complete packets "
          f"({st['incomplete']} missed by some receiver), {st['cal_records']} calibration records")
    if args.plot:
        save_plot(ests, args.plot if isinstance(args.plot, str) else args.file.rsplit(".", 1)[0] + ".png",
                  f"AoA replay: {os.path.basename(args.file)}")
    return 0


# --------------------------------------------------------------------------
# reference

def cmd_reference(args):
    geom = load_geometry(args.array)
    out_path = args.constants or DEFAULT_CONSTANTS
    pipe = pipeline.Pipeline(geom, record_reference=True)
    msgs = []

    def feed_all(objs):
        for o in objs:
            for r in pipe.feed(o):
                if isinstance(r, pipeline.Message):
                    msgs.append(r.text)
                    print(f"  # {r.text}")

    if args.replay:
        feed_all(stream.replay_objects(args.replay))
    else:
        log_path = args.log or time.strftime("aoa_reference_%Y%m%d_%H%M%S.bin")
        src = SerialSource(args.port, log_path)
        dec = stream.StreamDecoder()
        print(f"Logging to {log_path}. Keep the transmitter at {args.angle:+.1f} deg, at least 2 m away, "
              "with a clear line of sight, and keep still.")
        try:
            t_end = time.time() + 30
            while pipe.stats["packets"] < 200 and time.time() < t_end:
                feed_all(src.objects(dec))
            if pipe.stats["packets"] < 200:
                sys.exit("no complete packets from all receivers: is the AP on, are all antennas fitted, "
                         "and are all transceivers running the AoA firmware?")
            print("Receiving. Asking the master to calibrate...")
            src.send("cal now")
            t_end = time.time() + max(args.seconds, 5) + 10
            while time.time() < t_end and not (pipe.last_passes and pipe.stats["packets"] >= args.seconds * 80):
                feed_all(src.objects(dec))
        finally:
            src.close()
    if any("restarted" in m for m in msgs):
        sys.exit("a transceiver restarted during the measurement: run it again")
    if not pipe.last_passes:
        sys.exit("no calibration passes were captured (did the master run `cal now`? is it the AoA firmware?)")
    if len(pipe.ref_packets) < 100:
        sys.exit(f"only {len(pipe.ref_packets)} complete AP packets: need at least 100")

    w, spread = calibration.measure_reference(pipe.ref_packets, geom, args.angle)
    K = calibration.Constants.build(w, pipe.last_passes, geom, args.angle, spread)
    print(f"\nReference: {len(pipe.ref_packets)} AP packets at {args.angle:+.1f} deg")
    print(f"{'receiver':<10}{'w (deg)':>9}{'AP spread':>11}   pass measurements")
    for n in geom.names:
        pm = "; ".join(f"{p.tx} sent: {math.degrees(p.d[n]):+7.1f} deg ({p.spread_deg[n]:.1f} spread, "
                       f"{p.frames[n]} frames)" for p in pipe.last_passes if n in p.d)
        print(f"{n:<10}{math.degrees(w[n]):+9.1f}{spread[n]:10.1f}   {pm or ('(reference)' if n == geom.reference else '-')}")
    problems = [f"{n}: AP phase spread {s:.1f} deg (> 10)" for n, s in spread.items() if s > 10]
    for p in pipe.last_passes:
        problems += [f"{p.tx}->{n}: pass spread {s:.1f} deg (> 10)" for n, s in p.spread_deg.items() if s > 10]
    missing = [n for n in geom.names if n != geom.reference and not any(n in K.K.get(t, {}) for t in K.K)]
    if missing:
        problems.append(f"no pass reached {', '.join(missing)}")
    K.save(out_path)
    print(f"\nSaved {out_path}")
    if problems:
        print("Check these before trusting it:\n  - " + "\n  - ".join(problems))
    return 0


# --------------------------------------------------------------------------
# simulate

def cmd_simulate(args):
    geom = load_geometry(args.array)
    b = sim.SimBoard(geom, hw_seed=args.hw_seed, boot_seed=args.boot_seed, snr_db=args.snr)
    refl = (args.reflection, args.reflection_angle, 15e-9) if args.reflection > 0 else None
    if args.scenario == "reference":
        b.run(10, lambda t: args.angle, cal_at=(3.0,), reflection=refl)
    elif args.scenario == "sweep":
        steps = [-60, -40, -20, 0, 20, 40, 60]
        b.run(6 + 5 * len(steps), lambda t: 0.0 if t < 6 else steps[min(int((t - 6) // 5), len(steps) - 1)],
              cal_at=(3.0,), reflection=refl, period=args.period)
    elif args.scenario == "reboot":
        b.run(30, lambda t: 25.0, cal_at=(3.0,), reboots=[(12.0, 1)], reflection=refl)
    b.write(args.out)
    print(f"wrote {args.out} ({len(b.out)} frames, scenario {args.scenario}, hardware seed {args.hw_seed}, "
          f"boot seed {args.boot_seed}). Use the same --hw-seed for a reference and a run: same 'antennas'.")
    return 0


# --------------------------------------------------------------------------

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)

    def common(p):
        p.add_argument("--array", help="array geometry JSON (default: array.json next to this script)")
        p.add_argument("--constants", help="constants JSON (default: aoa_constants.json next to this script)")

    def estimating(p):
        p.add_argument("--window", type=int, default=20, help="packets per estimate (default 20: 5 per second)")
        p.add_argument("--method", choices=("music", "bartlett"), default="music")
        p.add_argument("--min-coherence", type=float, default=0.5,
                       help="windows below this aren't used for the smoothed angle (default 0.5)")
        p.add_argument("--direct", action="store_true",
                       help="use the corrections measured by `reference` directly (bench use, e.g. with 2 "
                            "antennas): valid only until a transceiver restarts")
        p.add_argument("--csv", help="also write every estimate to this CSV")
        p.add_argument("--quiet", action="store_true", help="don't print each estimate")
        p.add_argument("--every", type=int, default=1, help="print every Nth estimate")

    r = sub.add_parser("run", help="live from the master")
    r.add_argument("--port", required=True, help="the master's USB port (USB6)")
    r.add_argument("--log", help=".bin log name (default aoa_<date>_<time>.bin)")
    r.add_argument("--plot", action="store_true", help="live plot")
    r.add_argument("--cal-now", action="store_true", help="ask the master to calibrate at the start")
    r.add_argument("--verbose", action="store_true", help="also print the master's text lines")
    common(r)
    estimating(r)

    p = sub.add_parser("replay", help="from a .bin log")
    p.add_argument("file")
    p.add_argument("--plot", nargs="?", const=True, help="save a plot (optionally give the PNG name)")
    common(p)
    estimating(p)

    f = sub.add_parser("reference", help="measure the calibration constants (once per antenna setup)")
    src = f.add_mutually_exclusive_group(required=True)
    src.add_argument("--port", help="the master's USB port")
    src.add_argument("--replay", help="use a .bin log instead")
    f.add_argument("--angle", type=float, default=0.0, help="the transmitter's true angle (default 0)")
    f.add_argument("--seconds", type=float, default=10, help="AP packets to collect (default 10 s)")
    f.add_argument("--log", help=".bin log name for a live measurement")
    common(f)

    s = sub.add_parser("simulate", help="write a .bin log from a simulated board")
    s.add_argument("--scenario", choices=("reference", "sweep", "reboot"), default="sweep")
    s.add_argument("--out", required=True)
    s.add_argument("--angle", type=float, default=0.0, help="reference scenario: transmitter angle")
    s.add_argument("--snr", type=float, default=25.0, help="signal-to-noise ratio per receiver, dB")
    s.add_argument("--reflection", type=float, default=0.0, help="reflection amplitude (0-1, 0 = none)")
    s.add_argument("--reflection-angle", type=float, default=-35.0)
    s.add_argument("--period", type=float, default=None, help="recalibrate every N seconds")
    s.add_argument("--hw-seed", type=int, default=1, help="the simulated hardware (keep it for reference + run)")
    s.add_argument("--boot-seed", type=int, default=100, help="this boot's random PLL phases")
    s.add_argument("--array")

    args = ap.parse_args()
    return {"run": cmd_run, "replay": cmd_replay, "reference": cmd_reference, "simulate": cmd_simulate}[args.cmd](args)


if __name__ == "__main__":
    sys.exit(main())
