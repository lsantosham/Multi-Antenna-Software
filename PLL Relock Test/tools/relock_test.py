#!/usr/bin/env python3
"""
relock_test.py - two-antenna PLL relock test for Multi_Ant V1.1.

Written with AI assistance (Claude). Review before relying on it.

Question: when a transceiver transmits and then goes back to receiving, does
its PLL keep the same phase? Two-pass AoA self-calibration needs it to.

Setup: antenna on the device under test (DUT, e.g. Transceiver-2) and on a
reference receiver (REF, e.g. Transceiver-3), both running this folder's
firmware, both on USB. The CSI Testing access point transmits 100 packets/s.

What the script does (about 3 minutes with the defaults):
  1. Waits until both transceivers are receiving CSI.
  2. Runs --trials BURST trials and --trials MARK trials in random order.
       burst: the DUT transmits a few frames, then goes back to receiving.
       mark:  the same timing with no transmission (control: normal drift).
  3. Runs --hops HOP trials: the DUT briefly changes channel and comes back.
     A channel change is known to re-lock the PLL, so these must show a jump.
     This proves the test can see a relock.
  4. Optionally (--resets N) restarts the DUT N times, another known relock.
  For every trial it measures the DUT-vs-REF phase in the second before and
  the second after, and reports the change. Then it gives a verdict.

Examples
  python relock_test.py --dut COM5 --ref COM7                   # run the test
  python relock_test.py --dut COM5 --ref COM7 --trials 30 --resets 1
  python relock_test.py --replay relock_20261209_1130.csv       # re-analyse a log
  python relock_test.py --replay run.csv --plot result.png --no-show

Needs: pip install pyserial numpy matplotlib
"""
import argparse
import math
import queue
import random
import sys
import threading
import time

import numpy as np

HT_USED = [k for k in range(-28, 29) if k != 0]          # 56 sub-carriers
K = np.array(HT_USED, dtype=np.float64)
LLTF_BYTES = 128                                         # LLTF comes first in the buffer
LABELS = ("DUT", "REF")


# --------------------------------------------------------------------------
# parsing (CSI line format is the same as CSI Testing)

def parse_csi(line):
    """'CSI,node,seq,...,v0 v1 ...' -> (seq, H over HT_USED) or None."""
    parts = line.split(",", 14)
    if len(parts) != 15 or parts[0] != "CSI":
        return None
    try:
        seq = int(parts[2])
        length = int(parts[12])
        vals = np.array(parts[14].split(), dtype=np.int16)
    except ValueError:
        return None
    if length < 256 or vals.size < 256:
        return None
    ht = vals[LLTF_BYTES:LLTF_BYTES + 128].astype(np.float64)
    imag, real = ht[0::2], ht[1::2]                 # 64 slots: 0..31, -32..-1
    slots = [k if k >= 0 else k + 64 for k in HT_USED]
    h = real[slots] + 1j * imag[slots]
    if not np.any(h):
        return None
    return seq, h


def parse_evt(line):
    """'EVT,node,KIND,id,seq0,seq1,sent,failed,t_us' -> dict or None."""
    p = line.split(",")
    if len(p) != 9 or p[0] != "EVT":
        return None
    try:
        return {"node": p[1], "kind": p[2], "id": int(p[3]), "seq0": int(p[4]), "seq1": int(p[5]),
                "sent": int(p[6]), "failed": int(p[7]), "t_us": int(p[8])}
    except ValueError:
        return None


def rel_phase(h_dut, h_ref):
    """Common phase of DUT relative to REF for one packet, in radians.
    The phase of H_dut * conj(H_ref) across sub-carriers is a straight line:
    the slope is the two receivers' timing difference (varies per packet) and
    the intercept is their phase difference, which is what the PLL sets."""
    d = np.unwrap(np.angle(h_dut * np.conj(h_ref)))
    _, b = np.polyfit(K, d, 1)
    return b


def wrap_deg(x):
    return (x + 180.0) % 360.0 - 180.0


# --------------------------------------------------------------------------
# collected data

class Data:
    """Everything seen so far: CSI by port label, events, PC actions."""

    def __init__(self):
        self.h = {lab: {} for lab in LABELS}        # label -> seq -> H
        self.events = []                            # parsed EVT dicts, plus 'label' and 'host_t'
        self.pc = []                                # (host_t, text)
        self.lock = threading.Lock()
        self.cond = threading.Condition(self.lock)
        self.last_csi_t = {lab: 0.0 for lab in LABELS}

    def add_line(self, t, label, line):
        with self.cond:
            if label in self.h and line.startswith("CSI,"):
                r = parse_csi(line)
                if r:
                    self.h[label][r[0]] = r[1]
                    self.last_csi_t[label] = t
            elif line.startswith("EVT,"):
                e = parse_evt(line)
                if e:
                    e["label"], e["host_t"] = label, t
                    self.events.append(e)
                    self.cond.notify_all()
            elif label == "PC":
                self.pc.append((t, line))

    def theta(self, lo=None, hi=None):
        """seq -> DUT-vs-REF phase (rad), for packets both captured
        (only lo <= seq < hi if given)."""
        with self.lock:
            common = sorted(set(self.h["DUT"]) & set(self.h["REF"]))
            if lo is not None:
                common = [s for s in common if lo <= s < hi]
            return {s: rel_phase(self.h["DUT"][s], self.h["REF"][s]) for s in common}

    def wait_event(self, label, kind, after_t, ev_id=None, timeout=5.0):
        deadline = time.time() + timeout
        with self.cond:
            while True:
                for e in reversed(self.events):
                    if (e["label"] == label and e["kind"] == kind and e["host_t"] >= after_t
                            and (ev_id is None or e["id"] == ev_id)):
                        return e
                left = deadline - time.time()
                if left <= 0:
                    return None
                self.cond.wait(left)


# --------------------------------------------------------------------------
# analysis

def window_phase(theta, lo, hi):
    """Circular mean (deg) and spread (deg) of theta over seqs lo <= s < hi."""
    v = [theta[s] for s in range(lo, hi) if s in theta]
    if not v:
        return None, None, 0
    z = np.mean(np.exp(1j * np.array(v)))
    r = float(np.clip(abs(z), 1e-12, 1.0))
    return math.degrees(np.angle(z)), math.degrees(math.sqrt(-2.0 * math.log(r))), len(v)


def trial_delta(theta, ev, rate, window_s, guard_s):
    """Phase change across one event: mean of the window after minus before."""
    w = max(1, int(round(window_s * rate)))
    g = int(round(guard_s * rate))
    b_mean, b_sd, b_n = window_phase(theta, ev["seq0"] - g - w, ev["seq0"] - g + 1)
    a_mean, a_sd, a_n = window_phase(theta, ev["seq1"] + g, ev["seq1"] + g + w)
    need = max(10, int(0.3 * w))
    if b_n < need or a_n < need:
        return None
    return {"delta": wrap_deg(a_mean - b_mean), "before": b_mean, "after": a_mean,
            "sd": max(b_sd, a_sd), "n_before": b_n, "n_after": a_n}


def analyse(data, rate, window_s, guard_s, min_thr):
    theta = data.theta()
    trials = []
    for e in data.events:
        if e["label"] != "DUT" and e["kind"] != "RESET":
            continue
        if e["kind"] not in ("BURST", "MARK", "HOP", "RESET"):
            continue
        r = trial_delta(theta, e, rate, window_s, guard_s)
        trials.append({**e, **(r or {}), "ok": r is not None})

    def deltas(kind):
        return np.array([t["delta"] for t in trials if t["kind"] == kind and t["ok"]])

    d_mark, d_burst = deltas("MARK"), deltas("BURST")
    d_relock = np.concatenate([deltas("HOP"), deltas("RESET")])
    rms_mark = float(np.sqrt(np.mean(d_mark ** 2))) if d_mark.size else float("nan")
    thr = max(min_thr, 4.0 * rms_mark) if d_mark.size else float("nan")

    res = {"theta": theta, "trials": trials, "thr": thr, "rms_mark": rms_mark,
           "n_common": len(theta)}
    res["rms_burst"] = float(np.sqrt(np.mean(d_burst ** 2))) if d_burst.size else float("nan")
    res["max_burst"] = float(np.max(np.abs(d_burst))) if d_burst.size else float("nan")
    res["n_exceed"] = int(np.sum(np.abs(d_burst) > thr)) if d_burst.size else 0
    res["relock_seen"] = int(np.sum(np.abs(d_relock) > max(thr, 20.0))) if d_relock.size else 0
    res["n_relock"] = int(d_relock.size)

    # Did the DUT really transmit? Firmware counts, and the REF's 'heard' counter.
    bursts = [t for t in trials if t["kind"] == "BURST"]
    res["tx_failed"] = sum(1 for t in bursts if t["sent"] == 0)
    heard = [e for e in data.events if e["label"] == "REF" and e["kind"] == "HEARD"]
    res["heard_total"] = (heard[-1]["seq1"] - heard[0]["seq1"]) if len(heard) >= 2 else None

    # verdict
    notes = []
    if d_mark.size < 5 or d_burst.size < 5:
        verdict = "INCONCLUSIVE"
        notes.append(f"too few usable trials (mark {d_mark.size}, burst {d_burst.size}); "
                     "check both transceivers receive the AP steadily")
    elif rms_mark > 10.0:
        verdict = "INCONCLUSIVE"
        notes.append(f"the control (no transmit) already moves {rms_mark:.1f} deg RMS: the "
                     "measurement is too noisy. Keep everything still, move the AP closer, "
                     "and check RSSI on both")
    elif res["tx_failed"] == len(bursts):
        verdict = "INCONCLUSIVE"
        notes.append("the DUT reported no frames sent in any burst")
    elif res["n_exceed"] == 0:
        verdict = "NO RELOCK"
        notes.append(f"every burst stayed within {thr:.1f} deg (4x the control's RMS, min {min_thr:g} deg)")
    elif res["n_exceed"] >= 0.5 * d_burst.size:
        verdict = "RELOCK"
        notes.append(f"{res['n_exceed']}/{d_burst.size} bursts moved the phase by more than {thr:.1f} deg")
    elif res["n_exceed"] >= 2:
        verdict = "SOMETIMES RELOCKS"
        notes.append(f"{res['n_exceed']}/{d_burst.size} bursts moved the phase by more than {thr:.1f} deg; "
                     "the rest didn't. Check the plot: real relocks are sudden steps, not slow drift")
    else:
        verdict = "INCONCLUSIVE"
        notes.append(f"1/{d_burst.size} bursts moved the phase by more than {thr:.1f} deg. One outlier can "
                     "be a disturbance (someone moving nearby). Repeat with --trials 40")

    if res["n_relock"] == 0:
        notes.append("no hop/reset controls ran, so it is not confirmed that this setup can see a relock")
    elif res["relock_seen"] == 0:
        notes.append("WARNING: no hop/reset control showed a jump either. Either the test can't see "
                     "a relock (check the setup), or channel changes don't re-lock on this chip. "
                     "Treat a NO RELOCK verdict with caution")
        if verdict == "NO RELOCK":
            verdict = "INCONCLUSIVE"
    if res["heard_total"] is not None and res["heard_total"] == 0 and bursts:
        notes.append("the REF heard none of the DUT's burst frames: check the DUT's antenna. "
                     "(The firmware reported them sent.)")
    res["verdict"], res["notes"] = verdict, notes
    return res


def print_report(res, rate):
    print("\n" + "=" * 72)
    print("PLL relock test - results")
    print("=" * 72)
    print(f"Packets captured by both DUT and REF: {res['n_common']} (~{res['n_common'] / rate:.0f} s)")
    print(f"\n{'#':>3}  {'kind':<6} {'id':>4}  {'change':>8}  {'spread':>7}  {'n before/after':>14}  note")
    for i, t in enumerate(res["trials"], 1):
        if not t["ok"]:
            print(f"{i:>3}  {t['kind']:<6} {t['id']:>4}  {'-':>8}  {'-':>7}  {'-':>14}  not enough packets around it")
            continue
        flag = ""
        if t["kind"] == "BURST":
            flag = "MOVED" if abs(t["delta"]) > res["thr"] else ""
            if t["sent"] == 0:
                flag += " (no frames sent)"
        elif t["kind"] in ("HOP", "RESET"):
            flag = "jump (expected)" if abs(t["delta"]) > max(res["thr"], 20.0) else "no jump?"
        print(f"{i:>3}  {t['kind']:<6} {t['id']:>4}  {t['delta']:+7.1f}°  {t['sd']:6.1f}°  "
              f"{t['n_before']:>6}/{t['n_after']:<7}  {flag}")
    print()
    print(f"Control (MARK) phase change, RMS : {res['rms_mark']:.2f} deg")
    print(f"BURST phase change, RMS          : {res['rms_burst']:.2f} deg  (largest {res['max_burst']:.1f} deg)")
    print(f"Threshold                        : {res['thr']:.1f} deg")
    print(f"Hop/reset controls that jumped   : {res['relock_seen']}/{res['n_relock']}")
    if res["heard_total"] is not None:
        print(f"Burst frames heard by REF        : {res['heard_total']}")
    print(f"\nVERDICT: {res['verdict']}")
    for n in res["notes"]:
        print(f"  - {n}")
    meaning = {
        "NO RELOCK": "Transmitting doesn't disturb the PLL phase: two-pass self-calibration is viable.",
        "RELOCK": "Transmitting re-locks the PLL: two-pass self-calibration won't work as planned.",
        "SOMETIMES RELOCKS": "Transmitting re-locks the PLL some of the time: self-calibration "
                             "can't be trusted after a pass without an extra check.",
        "INCONCLUSIVE": "Fix the issue above and run again.",
    }
    print(f"  => {meaning[res['verdict']]}")
    print("=" * 72)


def plot(res, rate, path, show):
    import matplotlib
    if not show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    colors = {"BURST": "C3", "MARK": "0.55", "HOP": "C0", "RESET": "C2"}
    th = res["theta"]
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(12, 7.5), gridspec_kw={"height_ratios": [3, 2]})
    if th:
        seqs = np.array(sorted(th))
        t = (seqs - seqs[0]) / rate
        a1.plot(t, np.degrees(np.array([th[s] for s in seqs])), ".", ms=1.5, color="k", alpha=0.5)
        for tr in res["trials"]:
            a1.axvline((tr["seq0"] - seqs[0]) / rate, color=colors[tr["kind"]], lw=0.8, alpha=0.7)
    a1.set_ylim(-180, 180)
    a1.set_yticks(range(-180, 181, 60))
    a1.set_ylabel("DUT phase relative to REF (deg)")
    a1.set_xlabel("time (s, from AP packet numbers)")
    a1.set_title(f"PLL relock test: {res['verdict']}")
    for k, c in colors.items():
        a1.plot([], [], color=c, label=k.lower())
    a1.legend(loc="upper right", fontsize=8, ncol=4)

    kinds = ["MARK", "BURST", "HOP", "RESET"]
    rng = np.random.default_rng(0)
    for i, k in enumerate(kinds):
        d = np.array([tr["delta"] for tr in res["trials"] if tr["kind"] == k and tr["ok"]])
        if d.size:
            a2.plot(i + rng.uniform(-0.15, 0.15, d.size), d, "o", color=colors[k], ms=5)
    if not math.isnan(res["thr"]):
        a2.axhspan(-res["thr"], res["thr"], color="C2", alpha=0.12, lw=0)
        a2.text(-0.45, res["thr"] + 4, f"±{res['thr']:.1f}° threshold", fontsize=8, color="C2")
    a2.set_xticks(range(len(kinds)))
    a2.set_xticklabels(["mark\n(control)", "burst\n(test)", "hop\n(must jump)", "reset\n(must jump)"])
    a2.set_xlim(-0.5, len(kinds) - 0.5)
    a2.set_ylim(-180, 180)
    a2.set_yticks(range(-180, 181, 60))
    a2.set_ylabel("phase change (deg)")
    a2.grid(axis="y", alpha=0.3)
    fig.tight_layout()
    if path:
        fig.savefig(path, dpi=110)
        print(f"Plot saved to {path}")
    if show:
        plt.show()


# --------------------------------------------------------------------------
# live run

class Port(threading.Thread):
    """Reads lines from one transceiver into the queue. Reconnects after the
    port disappears (a restart), and turns the raw stream back on."""

    def __init__(self, dev, label, out_q):
        super().__init__(daemon=True)
        self.dev, self.label, self.out_q = dev, label, out_q
        self.ser = None
        self.wlock = threading.Lock()
        self.stop = False
        self.connected = threading.Event()

    def send(self, cmd):
        with self.wlock:
            if self.ser is None:
                return False
            try:
                self.ser.write((cmd + "\r\n").encode("ascii"))
            except Exception:
                return False
        self.out_q.put((time.time(), "PC", f"PC,SEND,{self.label},{cmd}"))
        return True

    def run(self):
        import serial
        warned = False
        while not self.stop:
            try:
                s = serial.Serial(self.dev, 115200, timeout=0.2)
            except (serial.SerialException, OSError) as e:
                if not warned:
                    print(f"[{self.label}] waiting for {self.dev} ({e})")
                    warned = True
                time.sleep(0.5)
                continue
            warned = False
            with self.wlock:
                self.ser = s
            time.sleep(0.3)
            self.send("")
            self.send("raw on")
            self.connected.set()
            buf = b""
            try:
                while not self.stop:
                    chunk = s.read(4096)
                    if not chunk:
                        continue
                    buf += chunk
                    while b"\n" in buf:
                        raw, buf = buf.split(b"\n", 1)
                        line = raw.decode("ascii", "replace").strip()
                        if line:
                            self.out_q.put((time.time(), self.label, line))
            except (serial.SerialException, OSError):
                print(f"[{self.label}] port lost, reconnecting...")
            finally:
                self.connected.clear()
                with self.wlock:
                    self.ser = None
                try:
                    s.close()
                except Exception:
                    pass


def run_live(args):
    q = queue.Queue()
    data = Data()
    ports = {"DUT": Port(args.dut, "DUT", q), "REF": Port(args.ref, "REF", q)}
    log_path = args.log or time.strftime("relock_%Y%m%d_%H%M%S.csv")
    logf = open(log_path, "w", encoding="ascii", errors="replace")
    logf.write("host_time,port_label,line\n")
    stop = threading.Event()

    def pump():
        while not stop.is_set():
            try:
                t, lab, line = q.get(timeout=0.1)
            except queue.Empty:
                continue
            logf.write(f"{t:.4f},{lab},{line}\n")
            data.add_line(t, lab, line)
            if lab != "PC" and not line.startswith(("CSI,", "EVT,", "#")) and args.verbose:
                print(f"[{lab}] {line}")

    pumper = threading.Thread(target=pump, daemon=True)
    pumper.start()
    for p in ports.values():
        p.start()

    def rate_of(lab, secs=2.0):
        with data.lock:
            seqs = data.h[lab]
            if not seqs:
                return 0.0
            hi = max(seqs)
            return sum(1 for s in seqs if s > hi - secs * args.rate) / secs

    def heard():
        t0 = time.time()
        ports["REF"].send("heard")
        return data.wait_event("REF", "HEARD", t0, timeout=3.0)

    def say(msg):
        print(msg)
        q.put((time.time(), "PC", f"PC,NOTE,{msg}"))

    try:
        print(f"Logging to {log_path}")
        print("Waiting for CSI from both transceivers...")
        t_end = time.time() + 60
        while time.time() < t_end:
            time.sleep(1.0)
            rd, rr = rate_of("DUT"), rate_of("REF")
            print(f"  DUT {rd:5.1f} CSI/s   REF {rr:5.1f} CSI/s")
            if rd > 0.8 * args.rate and rr > 0.8 * args.rate:
                break
        else:
            print("\nBoth transceivers must receive the test AP steadily (>80% of packets).\n"
                  "Check: the AP is on and on channel 6, both antennas are fitted, both ports run "
                  "this folder's firmware (it prints 'PLL relock test' at boot).")
            return 1

        print(f"Settling {args.settle:g} s...")
        time.sleep(args.settle)

        schedule = ["burst"] * args.trials + ["mark"] * args.trials
        random.Random(args.seed).shuffle(schedule)
        schedule += ["hop"] * args.hops + ["reset"] * args.resets
        cadence = args.window + 2 * args.guard + 0.8

        heard()
        for i, kind in enumerate(schedule, 1):
            t0 = time.time()
            if kind == "reset":
                ev0 = heard()
                ports["DUT"].send("restart")
                time.sleep(1.0)
                say("DUT restarting; waiting for it to come back...")
                back = time.time() + 30
                while time.time() < back and data.last_csi_t["DUT"] < t0 + 1.0:
                    time.sleep(0.2)
                time.sleep(0.2)
                ev1 = heard()
                if not (ev0 and ev1) or data.last_csi_t["DUT"] < t0 + 1.0:
                    say(f"trial {i}: reset - DUT did not come back, skipped")
                    continue
                # A restart has no event line from the DUT, so the PC writes one,
                # using the REF's last packet numbers before and after.
                q.put((time.time(), "PC",
                       f"EVT,DUT,RESET,{i},{ev0['seq0']},{ev1['seq0']},1,0,0"))
                ev = data.wait_event("PC", "RESET", t0, ev_id=i, timeout=3.0)
            else:
                ports["DUT"].send(f"{kind} {i} {args.frames} {args.gap}" if kind != "hop" else f"hop {i}")
                ev = data.wait_event("DUT", kind.upper(), t0, ev_id=i, timeout=5.0)
                if kind == "burst":
                    heard()
            if not ev:
                say(f"trial {i}/{len(schedule)}: {kind} - no reply from the DUT, skipped")
                continue
            time.sleep(args.window + args.guard + 0.3)
            span = int((args.window + args.guard) * args.rate) + 2
            r = trial_delta(data.theta(ev["seq0"] - span, ev["seq1"] + span), ev,
                            args.rate, args.window, args.guard)
            extra = f" (sent {ev['sent']}, failed {ev['failed']})" if kind == "burst" else ""
            if r:
                say(f"trial {i:>3}/{len(schedule)}: {kind:<5} phase change {r['delta']:+7.1f} deg"
                    f"  (spread {r['sd']:.1f}){extra}")
            else:
                say(f"trial {i:>3}/{len(schedule)}: {kind:<5} not enough packets around it{extra}")
            left = cadence - (time.time() - t0)
            if left > 0:
                time.sleep(left)
        heard()
        time.sleep(0.5)
    except KeyboardInterrupt:
        print("\nStopped early; analysing what was collected.")
    finally:
        for p in ports.values():
            p.send("raw off")
        time.sleep(0.3)
        for p in ports.values():
            p.stop = True
        stop.set()
        pumper.join(timeout=2)
        logf.close()

    res = analyse(data, args.rate, args.window, args.guard, args.min_thr)
    print_report(res, args.rate)
    print(f"Log: {log_path}")
    plot(res, args.rate, args.plot or log_path.rsplit(".", 1)[0] + ".png", show=not args.no_show)
    return 0


def run_replay(args):
    data = Data()
    with open(args.replay, encoding="ascii", errors="replace") as f:
        for row in f:
            parts = row.rstrip("\n").split(",", 2)
            if len(parts) != 3:
                continue
            try:
                t = float(parts[0])
            except ValueError:
                continue
            data.add_line(t, parts[1], parts[2])
    res = analyse(data, args.rate, args.window, args.guard, args.min_thr)
    print_report(res, args.rate)
    plot(res, args.rate, args.plot or args.replay.rsplit(".", 1)[0] + ".png", show=not args.no_show)
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dut", help="serial port of the transceiver under test (it transmits)")
    ap.add_argument("--ref", help="serial port of the reference transceiver (only listens)")
    ap.add_argument("--replay", help="analyse a log saved by an earlier run instead")
    ap.add_argument("--log", help="log file name (default relock_<date>_<time>.csv)")
    ap.add_argument("--plot", help="save the result plot here (default: next to the log)")
    ap.add_argument("--no-show", action="store_true", help="don't open the plot window")
    ap.add_argument("--trials", type=int, default=20, help="burst trials, and as many mark trials (default 20)")
    ap.add_argument("--hops", type=int, default=3, help="channel-hop controls at the end (default 3)")
    ap.add_argument("--resets", type=int, default=0, help="DUT restart controls at the end (default 0)")
    ap.add_argument("--frames", type=int, default=10, help="frames per burst (default 10)")
    ap.add_argument("--gap", type=int, default=5, help="ms between burst frames (default 5)")
    ap.add_argument("--window", type=float, default=1.0, help="seconds averaged before/after (default 1)")
    ap.add_argument("--guard", type=float, default=0.2, help="seconds skipped next to each action (default 0.2)")
    ap.add_argument("--settle", type=float, default=5.0, help="seconds to wait before the first trial")
    ap.add_argument("--rate", type=float, default=100.0, help="AP packets per second (default 100)")
    ap.add_argument("--min-thr", type=float, default=3.0, help="smallest threshold, degrees (default 3)")
    ap.add_argument("--seed", type=int, default=1, help="random order of trials")
    ap.add_argument("--verbose", action="store_true", help="also print the transceivers' status lines")
    args = ap.parse_args()

    if args.replay:
        return run_replay(args)
    if not (args.dut and args.ref):
        ap.error("give --dut PORT and --ref PORT, or --replay FILE")
    return run_live(args)


if __name__ == "__main__":
    sys.exit(main())
