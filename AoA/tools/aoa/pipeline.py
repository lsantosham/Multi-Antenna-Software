"""
The AoA pipeline: decoded stream objects in, angle estimates out.

Written with AI assistance (Claude). Review before relying on it.

    Record (AP packet) --match by packet number--> all receivers' CSI
        -> clean (timing slopes, normalise) -> subtract calibration
        -> window of N packets -> covariance -> Bartlett + MUSIC -> smooth
    Record (calibration frame) --group by session--> pass measurements
    Event SEQ_DONE -> solve the calibration with the stored constants
    Event SEQ_START (transceiver reset) / Link resync -> calibration invalid
"""
import collections
import math
from dataclasses import dataclass

import numpy as np

from . import dsp, stream
from .calibration import Calibration, measure_pass, solve
from .geometry import NAMES

SOLVE_DELAY_S = 0.4         # after SEQ_DONE, wait for the last calibration records


@dataclass
class Estimate:
    host_t: float
    seq_first: int
    seq_last: int
    n_packets: int
    angle: float                # smoothed angle (deg), NaN until enough good windows
    raw: float                  # this window's angle from the chosen method
    music: float
    bartlett: float
    coherence: float            # 1 = clean single plane wave, 1/M = no structure
    calibrated: bool
    cal_source: str
    grid: np.ndarray = None
    p_music: np.ndarray = None
    p_bartlett: np.ndarray = None


@dataclass
class Message:
    host_t: float
    text: str


class Pipeline:
    def __init__(self, geom, constants=None, use_direct=False, window=20, method="music",
                 min_coherence=0.5, smooth=5, keep_spectrum=False, record_reference=False):
        self.g = geom
        self.constants = constants
        self.window = window
        self.method = method
        self.min_coherence = min_coherence
        self.keep_spectrum = keep_spectrum
        self.need = set(geom.x_index)
        self.grid = geom.grid(0.5)
        self.A = geom.steering(self.grid)
        self.wrap = (geom.scan_deg[1] - geom.scan_deg[0]) >= 360 - 1e-9
        self.ap = collections.OrderedDict()     # seq -> {x: H}
        self.latest_seq = None
        self.snaps, self.snap_seqs = [], []
        self.recent = collections.deque(maxlen=smooth)
        self.sessions = {}                      # session -> {"tx": name, "frames": {idx: {x: H}}}
        self.seq_sessions = {}                  # calibration sequence -> [sessions]
        self.cur_seq = None
        self.pending = None                     # (seq_no, solve at host_t)
        self.resyncs = {}
        self.last_passes = []
        self.record_reference = record_reference
        self.ref_packets = []                   # cleaned, uncorrected packets (reference command)
        self.stats = collections.Counter()
        self.cal = None
        if use_direct:
            if not constants or not constants.direct_w:
                raise ValueError("--direct needs a constants file made by `aoa.py reference`")
            self.cal = Calibration(dict(constants.direct_w), "direct (valid until a transceiver restarts)")

    # ------------------------------------------------------------------ input

    def feed(self, obj):
        """Process one decoded object; returns a list of Estimate / Message."""
        out = []
        t = getattr(obj, "host_t", 0.0)
        if isinstance(obj, stream.Record):
            if obj.is_cal:
                self._cal_record(obj)
            else:
                self._ap_record(obj, out)
        elif isinstance(obj, stream.Event):
            self._event(obj, out)
        elif isinstance(obj, stream.Link):
            prev = self.resyncs.get(obj.x)
            self.resyncs[obj.x] = obj.resyncs
            if prev is not None and obj.resyncs > prev and self.cal is not None:
                self._invalidate(out, t, f"T{obj.x + 1} restarted: its PLL has re-locked")
        if self.pending and t >= self.pending[1]:
            seq_no = self.pending[0]
            self.pending = None
            self._solve(seq_no, t, out)
        return out

    def _ap_record(self, r, out):
        if r.x not in self.need:
            return
        self.stats["ap_records"] += 1
        if self.latest_seq is not None and r.seq < self.latest_seq - 1000:
            self.ap.clear()                 # the AP restarted: its packet numbers began again
            self.latest_seq = None
        slot = self.ap.setdefault(r.seq, {})
        slot[r.x] = dsp.ht_to_h(r.ht)
        if self.latest_seq is None or r.seq > self.latest_seq:
            self.latest_seq = r.seq
        if len(slot) == len(self.need):
            del self.ap[r.seq]
            self._packet(r.seq, slot, r.host_t, out)
        while self.ap:                      # drop packets some receiver missed
            seq0 = next(iter(self.ap))
            if seq0 >= self.latest_seq - 100:
                break
            del self.ap[seq0]
            self.stats["incomplete"] += 1

    def _packet(self, seq, slot, t, out):
        self.stats["packets"] += 1
        H = np.stack([slot[x] for x in self.g.x_index])
        H = dsp.clean(H, self.g.ref_index)
        if self.record_reference:
            self.ref_packets.append(H)
        w = self.cal.vector(self.g) if self.cal else None
        if w is not None:
            H = dsp.apply_correction(H, w)
        self.snaps.append(H)
        self.snap_seqs.append(seq)
        if len(self.snaps) >= self.window:
            out.append(self._estimate(t, w is not None))
            self.snaps, self.snap_seqs = [], []

    def _cal_record(self, r):
        self.stats["cal_records"] += 1
        s = self.sessions.setdefault(r.session, {"tx": None, "frames": {}})
        s["frames"].setdefault(r.frame_idx, {})[r.x] = dsp.ht_to_h(r.ht)

    def _event(self, e, out):
        t = e.host_t
        if e.kind == stream.EV_SEQ_START:
            self.cur_seq = e.seq_no
            self.seq_sessions[e.seq_no] = []
            why = stream.WHY_NAMES.get(e.result, "?")
            out.append(Message(t, f"calibration #{e.seq_no} starting ({why})"))
            if e.result == 2 and self.cal is not None:           # a transceiver restarted
                self._invalidate(out, t, "a transceiver restarted")
        elif e.kind == stream.EV_PASS_START:
            # Start the session afresh: numbers restart when the master reboots and wrap
            # at 255, and the master sends this event before the burst, so no frame of
            # this pass can have arrived yet.
            self.sessions[e.session] = {"tx": NAMES[e.x], "frames": {}}
            self.seq_sessions.setdefault(e.seq_no, []).append(e.session)
        elif e.kind in (stream.EV_PASS_TIMEOUT, stream.EV_PASS_SKIPPED):
            out.append(Message(t, f"calibration #{e.seq_no} abandoned: T{e.x + 1} "
                                  f"{'did not report back' if e.kind == stream.EV_PASS_TIMEOUT else 'not linked'}"))
        elif e.kind == stream.EV_PASS_DONE and e.result != 0:
            out.append(Message(t, f"calibration #{e.seq_no}: T{e.x + 1} reported "
                                  f"{'some frames refused' if e.result == 1 else 'no frames sent'}"))
        elif e.kind == stream.EV_SEQ_DONE:
            self.pending = (e.seq_no, t + SOLVE_DELAY_S)

    # ------------------------------------------------------------ calibration

    def _invalidate(self, out, t, why):
        self.cal = None
        self.recent.clear()
        out.append(Message(t, f"calibration no longer valid: {why}. Waiting for the next one."))

    def _solve(self, seq_no, t, out):
        passes = []
        for s in self.seq_sessions.get(seq_no, []):
            info = self.sessions.pop(s, None)
            if not info or not info["tx"]:
                continue
            frames = [info["frames"][k] for k in sorted(info["frames"])]
            try:
                passes.append(measure_pass(frames, self.g, info["tx"], s))
            except ValueError as e:
                out.append(Message(t, f"calibration #{seq_no}: {e}"))
        self.last_passes = passes
        heard = ", ".join(f"{p.tx} sent -> " + (", ".join(f"{n} {p.frames[n]} frames ({p.spread_deg[n]:.1f} deg spread)"
                                                          for n in sorted(p.d)) or "nobody heard it")
                          for p in passes)
        if not self.constants:
            out.append(Message(t, f"calibration #{seq_no} measured ({heard}), but there is no constants file: "
                                  "run `aoa.py reference` once with a transmitter at a known angle"))
            return
        cal, problems = solve(passes, self.constants, self.g)
        if problems or cal is None or cal.vector(self.g) is None:
            out.append(Message(t, f"calibration #{seq_no} incomplete: {'; '.join(problems) or 'missing receivers'} ({heard})"))
            return
        cal.seq_no, cal.host_t = seq_no, t
        self.cal = cal
        self.recent.clear()
        chk = "".join(f", {n} passes agree within {v:.1f} deg" for n, v in cal.consistency_deg.items())
        out.append(Message(t, f"calibration #{seq_no} applied ({heard}{chk})"))

    # --------------------------------------------------------------- estimate

    def _estimate(self, t, calibrated):
        R = dsp.covariance(self.snaps)
        pb = dsp.bartlett(R, self.A)
        a_b, _ = dsp.peak(self.grid, pb, self.wrap)
        pm = None
        a_m = float("nan")
        if self.g.M >= 2:
            pm = dsp.music(R, self.A, 1)
            a_m, _ = dsp.peak(self.grid, pm, self.wrap)
        coh = dsp.coherence(R)
        raw = a_m if self.method == "music" and pm is not None else a_b
        if coh >= self.min_coherence and calibrated:
            self.recent.append(raw)
        angle = float("nan")
        if self.recent:
            z = np.mean(np.exp(1j * np.radians(list(self.recent))))
            angle = math.degrees(np.angle(z))
        e = Estimate(t, self.snap_seqs[0], self.snap_seqs[-1], len(self.snaps), angle, raw, a_m, a_b,
                     coh, calibrated, self.cal.source if self.cal else "none")
        if self.keep_spectrum:
            e.grid, e.p_music, e.p_bartlett = self.grid, pm, pb
        return e
