"""
Two-pass self-calibration: turn calibration bursts into one phase correction
per receiver.

Written with AI assistance (Claude). Review before relying on it.

The model (phases relative to the reference receiver, T3 by default):

  w_m   = what we need: receiver m's phase offset (its PLL, which changes at
          every boot, plus its fixed RF path). Subtracting w_m from every
          packet leaves only the geometry, i.e. the angle.
  d_t,m = what a pass measures: receiver m's phase relative to the
          reference while transceiver t transmits. The transmitter's own
          random phase is the same at every receiver, so it cancels.
          d_t,m = w_m + (fixed coupling difference between t->m and t->ref)

  So  K_t,m = w_m - d_t,m  is fixed as long as the antennas and cables stay
  put. It is measured once (`aoa.py reference`): an external transmitter at a
  known angle gives w_m directly, and a pass in the same boot gives d_t,m.
  After that, every boot:  w_m = d_t,m + K_t,m.

  Pass A (T1 sends) gives T2 and T4; pass B (T2 sends) gives T1 and T4.
  T4 is covered twice: the two answers should agree, which is a free check.
"""
import json
import math
import time
from dataclasses import dataclass, field

import numpy as np

from . import dsp
from .geometry import NAMES


def wrap(a):
    """Wrap radians to (-pi, pi]."""
    return (a + np.pi) % (2 * np.pi) - np.pi


def circ_mean(phases):
    """Circular mean (rad) and spread (deg) of a list of phases (rad)."""
    z = np.mean(np.exp(1j * np.asarray(phases)))
    r = float(np.clip(abs(z), 1e-12, 1.0))
    return float(np.angle(z)), math.degrees(math.sqrt(-2.0 * math.log(r)))


@dataclass
class PassResult:
    """One pass: transmitter `tx` (e.g. "T1"), phases of the other receivers."""
    tx: str
    session: int
    d: dict = field(default_factory=dict)        # receiver name -> d_t,m (rad)
    spread_deg: dict = field(default_factory=dict)
    frames: dict = field(default_factory=dict)   # receiver name -> frames used


def measure_pass(frames, geom, tx, session, min_frames=5):
    """frames: list of {transceiver index 0..3: H (K,)} for one calibration
    session (one dict per frame). Returns a PassResult with every receiver
    that heard enough frames together with the reference."""
    ref_x = NAMES.index(geom.reference)
    if tx == geom.reference:
        raise ValueError("the reference receiver must not transmit")
    res = PassResult(tx, session)
    per = {}
    for fr in frames:
        if ref_x not in fr:
            continue
        xs = [x for x in sorted(fr) if NAMES[x] != tx]
        H = np.stack([fr[x] for x in xs])
        ref = xs.index(ref_x)
        Hc = dsp.clean(H, ref)
        ph = dsp.rel_phase(Hc, ref)
        for x, p in zip(xs, ph):
            if x != ref_x:
                per.setdefault(NAMES[x], []).append(p)
    for name, phs in per.items():
        if len(phs) >= min_frames:
            res.d[name], res.spread_deg[name] = circ_mean(phs)
            res.frames[name] = len(phs)
    return res


def measure_reference(packets, geom, angle_deg):
    """w_m from AP packets with the transmitter at a known angle.
    packets: list of cleaned (M, K) arrays in geometry order.
    Returns ({name: w_m}, {name: spread_deg})."""
    ref = geom.ref_index
    ideal = geom.ideal_phase(angle_deg)
    phs = np.array([dsp.rel_phase(H, ref) for H in packets])      # (N, M)
    w, spread = {}, {}
    for i, name in enumerate(geom.names):
        if i == ref:
            w[name], spread[name] = 0.0, 0.0
            continue
        m, s = circ_mean(phs[:, i])
        w[name] = float(wrap(m - ideal[i]))
        spread[name] = s
    return w, spread


@dataclass
class Constants:
    """The one-time constants K_t,m, saved as JSON (aoa_constants.json)."""
    K: dict                                     # transmitter -> {receiver: K (rad)}
    reference: str = "T3"
    angle_deg: float = 0.0
    created: str = ""
    geometry: dict = field(default_factory=dict)
    direct_w: dict = field(default_factory=dict)    # w measured at that time (valid that boot only)
    notes: dict = field(default_factory=dict)

    @classmethod
    def build(cls, w_ref, passes, geom, angle_deg, spreads=None):
        K = {}
        for p in passes:
            for name, d in p.d.items():
                if name in w_ref:
                    K.setdefault(p.tx, {})[name] = float(wrap(w_ref[name] - d))
        notes = {"reference_spread_deg": spreads or {},
                 "pass_spread_deg": {p.tx: p.spread_deg for p in passes}}
        return cls(K, geom.reference, float(angle_deg), time.strftime("%Y-%m-%d %H:%M:%S"),
                   geom.to_dict(), {k: float(v) for k, v in w_ref.items()}, notes)

    def save(self, path):
        d = {
            "version": 1,
            "comment": "Two-pass AoA calibration constants K[transmitter][receiver] = w - d, radians. "
                       "Valid while the antennas and cables stay where they were.",
            "created": self.created,
            "reference": self.reference,
            "angle_deg": self.angle_deg,
            "K": self.K,
            "direct_w": self.direct_w,
            "geometry": self.geometry,
            "notes": self.notes,
        }
        with open(path, "w") as f:
            json.dump(d, f, indent=2)

    @classmethod
    def load(cls, path):
        with open(path) as f:
            d = json.load(f)
        return cls(d["K"], d.get("reference", "T3"), d.get("angle_deg", 0.0), d.get("created", ""),
                   d.get("geometry", {}), d.get("direct_w", {}), d.get("notes", {}))


@dataclass
class Calibration:
    """The corrections in use: w per receiver name (rad), reference = 0."""
    w: dict
    source: str                         # "two-pass", "direct", ...
    consistency_deg: dict = field(default_factory=dict)   # receivers measured twice: disagreement
    seq_no: int = 0
    host_t: float = 0.0

    def vector(self, geom):
        """(M,) corrections in geometry order; None if any element is missing."""
        if any(n not in self.w for n in geom.names):
            return None
        return np.array([self.w[n] for n in geom.names])


def solve(passes, constants, geom):
    """Corrections from this boot's passes and the stored constants.
    Returns (Calibration or None, list of problems)."""
    if constants.reference != geom.reference:
        return None, [f"constants were measured with reference {constants.reference}, "
                      f"geometry says {geom.reference}"]
    est = {}
    for p in passes:
        for name, d in p.d.items():
            k = constants.K.get(p.tx, {}).get(name)
            if k is not None:
                est.setdefault(name, []).append(wrap(d + k))
    w = {geom.reference: 0.0}
    consistency = {}
    for name, vals in est.items():
        w[name], _ = circ_mean(vals)
        if len(vals) > 1:
            consistency[name] = math.degrees(abs(wrap(vals[0] - vals[1])))
    missing = [n for n in geom.names if n not in w]
    problems = [f"no calibration for {', '.join(missing)}"] if missing else []
    return Calibration(w, "two-pass", consistency), problems
