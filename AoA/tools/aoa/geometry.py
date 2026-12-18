"""
Array geometry: where each transceiver's antenna sits, and the steering
vectors used by the angle estimators.

Written with AI assistance (Claude). Review before relying on it.

Coordinates (array.json, in cm): x to the right, y forward (broadside).
Angles are measured from broadside (straight ahead = 0 deg), positive
towards +x. With the default 1x4 line (T1 at x=0 ... T4 at x=18.45 cm), a
source on T4's side reads positive.

`mirror`: whether the ESP32-S3's CSI phase follows H (mirror = false) or its
conjugate (mirror = true) is not documented. If it's the conjugate, every
angle comes out with the wrong sign. Calibration at 0 deg can't reveal it,
so the first turntable test must: put the transmitter on T4's side and
check the reading is positive. If it isn't, set "mirror": true.
"""
import json
from dataclasses import dataclass, field

import numpy as np

C = 299_792_458.0
NAMES = ("T1", "T2", "T3", "T4")

DEFAULT_ARRAY = {
    "comment": "Positions in cm: x to the right, y forward. Angle 0 = straight ahead, positive towards +x.",
    "elements": {"T1": [0.0, 0.0], "T2": [6.15, 0.0], "T3": [12.3, 0.0], "T4": [18.45, 0.0]},
    "reference": "T3",
    "channel": 6,
    "mirror": False,
}


def channel_freq_hz(ch):
    """2.4 GHz Wi-Fi channel centre frequency (channels 1-13)."""
    return (2407 + 5 * ch) * 1e6


@dataclass
class Geometry:
    names: list                     # transceivers with antennas, e.g. ["T1", "T2", "T3", "T4"]
    pos_m: np.ndarray               # (M, 2) positions in metres, same order as names
    reference: str = "T3"           # never transmits during calibration
    channel: int = 6
    mirror: bool = False
    scan_deg: tuple = field(default=None)

    def __post_init__(self):
        self.pos_m = np.asarray(self.pos_m, dtype=float).reshape(-1, 2)
        if len(self.names) != len(self.pos_m):
            raise ValueError("one position per element")
        if self.reference not in self.names:
            raise ValueError(f"reference {self.reference} has no position")
        if self.scan_deg is None:
            # A line along x can't tell front from back: scan the front half only.
            linear = np.ptp(self.pos_m[:, 1]) < 1e-6
            self.scan_deg = (-90.0, 90.0) if linear else (-180.0, 180.0)

    @property
    def M(self):
        return len(self.names)

    @property
    def x_index(self):
        """Transceiver index (0..3) of each element."""
        return [NAMES.index(n) for n in self.names]

    @property
    def ref_index(self):
        """Position of the reference transceiver within the elements."""
        return self.names.index(self.reference)

    @property
    def wavelength_m(self):
        return C / channel_freq_hz(self.channel)

    def grid(self, step_deg=0.5):
        lo, hi = self.scan_deg
        if hi - lo >= 360 - 1e-9:
            return np.arange(lo, hi, step_deg)
        return np.arange(lo, hi + step_deg / 2, step_deg)

    def steering(self, theta_deg):
        """(M, N) steering vectors for angles theta_deg (N,): the phase each
        element sees for a plane wave from that direction, relative to the
        reference element."""
        th = np.radians(np.atleast_1d(theta_deg))
        u = np.stack([np.sin(th), np.cos(th)])                  # (2, N)
        rel = self.pos_m - self.pos_m[self.ref_index]
        ph = 2 * np.pi / self.wavelength_m * (rel @ u)          # (M, N)
        if self.mirror:
            ph = -ph
        return np.exp(1j * ph)

    def ideal_phase(self, theta_deg):
        """(M,) ideal phase of each element relative to the reference, radians."""
        return np.angle(self.steering([theta_deg])[:, 0])

    def max_spacing_ok(self):
        """False if the layout will show false peaks (grating lobes) as strong
        as the real one at some angles.

        Line along x: neighbours at most half a wavelength apart.
        2-D layout (scanned over 360 deg): gaps along both x and y must stay
        below about 0.45 wavelength. A square at exactly half a wavelength
        can't tell front from back near its axes; ~0.4 wavelength (5 cm on
        channel 6) is safe."""
        lim_line, lim_2d = self.wavelength_m / 2 * 1.02, self.wavelength_m * 0.45

        def gaps(v):
            u = np.unique(np.round(v, 4))
            return np.diff(u) if len(u) > 1 else np.zeros(0)
        gx, gy = gaps(self.pos_m[:, 0]), gaps(self.pos_m[:, 1])
        if np.ptp(self.pos_m[:, 1]) < 1e-6:
            return bool(np.all(gx <= lim_line))
        return bool(np.all(gx <= lim_2d) and np.all(gy <= lim_2d))

    def to_dict(self):
        return {
            "elements": {n: [round(float(p[0] * 100), 3), round(float(p[1] * 100), 3)]
                         for n, p in zip(self.names, self.pos_m)},
            "reference": self.reference,
            "channel": self.channel,
            "mirror": self.mirror,
        }

    @classmethod
    def from_dict(cls, d):
        el = d.get("elements", DEFAULT_ARRAY["elements"])
        names = [n for n in NAMES if n in el]
        unknown = set(el) - set(NAMES)
        if unknown:
            raise ValueError(f"unknown element names {sorted(unknown)} (use T1..T4)")
        pos = np.array([el[n] for n in names], dtype=float) / 100.0
        scan = d.get("scan_deg")
        return cls(names, pos, d.get("reference", "T3"), int(d.get("channel", 6)),
                   bool(d.get("mirror", False)), tuple(scan) if scan else None)

    @classmethod
    def load(cls, path=None):
        if path is None:
            return cls.from_dict(DEFAULT_ARRAY)
        with open(path) as f:
            return cls.from_dict(json.load(f))


def default_geometry():
    return Geometry.from_dict(DEFAULT_ARRAY)
