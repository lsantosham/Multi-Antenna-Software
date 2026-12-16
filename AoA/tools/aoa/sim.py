"""
A simulated Multi_Ant board, for testing the AoA software without the
hardware. It writes exactly what the AoA master sends over USB (stream
format 3) into a .bin log, so `aoa.py replay` and `aoa.py reference
--replay` treat it like a real recording.

Written with AI assistance (Claude). Review before relying on it.

What it models (from the physics, not from the solver's assumptions):
  - each receiver's PLL phase: random, new at every boot of that transceiver
  - each receiver's fixed RF path (connector, filter, cable, antenna): random
    phase, fixed for the "hardware" (hw_seed)
  - test AP packets: a plane wave from the target's angle, plus an optional
    reflection from another angle with extra delay; random phase per packet
  - calibration frames between neighbouring antennas: near-field path over
    the real distance plus a weak fixed reflection (the mount, the board)
  - a different packet-start timing per receiver per packet (phase slope)
  - noise, the chip's power-of-two int8 scaling, lost packets
Not modelled: antenna patterns that differ by angle, AGC phase effects,
temperature drift.
"""
import math

import numpy as np

from . import stream
from .dsp import HT_USED
from .geometry import NAMES, channel_freq_hz, default_geometry, C

SUBCARRIER_HZ = 312_500.0
SAMPLE_S = 50e-9
_SLOTS = np.where(HT_USED >= 0, HT_USED, HT_USED + 64)


class Hardware:
    """Things that stay the same across boots: RF paths and the coupling
    between antennas (as long as the antennas don't move)."""

    def __init__(self, geom, seed=1):
        rng = np.random.default_rng(seed)
        self.g = geom
        self.beta = rng.uniform(-np.pi, np.pi, 4)              # RF path phase per transceiver
        self.fk = channel_freq_hz(geom.channel) + HT_USED * SUBCARRIER_HZ
        pos = {n: p for n, p in zip(geom.names, geom.pos_m)}
        self.coupling = {}
        for t in ("T1", "T2"):
            for m in geom.names:
                if m == t or t not in pos:
                    continue
                r = np.linalg.norm(pos[m] - pos[t])
                direct = np.exp(-2j * np.pi * self.fk * r / C) / max(r, 0.01)
                refl = (0.3 / max(r, 0.01)) * np.exp(1j * rng.uniform(-np.pi, np.pi)) * \
                    np.exp(-2j * np.pi * self.fk * (r + rng.uniform(0.2, 0.6)) / C)
                self.coupling[(t, m)] = direct + refl


class SimBoard:
    def __init__(self, geom=None, hw_seed=1, boot_seed=100, snr_db=25.0, loss=0.01, channel=None):
        self.g = geom or default_geometry()
        self.hw = Hardware(self.g, hw_seed)
        self.rng = np.random.default_rng(boot_seed)
        self.snr = 10 ** (snr_db / 10)
        self.loss = loss
        self.ch = channel or self.g.channel
        self.phi = self.rng.uniform(-np.pi, np.pi, 4)          # PLL phase per transceiver (this boot)
        self.resyncs = [1, 1, 1, 1]
        self.down_until = [0.0] * 4
        self.out = []                                          # (host_t, bytes)
        self.session = 0
        self.seq_no = 0
        self.ts_us = 0

    # -------------------------------------------------------------- building

    def _rx(self, x, base, phase):
        """Receiver x's CSI bytes for channel `base` (K,) arriving with carrier phase `phase`."""
        h = base * np.exp(1j * (phase - self.phi[x] - self.hw.beta[x]))
        sto = (self.rng.integers(-1, 2) + self.rng.uniform(-0.3, 0.3)) * SAMPLE_S
        h = h * np.exp(-2j * np.pi * HT_USED * SUBCARRIER_HZ * sto)
        p = np.mean(np.abs(h) ** 2)
        n = np.sqrt(p / self.snr / 2) * (self.rng.normal(size=h.size) + 1j * self.rng.normal(size=h.size))
        h = h + n
        peak = np.max(np.abs(np.r_[h.real, h.imag]))
        sc = 2.0 ** math.floor(math.log2(100.0 / peak))        # chip-style power-of-two scaling
        buf = np.zeros(128, dtype=np.int64)
        buf[2 * _SLOTS] = np.round(h.imag * sc)
        buf[2 * _SLOTS + 1] = np.round(h.real * sc)
        return np.clip(buf, -128, 127).astype(np.int8).tobytes()

    def _record(self, t, x, seq, ht, cal):
        flags = stream.REC_SEQ_PAYLOAD | (stream.REC_CAL if cal else 0)
        self.ts_us = (self.ts_us + 997) & 0xFFFFFFFF
        hdr = stream.REC_HDR.pack(seq, self.ts_us, -45, -92, 1, 0, 0, 0, self.ch, flags, 256)
        self.out.append((t, stream.encode_frame("R", x, bytes([stream.LAYOUT_HT]) + hdr + ht)))

    def _event(self, t, x, kind, pass_no=0, session=0, result=0, frames=20):
        p = stream.EVENT.pack(kind, pass_no, session, result, frames, self.seq_no, int(t * 1000))
        self.out.append((t, stream.encode_frame("E", x, p)))

    def _links(self, t):
        for x in range(4):
            c = [0] * 13
            c[6] = self.resyncs[x]
            self.out.append((t, stream.encode_frame("L", x, stream.LINK.pack(1, *c))))

    # ------------------------------------------------------------- scenarios

    def ap_packet(self, t, seq, angle_deg, reflection=None, busy=()):
        """One test-AP packet heard by every receiver with an antenna."""
        paths = [(1.0, angle_deg, 0.0)]
        if reflection:
            paths.append(reflection)            # (amplitude, angle_deg, extra delay in s)
        psi = self.rng.uniform(-np.pi, np.pi)
        ref = self.g.pos_m[self.g.ref_index]
        for name, pos in zip(self.g.names, self.g.pos_m):
            x = NAMES.index(name)
            if t < self.down_until[x] or x in busy or self.rng.random() < self.loss:
                continue
            base = np.zeros(HT_USED.size, complex)
            for amp, ang, delay in paths:
                th = math.radians(ang)
                u = np.array([math.sin(th), math.cos(th)])
                lead = (pos - ref) @ u / C                      # arrives this much earlier
                base += amp * np.exp(-2j * np.pi * self.hw.fk * (delay - lead))
            self._record(t + self.rng.uniform(0.002, 0.02), x, seq, self._rx(x, base, psi), cal=False)

    def calibrate(self, t, why=0, frames=20, gap=0.005):
        """The master's two-pass sequence starting at t. Returns when it ends."""
        self.seq_no += 1
        self._event(t, 0, stream.EV_SEQ_START, result=why, frames=frames)
        for pass_no, tx in enumerate(("T1", "T2")):
            xt = NAMES.index(tx)
            self.session = self.session % 255 + 1
            t += 0.01
            self._event(t, xt, stream.EV_PASS_START, pass_no, self.session, frames=frames)
            for i in range(frames):
                tf = t + i * gap
                psi = self.rng.uniform(-np.pi, np.pi)
                for name in self.g.names:
                    if name == tx:
                        continue
                    x = NAMES.index(name)
                    if ((tx, name) not in self.hw.coupling      # transmitter has no antenna: nobody hears it
                            or tf < self.down_until[x] or self.rng.random() < self.loss):
                        continue
                    ht = self._rx(x, self.hw.coupling[(tx, name)], psi)
                    # records reach the PC a little later, sometimes after PASS_DONE
                    self._record(tf + self.rng.uniform(0.005, 0.08), x, (self.session << 16) | i, ht, cal=True)
            t += frames * gap + 0.03
            self._event(t, xt, stream.EV_PASS_DONE, pass_no, self.session, 0, frames)
        self._event(t + 0.005, 0, stream.EV_SEQ_DONE, frames=frames)
        return t + 0.005

    def reboot(self, t, x, down_s=1.0):
        """Transceiver x restarts: new PLL phase, missing for down_s."""
        self.phi[x] = self.rng.uniform(-np.pi, np.pi)
        self.resyncs[x] += 1
        self.down_until[x] = t + down_s

    def run(self, duration, angle_fn, rate=100, cal_at=(3.0,), reboots=(), reflection=None,
            period=None, t0=0.0):
        """Simulate `duration` seconds. angle_fn(t) -> target angle (deg).
        cal_at: times of calibration sequences (why = boot for the first).
        reboots: [(t, x)]: transceiver x restarts at t, recalibration 2 s later.
        period: also recalibrate every `period` seconds."""
        cals = sorted((ct, 1 if i == 0 else 0) for i, ct in enumerate(cal_at))
        for rt, x in reboots:
            cals.append((rt + 2.0 + 1.0, 2))
        if period:
            k = 1
            while cal_at and cal_at[0] + k * period < duration:
                cals.append((cal_at[0] + k * period, 3))
                k += 1
        cals.sort()
        reboots = sorted(reboots)
        busy_until, busy_x = -1.0, ()
        seq = 1000
        next_link = t0
        ci = ri = 0
        n = int(duration * rate)
        for i in range(n):
            t = t0 + i / rate
            while ri < len(reboots) and reboots[ri][0] <= t:
                self.reboot(*reboots[ri])
                ri += 1
            while ci < len(cals) and cals[ci][0] <= t:
                start = t
                end = self.calibrate(start, why=cals[ci][1])
                busy_until, busy_x = end, (0, 1)        # T1/T2 miss AP packets while they send
                ci += 1
            if t >= next_link:
                self._links(t)
                next_link += 1.0
            seq += 1
            self.ap_packet(t, seq, angle_fn(t), reflection, busy_x if t < busy_until else ())
        return self

    def write(self, path, chunk_s=0.01):
        """Write everything as a .bin log, in arrival order, in 10 ms chunks."""
        self.out.sort(key=lambda e: e[0])
        log = stream.BinLog(path)
        buf, t_chunk = b"", None
        for t, b in self.out:
            if t_chunk is None:
                t_chunk = t
            if t - t_chunk > chunk_s and buf:
                log.write(t_chunk, buf)
                buf, t_chunk = b"", t
            buf += b
        if buf:
            log.write(t_chunk, buf)
        log.close()
        return path
