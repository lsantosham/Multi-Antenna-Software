"""
Tests for the AoA pipeline. Run from AoA/tools:   python -m pytest tests -q

Written with AI assistance (Claude).
"""
import math
import os
import shutil
import subprocess
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from aoa import calibration, dsp, pipeline, sim, stream          # noqa: E402
from aoa.geometry import Geometry, NAMES, default_geometry       # noqa: E402


# ---------------------------------------------------------------- helpers

def run_pipeline(path, geom, constants=None, use_direct=False, **kw):
    p = pipeline.Pipeline(geom, constants, use_direct=use_direct, **kw)
    ests, msgs = [], []
    for o in stream.replay_objects(path):
        for r in p.feed(o):
            (msgs if isinstance(r, pipeline.Message) else ests).append(r)
    return p, ests, msgs


def make_constants(tmp_path, geom, hw_seed=5, angle=0.0, snr=25.0, reflection=None):
    b = sim.SimBoard(geom, hw_seed=hw_seed, boot_seed=1, snr_db=snr)
    b.run(8, lambda t: angle, cal_at=(3.0,), reflection=reflection)
    path = b.write(str(tmp_path / "ref.bin"))
    p, _, _ = run_pipeline(path, geom, record_reference=True)
    w, spread = calibration.measure_reference(p.ref_packets, geom, angle)
    return calibration.Constants.build(w, p.last_passes, geom, angle, spread), b


def settled(ests, angle_fn, skip_s=1.0, step_s=5.0, t_start=6.0):
    """Calibrated estimates at least skip_s after each angle step."""
    out = []
    for e in ests:
        if e.calibrated and e.host_t >= t_start and (e.host_t - t_start) % step_s > skip_s:
            out.append((angle_fn(e.host_t), e.raw))
    return np.array(out)


STEPS = [-60, -40, -20, 0, 20, 40, 60]


def sweep_fn(t):
    return 0.0 if t < 6 else STEPS[min(int((t - 6) // 5), len(STEPS) - 1)]


# ------------------------------------------------------------------ stream

def test_cobs_roundtrip():
    rng = np.random.default_rng(0)
    for n in (0, 1, 253, 254, 255, 600):
        data = rng.integers(0, 3, n).astype(np.uint8).tobytes()      # lots of zeros
        enc = stream.cobs_encode(data)
        assert b"\x00" not in enc
        assert stream.cobs_decode(enc) == data


def test_frames_decode_amid_text_and_corruption():
    rec = stream.encode_frame("R", 2, bytes([1]) + stream.REC_HDR.pack(
        (3 << 16) | 7, 123, -40, -90, 1, 0, 0, 0, 6, stream.REC_CAL | stream.REC_SEQ_PAYLOAD, 256) + bytes(range(128)))
    ev = stream.encode_frame("E", 1, stream.EVENT.pack(stream.EV_PASS_START, 1, 9, 0, 20, 4, 5000))
    bad = bytearray(ev)
    bad[5] ^= 0xFF
    dec = stream.StreamDecoder()
    objs = dec.feed(b"hello\n" + rec + bytes(bad) + ev + b"# text line\n")
    kinds = [type(o).__name__ for o in objs]
    assert kinds == ["Text", "Record", "Event", "Text"]
    r, e = objs[1], objs[2]
    assert r.x == 2 and r.is_cal and r.session == 3 and r.frame_idx == 7 and len(r.ht) == 128
    assert e.kind == stream.EV_PASS_START and e.x == 1 and e.session == 9 and e.seq_no == 4
    assert dec.frames_bad == 1


# --------------------------------------------------------------------- dsp

def test_ht_bytes_layout_matches_simulator():
    g = default_geometry()
    b = sim.SimBoard(g, snr_db=200)
    base = np.exp(1j * np.linspace(0, 3, 56)) * 0.8
    ht = b._rx(2, base, 0.0)
    h = dsp.ht_to_h(ht)
    # same shape across sub-carriers once the per-packet slope and offset are removed
    z = h * np.conj(base)
    z = z * np.exp(-1j * np.angle(np.sum(z[1:] * np.conj(z[:-1]))) * dsp.HT_USED)
    assert np.std(np.angle(z * np.conj(z.mean()))) < 0.05


def test_slope_removal_keeps_phase_at_centre():
    rng = np.random.default_rng(1)
    k = dsp.HT_USED
    H = np.ones((3, k.size), complex)
    H[0] *= np.exp(1j * (0.7 + 0.08 * k))
    H[1] *= np.exp(1j * (-1.2 - 0.05 * k))
    H[2] *= np.exp(1j * (0.3 + 0.02 * k))          # reference
    H *= np.exp(1j * rng.uniform(-np.pi, np.pi, k.size))   # common to all receivers: must not matter
    Hc, slopes = dsp.remove_timing_slopes(H, 2)
    ph = dsp.rel_phase(Hc, 2)
    assert np.allclose(ph, [0.4, -1.5, 0.0], atol=1e-9)


def test_music_and_bartlett_find_a_plane_wave():
    g = default_geometry()
    for ang in (-55.0, -12.5, 0.0, 33.3, 70.0):
        a = g.steering([ang])[:, 0]
        R = np.outer(a, a.conj()) + 0.01 * np.eye(4)
        grid = g.grid(0.5)
        A = g.steering(grid)
        assert abs(dsp.peak(grid, dsp.music(R, A))[0] - ang) < 0.1
        assert abs(dsp.peak(grid, dsp.bartlett(R, A))[0] - ang) < 0.3
        assert dsp.coherence(R) > 0.95


# ------------------------------------------------------------- calibration

def test_reference_recovers_true_phase_offsets(tmp_path):
    g = default_geometry()
    K, b = make_constants(tmp_path, g, hw_seed=9)
    tot = b.phi + b.hw.beta
    ref = NAMES.index(g.reference)
    for n in g.names:
        truth = calibration.wrap(-tot[NAMES.index(n)] + tot[ref])
        assert abs(calibration.wrap(K.direct_w[n] - truth)) < math.radians(1.0), n
    # Pass A reached T2 and T4, pass B reached T1 and T4
    assert set(K.K["T1"]) == {"T2", "T4"} and set(K.K["T2"]) == {"T1", "T4"}


def test_constants_save_load(tmp_path):
    g = default_geometry()
    K, _ = make_constants(tmp_path, g)
    K.save(tmp_path / "c.json")
    L = calibration.Constants.load(tmp_path / "c.json")
    assert L.K == K.K and L.reference == "T3"


# -------------------------------------------------------------- end to end

def test_new_boot_clean_conditions(tmp_path):
    """Constants from one boot, angles from another boot (new random PLL phases)."""
    g = default_geometry()
    K, _ = make_constants(tmp_path, g, hw_seed=4)
    b = sim.SimBoard(g, hw_seed=4, boot_seed=77).run(6 + 5 * len(STEPS), sweep_fn, cal_at=(3.0,))
    _, ests, msgs = run_pipeline(b.write(str(tmp_path / "run.bin")), g, K)
    assert any("applied" in m.text for m in msgs)
    s = settled(ests, sweep_fn)
    assert len(s) > 100
    assert np.max(np.abs(s[:, 1] - s[:, 0])) < 0.5


def test_noise_keeps_error_small(tmp_path):
    g = default_geometry()
    K, _ = make_constants(tmp_path, g, hw_seed=4, snr=15)
    b = sim.SimBoard(g, hw_seed=4, boot_seed=78, snr_db=8).run(6 + 5 * len(STEPS), sweep_fn, cal_at=(3.0,))
    _, ests, _ = run_pipeline(b.write(str(tmp_path / "run.bin")), g, K)
    s = settled(ests, sweep_fn)
    err = s[:, 1] - s[:, 0]
    assert np.sqrt(np.mean(err ** 2)) < 2.0
    within_45 = np.abs(s[:, 0]) <= 45
    assert np.max(np.abs(err[within_45])) < 3.0


def test_uncalibrated_until_first_calibration(tmp_path):
    g = default_geometry()
    K, _ = make_constants(tmp_path, g, hw_seed=4)
    b = sim.SimBoard(g, hw_seed=4, boot_seed=79).run(10, lambda t: 20.0, cal_at=(3.0,))
    _, ests, _ = run_pipeline(b.write(str(tmp_path / "run.bin")), g, K)
    early = [e for e in ests if e.host_t < 3.0]
    late = [e for e in ests if e.host_t > 4.5]
    assert early and not any(e.calibrated for e in early)
    assert late and all(e.calibrated for e in late)
    assert all(abs(e.raw - 20.0) < 0.5 for e in late)


def test_transceiver_restart_invalidates_then_recovers(tmp_path):
    """T2 restarts at 12 s (new PLL phase): estimates stop being calibrated until
    the recalibration the master runs afterwards, then are right again."""
    g = default_geometry()
    K, _ = make_constants(tmp_path, g, hw_seed=4)
    b = sim.SimBoard(g, hw_seed=4, boot_seed=80).run(30, lambda t: 25.0, cal_at=(3.0,), reboots=[(12.0, 1)])
    _, ests, msgs = run_pipeline(b.write(str(tmp_path / "run.bin")), g, K)
    texts = " | ".join(m.text for m in msgs)
    assert "no longer valid" in texts and "calibration #2 applied" in texts
    gap = [e for e in ests if 13.5 < e.host_t < 14.9]
    assert gap and not any(e.calibrated for e in gap)
    after = [e for e in ests if e.host_t > 16.5]
    assert after and all(e.calibrated and abs(e.raw - 25.0) < 0.5 for e in after)


def test_stale_calibration_would_be_wrong(tmp_path):
    """Why the restart handling matters: keep the old corrections after a
    restart and the angle is off - here by several times the calibrated error
    (one wrong receiver out of four; more if more restart)."""
    g = default_geometry()
    K, _ = make_constants(tmp_path, g, hw_seed=4)
    b = sim.SimBoard(g, hw_seed=4, boot_seed=81).run(8, lambda t: 25.0, cal_at=(3.0,))
    b.phi[1] += 2.5                                         # T2 re-locked, nobody told the pipeline
    b2_path = str(tmp_path / "run.bin")
    b.out = [o for o in b.out if o[0] < 6.0]
    b.run(6, lambda t: 25.0, cal_at=(), t0=6.0)
    _, ests, _ = run_pipeline(b.write(b2_path), g, K)
    late = [e for e in ests if e.host_t > 7.0]
    assert late and np.median([abs(e.raw - 25.0) for e in late]) > 2.0   # calibrated: < 0.5


def test_reflection_biases_but_stays_in_plan_range(tmp_path):
    g = default_geometry()
    K, _ = make_constants(tmp_path, g, hw_seed=4)
    b = sim.SimBoard(g, hw_seed=4, boot_seed=82, snr_db=15)
    b.run(6 + 5 * len(STEPS), sweep_fn, cal_at=(3.0,), reflection=(0.4, -35.0, 15e-9))
    _, ests, _ = run_pipeline(b.write(str(tmp_path / "run.bin")), g, K)
    s = settled(ests, sweep_fn)
    err = np.abs(s[:, 1] - s[:, 0])
    assert np.max(err) < 15.0            # the plan's indoor range is 5-20 deg


def test_mirror_switch_flips_sign(tmp_path):
    g = default_geometry()
    K, _ = make_constants(tmp_path, g, hw_seed=4)
    b = sim.SimBoard(g, hw_seed=4, boot_seed=83).run(10, lambda t: 30.0, cal_at=(3.0,))
    path = b.write(str(tmp_path / "run.bin"))
    gm = Geometry.from_dict({**g.to_dict(), "mirror": True})
    _, ests, _ = run_pipeline(path, gm, K)
    late = [e for e in ests if e.host_t > 4.5]
    assert late and all(abs(e.raw + 30.0) < 0.5 for e in late)


def test_two_antenna_bench_mode(tmp_path):
    """With antennas on T2 and T3 only (today's bench), the passes can't
    calibrate, but the corrections from `reference` work directly (--direct)
    until a transceiver restarts."""
    g2 = Geometry.from_dict({"elements": {"T2": [0.0, 0.0], "T3": [6.15, 0.0]}, "reference": "T3"})
    b = sim.SimBoard(g2, hw_seed=6, boot_seed=5).run(8, lambda t: 0.0, cal_at=(3.0,))
    p, _, _ = run_pipeline(b.write(str(tmp_path / "ref2.bin")), g2, record_reference=True)
    w, spread = calibration.measure_reference(p.ref_packets, g2, 0.0)
    K = calibration.Constants.build(w, p.last_passes, g2, 0.0, spread)
    # same boot continues, target moves to -25 deg
    b.out = []
    b.run(6, lambda t: -25.0, cal_at=(), t0=8.0)
    _, ests, _ = run_pipeline(b.write(str(tmp_path / "run2.bin")), g2, K, use_direct=True, method="bartlett")
    assert ests and all(e.calibrated and abs(e.raw + 25.0) < 1.0 for e in ests)


def test_geometry_spacing_check():
    assert default_geometry().max_spacing_ok()
    wide = Geometry.from_dict({"elements": {"T1": [0, 0], "T2": [10, 0], "T3": [20, 0]}, "reference": "T3"})
    assert not wide.max_spacing_ok()


# ------------------------------------------------------ firmware link test

@pytest.mark.skipif(shutil.which("gcc") is None, reason="needs gcc")
def test_firmware_link_commands(tmp_path):
    src = os.path.join(HERE, "..", "..", "common", "csi_link")
    exe = str(tmp_path / "test_link_cmd")
    subprocess.run(["gcc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-I", os.path.join(src, "include"),
                    "-o", exe, os.path.join(src, "test", "test_link_cmd.c"), os.path.join(src, "csil_link.c")],
                   check=True)
    r = subprocess.run([exe], capture_output=True, text=True)
    assert r.returncode == 0, r.stdout
