"""
Signal processing for one packet and one window of packets: CSI bytes to
complex values, cleaning, covariance, Bartlett and MUSIC.

Written with AI assistance (Claude). Review before relying on it.

Shapes: H is (M, K) complex - M receivers (array elements), K = 56 used
HT-LTF sub-carriers (-28..28 without 0).
"""
import numpy as np

HT_USED = np.array([k for k in range(-28, 29) if k != 0])
_SLOTS = np.where(HT_USED >= 0, HT_USED, HT_USED + 64)
_ADJ = np.diff(HT_USED) == 1            # neighbouring pairs (skips the gap at DC)


def ht_to_h(ht):
    """128 HT-LTF bytes (imag, real int8 per slot, slots 0..31 then -32..-1)
    -> 56 complex values over HT_USED."""
    v = np.frombuffer(ht, dtype=np.int8).astype(np.float64)
    imag, real = v[0::2], v[1::2]
    return real[_SLOTS] + 1j * imag[_SLOTS]


def remove_timing_slopes(H, ref):
    """Each receiver detects the start of a packet at a slightly different
    moment, which adds a phase slope across the sub-carriers that changes
    from packet to packet. Remove each receiver's slope relative to the
    reference, keeping the phase at the centre (the part the PLLs and the
    angle set).

    The slope is the angle of the summed products of neighbouring
    sub-carriers, which needs no phase unwrapping and tolerates noise.
    Returns (cleaned H, slopes in rad per sub-carrier)."""
    Z = H * np.conj(H[ref])
    lag = Z[:, 1:] * np.conj(Z[:, :-1])
    slope = np.angle(lag[:, _ADJ].sum(axis=1))
    slope[ref] = 0.0
    return H * np.exp(-1j * slope[:, None] * HT_USED[None, :]), slope


def normalise(H):
    """Scale each receiver to unit average power. The ESP32-S3 scales each
    packet's CSI by its own power of two (and receivers differ in gain), so
    only the phases between receivers are used for the angle."""
    p = np.sqrt(np.mean(np.abs(H) ** 2, axis=1, keepdims=True))
    p[p == 0] = 1.0
    return H / p


def rel_phase(H, ref):
    """(M,) phase of each receiver relative to the reference, from a cleaned H:
    angle of the sum over sub-carriers of H_m * conj(H_ref)."""
    return np.angle((H * np.conj(H[ref])).sum(axis=1))


def clean(H, ref):
    """Slope removal + normalisation: what every packet goes through."""
    Hc, _ = remove_timing_slopes(H, ref)
    return normalise(Hc)


def apply_correction(H, w):
    """Subtract the calibration phases w (M,) radians."""
    return H * np.exp(-1j * np.asarray(w))[:, None]


def covariance(snapshots):
    """Spatial covariance over packets and sub-carriers: each sub-carrier of
    each packet is one M-element snapshot. snapshots: iterable of (M, K)."""
    X = np.concatenate(list(snapshots), axis=1)
    return X @ X.conj().T / X.shape[1]


def bartlett(R, A):
    """Delay-and-sum power per steering vector. A: (M, N). Returns (N,), max 1
    for normalised data and a perfect plane wave."""
    M = A.shape[0]
    tr = np.real(np.trace(R))
    return np.real(np.einsum("mn,mk,kn->n", A.conj(), R, A)) / (M * tr if tr > 0 else 1.0)


def music(R, A, n_sources=1):
    """MUSIC pseudo-spectrum: 1 / power of the steering vector in the noise
    subspace. Sharper peaks than Bartlett, but needs n_sources < M."""
    M = R.shape[0]
    if not 1 <= n_sources < M:
        raise ValueError("MUSIC needs 1 <= sources < elements")
    _, V = np.linalg.eigh(R)                    # ascending eigenvalues
    En = V[:, :M - n_sources]
    d = np.sum(np.abs(En.conj().T @ A) ** 2, axis=0)
    return 1.0 / np.maximum(d, 1e-12)


def coherence(R):
    """Share of the power in the strongest eigenvector: 1 = a single clean
    plane wave, 1/M = no structure (noise, or strong multipath)."""
    ev = np.linalg.eigvalsh(R)
    tot = ev.sum()
    return float(ev[-1] / tot) if tot > 0 else 0.0


def peak(grid, P, wrap=False):
    """Highest point of a spectrum, refined with a parabola through the
    three samples around it (in dB). Returns (angle_deg, value)."""
    i = int(np.argmax(P))
    n = len(P)
    if wrap:
        im, ip = (i - 1) % n, (i + 1) % n
    elif 0 < i < n - 1:
        im, ip = i - 1, i + 1
    else:
        return float(grid[i]), float(P[i])
    y0, y1, y2 = 10 * np.log10(np.maximum([P[im], P[i], P[ip]], 1e-30))
    den = y0 - 2 * y1 + y2
    off = 0.5 * (y0 - y2) / den if den < 0 else 0.0
    step = grid[1] - grid[0]
    a = grid[i] + float(np.clip(off, -0.5, 0.5)) * step
    if wrap:
        a = (a + 180.0) % 360.0 - 180.0
    return float(a), float(P[i])
