"""Fly-by (multi-drop) channel model for DIMM command/address nets.

Frequency domain cascade of lossy RLGC line sections, shunt capacitances for
vias and DRAM inputs, a far end termination to VTT and a driver behind a
motherboard line. The pulse response at every DRAM comes from an inverse FFT;
the eye is the worst case (peak distortion) eye for NRZ data.

numpy only. Units: SI unless the name says otherwise.
"""

import math
from dataclasses import dataclass, field

import numpy as np

C0 = 299_792_458.0
RHO_CU = 1.72e-8


@dataclass
class Layer:
    z0: float              # characteristic impedance of the routed width (ohm)
    er_eff: float          # effective permittivity
    width_mm: float = 0.1
    cu_um: float = 35.0
    tand: float = 0.02


@dataclass
class Driver:
    r: float = 34.0        # output impedance
    v_high: float = 1.2
    v_low: float = 0.0
    rise_ps: float = 150.0  # 20-80 %
    mb_z0: float = 45.0    # motherboard trace
    mb_delay_ps: float = 500.0
    mb_loss_db_nyq: float = 1.0


@dataclass
class FlyBy:
    """sections[k] is the list of runs from node k to node k+1; node 0 is the
    contact, nodes 1..n are DRAMs, the last node is the termination resistor."""
    sections: list
    layers: dict
    c_in_pf: float = 1.2   # DRAM input capacitance (CA pins, no ODT on DDR4 CA)
    r_in: float = math.inf  # set to 39 to reproduce a model with a resistive receiver
    c_node_pf: float = 0.25  # pad, fan-out via and dog-bone at each DRAM
    c_via_pf: float = 0.3  # each via along the route
    r_term: float = 39.0
    v_tt: float = 0.6
    c_term_pf: float = 0.3
    extra_pf: dict = field(default_factory=dict)
    loads: dict = field(default_factory=dict)   # node -> number of DRAM inputs (default 1)
    # node -> runs of a stub from the chain to that DRAM: the node sits at the
    # junction on the chain, the DRAM at the end of the stub
    stubs: dict = field(default_factory=dict)


def _line_abcd(f, length_m, lay: Layer):
    w = 2 * np.pi * f
    L = lay.z0 * math.sqrt(lay.er_eff) / C0
    C = math.sqrt(lay.er_eff) / (C0 * lay.z0)
    rdc = RHO_CU / (lay.width_mm * 1e-3 * lay.cu_um * 1e-6)
    delta = np.sqrt(RHO_CU / (np.pi * np.maximum(f, 1.0) * 4e-7 * np.pi))
    rac = RHO_CU / (2 * (lay.width_mm * 1e-3) * delta)     # both faces of the strip
    R = np.maximum(rdc, rac)
    G = w * C * lay.tand
    Z = R + 1j * w * L
    Y = G + 1j * w * C
    gam = np.sqrt(Z * Y)
    zc = np.sqrt(Z / Y)
    gl = gam * length_m
    ch, sh = np.cosh(gl), np.sinh(gl)
    return ch, zc * sh, sh / zc, ch


def _mb_abcd(f, drv: Driver, rate):
    """Motherboard trace: lossless delay with a loss that is drv.mb_loss_db_nyq at Nyquist,
    growing with sqrt(f)."""
    fn = rate / 2
    a = drv.mb_loss_db_nyq / 8.686 * np.sqrt(np.maximum(f, 1.0) / fn)
    gl = a + 1j * 2 * np.pi * f * drv.mb_delay_ps * 1e-12
    ch, sh = np.cosh(gl), np.sinh(gl)
    z = drv.mb_z0
    return ch, z * sh, sh / z, ch


def _mul(m1, m2):
    a1, b1, c1, d1 = m1
    a2, b2, c2, d2 = m2
    return a1 * a2 + b1 * c2, a1 * b2 + b1 * d2, c1 * a2 + d1 * c2, c1 * b2 + d1 * d2


def _shunt(f, y):
    one = np.ones_like(f, dtype=complex)
    return one, 0 * one, y * one, one


def transfer(fb: FlyBy, drv: Driver, f, rate):
    """Voltage at every node (contact, DRAMs, termination) per volt of source EMF.
    Returns an array (nodes, freqs)."""
    w = 2 * np.pi * f
    n_nodes = len(fb.sections) + 1
    # admittance to ground at each node
    yn = []
    for k in range(n_nodes):
        y = np.zeros_like(f, dtype=complex)
        if 0 < k < n_nodes - 1:
            m = fb.loads.get(k, 1)
            y = y + m * 1j * w * (fb.c_in_pf + fb.c_node_pf) * 1e-12
            if math.isfinite(fb.r_in) and m:
                y = y + m / fb.r_in
        if k == n_nodes - 1:
            y = y + 1.0 / fb.r_term + 1j * w * fb.c_term_pf * 1e-12
        y = y + 1j * w * fb.extra_pf.get(k, 0.0) * 1e-12
        yn.append(y)
    # a DRAM on a stub: the junction sees the stub's input admittance, the DRAM
    # gets the junction voltage divided by A + B * Y_load of the stub
    one = np.ones_like(f, dtype=complex)
    stub_div = {}
    for k, runs in fb.stubs.items():
        k = int(k)
        st = _runs_abcd(fb, f, w, runs)
        a, b, c, d = st
        y_load = yn[k]
        yn[k] = (c + d * y_load) / (a + b * y_load)
        stub_div[k] = a + b * y_load
    # chain from node k to the far end as ABCD, built backwards
    # M_k: from node k (after its shunt) to the end
    Mtail = (one, 0 * one, 0 * one, one)
    mats = [None] * n_nodes
    Mtail = _mul(_shunt(f, yn[-1]), Mtail)
    mats[-1] = Mtail
    for k in range(n_nodes - 2, -1, -1):
        sec = _runs_abcd(fb, f, w, fb.sections[k])
        Mtail = _mul(_shunt(f, yn[k]), _mul(sec, mats[k + 1]))
        mats[k] = Mtail
    # source: EMF -> driver R -> motherboard line -> node 0
    Mfull = _mul((one, drv.r * one, 0 * one, one), _mul(_mb_abcd(f, drv, rate), mats[0]))
    # the far end is open (all loads are shunts): V_end = EMF / A_full
    v_end = 1.0 / Mfull[0]
    out = np.zeros((n_nodes, len(f)), complex)
    for k in range(n_nodes):
        out[k] = v_end * mats[k][0]
        if k in stub_div:
            out[k] = out[k] / stub_div[k]
    return out


def _runs_abcd(fb, f, w, runs):
    one = np.ones_like(f, dtype=complex)
    sec = (one, 0 * one, 0 * one, one)
    for kind, length in runs:
        if kind == "via":
            sec = _mul(sec, _shunt(f, 1j * w * fb.c_via_pf * 1e-12))
        else:
            sec = _mul(sec, _line_abcd(f, length * 1e-3, fb.layers[kind]))
    return sec


def grid_for(rate, fmax=40e9, t_window=40e-9):
    """(f, df) with a whole number of time samples in one bit, so that the bits of an eye do not drift."""
    dt = 1.0 / rate / max(1, int(round(2 * fmax / rate)))
    n = int(round(t_window / dt / 2))
    df = 1.0 / (2 * n * dt)
    f = np.arange(n + 1) * df
    f[0] = df * 1e-3
    return f, df


def pulse_responses(fb: FlyBy, drv: Driver, rate, fmax=40e9, t_window=40e-9):
    f, df = grid_for(rate, fmax, t_window)
    n = len(f) - 1
    H = transfer(fb, drv, f, rate)
    H[:, 0] = H[:, 0].real
    ui = 1.0 / rate
    # Gaussian edge with the given 20-80 % rise time
    sigma = drv.rise_ps * 1e-12 / 1.683
    edge = np.exp(-0.5 * (2 * np.pi * f * sigma) ** 2)
    # pulse of one UI
    spec = (1 - np.exp(-2j * np.pi * f * ui)) / (2j * np.pi * f)
    spec[0] = ui
    swing = drv.v_high - drv.v_low
    N = 2 * n
    dt = 1.0 / (N * df)
    p = np.fft.irfft(H * spec * edge * swing, N) / dt
    t = np.arange(N) * dt
    s = np.fft.irfft(H * edge / (2j * np.pi * f) * swing, N) / dt  # step (for the DC levels)
    return t, p, ui


def eyes(fb: FlyBy, drv: Driver, rate, n_isi=40):
    """Worst case eye per node: (height V, centered 1-UI heights array)."""
    t, p, ui = pulse_responses(fb, drv, rate)
    dt = t[1] - t[0]
    spu = int(round(ui / dt))
    res = []
    wide_offs = range(-spu, spu + 1)
    for k in range(p.shape[0]):
        pk = p[k]
        i_peak = int(np.argmax(pk))
        wide_h = []
        for off in wide_offs:
            i0 = i_peak + off
            if not (0 <= i0 < len(pk)):
                wide_h.append(-1e9)
                continue
            cur = pk[i0]
            isi = np.array([pk[i0 + m * spu] for m in range(-n_isi, n_isi + 1)
                            if m != 0 and 0 <= i0 + m * spu < len(pk)])
            wide_h.append(cur - np.sum(np.abs(isi)))
        wide_h = np.array(wide_h)
        best_idx = int(np.argmax(wide_h))
        best_h = float(wide_h[best_idx])
        open_idx = np.where(wide_h > 0)[0]
        if len(open_idx):
            mid = int(round(0.5 * (open_idx[0] + open_idx[-1])))
        else:
            mid = best_idx
        start = max(0, min(len(wide_h) - spu, mid - spu // 2))
        heights = wide_h[start:start + spu]
        res.append((best_h, heights))
    return res, spu


def clock_diff(fb_p: FlyBy, fb_n: FlyBy, drv: Driver, f_ck, threshold, n_per=40):
    """Steady state differential clock at each DRAM node.

    A clock is a fixed 1010 pattern at twice its frequency, so a peak distortion
    data eye is the wrong measure for it. Both legs are driven with the periodic
    pattern (N inverted), the waveforms are built by superposing the one bit pulse
    responses and the differential P - N is taken per node. Returns per DRAM node
    (amplitude V, share of the half period with |P - N| >= threshold): the
    amplitude is the smallest |P - N| at the centre of the high and the low half
    period, the centre being where the differential peaks."""
    rate = 2 * f_ck
    t, pp, ui = pulse_responses(fb_p, drv, rate)
    _, pn, _ = pulse_responses(fb_n, drv, rate)
    dt = t[1] - t[0]
    spu = int(round(ui / dt))
    n = pp.shape[1]

    def periodic(p, phase):
        # bits 1 at even (phase 0) or odd (phase 1) UIs, steady state around the
        # middle of the record
        v = np.zeros(n)
        for k in range(-n_per, n_per + 1):
            if (k + phase) % 2 == 0:
                v += np.roll(p, k * spu)
        return v

    out = []
    for k in range(1, pp.shape[0] - 1):
        vd = periodic(pp[k], 0) - periodic(pn[k], 1)
        # one clock period in the steady state region: two UIs starting at the
        # peak of the high half
        i_pk = int(np.argmax(pp[k]))
        seg = vd[i_pk - spu // 2: i_pk - spu // 2 + 2 * spu]
        hi, lo = seg[:spu], seg[spu:]
        c_hi = int(np.argmax(hi))
        c_lo = int(np.argmin(lo))
        amp = min(hi[c_hi], -lo[c_lo])
        frac = 0.5 * (float(np.sum(hi >= threshold)) + float(np.sum(-lo >= threshold))) / spu
        out.append((float(amp), frac))
    return out


def dc_levels(fb: FlyBy, drv: Driver):
    """Steady high and low voltage at each DRAM (resistive divider to VTT)."""
    rin = fb.r_in
    g = 1.0 / fb.r_term + (0 if not math.isfinite(rin) else (len(fb.sections) - 1) / rin)
    # Thevenin: source through driver R, loads to VTT (term) and to ground (rx, if any)
    def level(v):
        gs = 1.0 / drv.r
        return (v * gs + fb.v_tt / fb.r_term) / (gs + g)
    return level(drv.v_high), level(drv.v_low)


def arrivals(fb: FlyBy, drv: Driver, rate):
    """Time (s) at which the step response at every node crosses half way between
    its start and final level: the flight time from the source to that node,
    loading included. Comparing two nets at the same node gives their skew."""
    df = 1.0 / 40e-9
    n = int(40e9 / df)
    f = np.arange(n + 1) * df
    f[0] = df * 1e-3
    H = transfer(fb, drv, f, rate)
    H[:, 0] = H[:, 0].real
    sigma = drv.rise_ps * 1e-12 / 1.683
    edge = np.exp(-0.5 * (2 * np.pi * f * sigma) ** 2)
    N = 2 * n
    dt = 1.0 / (N * df)
    step = np.cumsum(np.fft.irfft(H * edge, N), axis=1)
    out = []
    for k in range(step.shape[0]):
        v = step[k]
        half = 0.5 * v[N // 2]
        i = int(np.argmax(v >= half))
        if i == 0:
            out.append(float("nan"))
            continue
        frac = (half - v[i - 1]) / (v[i] - v[i - 1])
        out.append((i - 1 + frac) * dt)
    return out
