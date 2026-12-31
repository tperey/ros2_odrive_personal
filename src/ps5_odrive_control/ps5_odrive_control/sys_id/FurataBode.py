"""
FurataBode: measured frequency response from torque cmd to motor angle t1 and
pendulum angle, from the open-loop sys-id logs, against the linearized model.

Data: logs whose folder name contains "cogd_all" (pendulum attached, anti-cogging
on), recorded by sine_tau_pend_sid (multi-tone sines: 0.5, 1, 2, 2.5, 5 Hz) and
step_tau_pend_sid (square waves 1-5 Hz, whose odd harmonics reach ~25 Hz).
Closed-loop logs (full_control, dist_reject) are NOT usable for an open-loop
Bode: in BALANCE cmd = -K x of the logged state, so the output/torque ratio
mostly reflects the controller, not the plant. They are skipped.

Method, per excitation segment (runs are separated by >= 0.3 s of cmd = 0):
  - cut at logging gaps, resample to a uniform 1 kHz grid, drop the first SETTLE_S (transient),
    trim to a whole number of WINDOW_S windows (every excitation frequency is a
    multiple of 1/WINDOW_S, so each tone lands exactly on an FFT bin)
  - detrend, FFT; excited bins are those with |U| > EXCITED_FRAC * max|U|
  - H(f) = Y(f) / U(f), kept if the output stands SNR_MIN above its neighbouring
    unexcited bins
  - the pendulum swings about hanging; a segment whose |angle from hanging|
    exceeds --max-pend (default 0.6 rad) is drawn hollow: past that, sin(t2) ~ t2
    no longer holds, so the linear model isn't expected to match.

Model (FurataKFBase::_dynamics linearized about hanging, config values):
    M q'' + B q' + K q = [tau; 0],  q = [t1, t2 from hanging]
    M = [[J1zz + m2 L1^2 + J2xx, m2 L1 l2], [m2 L1 l2, J2zz]]
    B = diag(b1, b2),  K = diag(0, m2 g l2)
Coulomb friction (fs1) and cogging are left out; they matter most at low
amplitude / low frequency.

    python FurataBode.py [log_dirs...] [--max-pend 0.6] [--save out.png]
"""

import argparse
import pickle
from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt

from FurataPostprocessor import CONFIG_DIR, G, load_hpp_constants

LOGS_ROOT = Path(__file__).resolve().parent.parent / "logs"
NAME_FILTER = "cogd_all"

FS = 1000.0          # [Hz] resample rate
GAP_BETWEEN_S = 0.3  # [s] cmd == 0 at least this long separates segments
MAX_GAP_S = 0.02     # [s] a segment is cut at its first logging gap longer than this
                     #     (they sit at run ends, plus one at the very first sample)
SETTLE_S = 1.0       # [s] dropped from each segment start (transient)
# [s] analysis length unit: sines have 0.5 Hz multiples (0.5, 1, 2, 2.5, 5),
# square waves whole-Hz fundamentals (1-5 Hz) and their odd harmonics
WINDOW_S = {"sine": 2.0, "step": 1.0}
EXCITED_FRAC = 0.1   # bins with |U| above this fraction of the peak count as excited
SNR_MIN = 4.0        # output bin vs median of its unexcited neighbours
F_MAX = 30.0         # [Hz]


def load_model(config_dir=CONFIG_DIR):
    a1 = load_hpp_constants(config_dir / "arm1.hpp")
    a2 = load_hpp_constants(config_dir / "arm2.hpp")
    L1, l2, m2 = a1["L_1"], a2["l2"], a2["m2"]
    R = m2 * L1 * l2
    M = np.array([[a1["J1zz_hat"] + m2 * L1 ** 2 + a2["J2xx"], R], [R, a2["J2zz_hat"]]])
    B = np.diag([a1["b1"], a2["b2"]])
    return M, B, m2 * G * l2


def model_frf(f, M, B, mgl, upright=False):
    """H(j 2 pi f) for tau -> [t1, t2] (complex, [2, len(f)]). upright: the
    unstable upright linearization (coupling and gravity sign flip)."""
    Mx = M.copy()
    if upright:
        Mx[0, 1] = Mx[1, 0] = -M[0, 1]
    K = np.diag([0.0, -mgl if upright else mgl])
    out = np.empty((2, len(f)), complex)
    for i, fi in enumerate(f):
        w = 2 * np.pi * fi
        out[:, i] = np.linalg.solve(-w ** 2 * Mx + 1j * w * B + K, [1.0, 0.0])
    return out


def load_log(path):
    """Load a sys-id log. These logs (single-ODrive telemetry, sendTelemetry_singleODCW)
    carry pos / vel as the ODrive's Pos_Estimate / Vel_Estimate, in TURNS: converted
    to rad here. pend_pos is already rad, 0 = hanging."""
    with open(path, "rb") as fh:
        d = pickle.load(fh)
    log = {k: np.asarray(v, float) for k, v in d.items() if len(v)}
    log["t"] = log["time"] / 1000.0
    log["pos"] = log["pos"] * 2 * np.pi
    log["vel"] = log["vel"] * 2 * np.pi
    return log


def segments(log):
    """(start, end) index pairs of excitation runs: cmd != 0, split by >= GAP_BETWEEN_S of 0."""
    t, u = log["t"], log["cmd"]
    idx = np.flatnonzero(np.abs(u) > 1e-6)
    if not len(idx):
        return []
    br = np.flatnonzero(np.diff(t[idx]) > GAP_BETWEEN_S)
    return list(zip(np.r_[idx[0], idx[br + 1]], np.r_[idx[br], idx[-1]] + 1))


def segment_frf(log, a, b, kind="sine"):
    """
    Frequency response points of one segment, or None if unusable.
    Returns dict: f [Hz], H1 (t1/tau), H2 (t2/tau, t2 from hanging), snr1, snr2,
    pend_amp (max |t2 from hanging| over the analysed part), tones.
    """
    t = log["t"][a:b]
    gaps = np.flatnonzero(np.diff(t) > MAX_GAP_S)
    if len(gaps) and gaps[0] < 5:  # gap right at the start: begin after it
        a += gaps[0] + 1
        t = log["t"][a:b]
        gaps = np.flatnonzero(np.diff(t) > MAX_GAP_S)
    if len(gaps):                  # stop at the first gap after that
        b = a + gaps[0] + 1
        t = log["t"][a:b]
    win = WINDOW_S[kind]
    t0 = t[0] + SETTLE_S
    n_win = int((t[-1] - t0) // win)
    if n_win < 1:
        return None
    tg = t0 + np.arange(int(round(n_win * win * FS))) / FS
    # Pendulum angle from hanging: raw encoder, 0 = hanging (matches the KF's t2_meas)
    th = np.unwrap(log["pend_pos"][a:b])
    sig = {k: np.interp(tg, t, v) for k, v in
           (("u", log["cmd"][a:b]), ("t1", log["pos"][a:b]), ("t2", th))}
    pend_from_hang = (sig["t2"] + np.pi) % (2 * np.pi) - np.pi
    pend_amp = float(np.max(np.abs(pend_from_hang)))
    turns = (sig["t2"].max() - sig["t2"].min()) / (2 * np.pi)

    n = len(tg)
    tc = tg - tg.mean()
    F = {}
    for k, y in sig.items():
        y = y - np.polyval(np.polyfit(tc, y, 1), tc)  # remove offset + drift
        F[k] = np.fft.rfft(y)
    f = np.fft.rfftfreq(n, 1 / FS)
    U = np.abs(F["u"])
    exc = (U > EXCITED_FRAC * U[1:].max()) & (f > 0) & (f <= F_MAX)
    if kind == "step":
        # Square wave: keep the fundamental and its odd harmonics only
        f0 = f[np.argmax(np.where(f > 0, U, 0))]
        ratio = f / f0
        exc &= (np.abs(ratio - np.round(ratio)) < 1e-6) & (np.round(ratio) % 2 == 1)
    k_exc = np.flatnonzero(exc)
    if not len(k_exc):
        return None

    def snr(Y, k):
        nb = [j for j in range(max(k - 12, 1), min(k + 13, len(f))) if not exc[j]]
        return np.abs(Y[k]) / max(np.median(np.abs(Y[nb])), 1e-15)

    out = dict(f=f[k_exc], H1=F["t1"][k_exc] / F["u"][k_exc], H2=F["t2"][k_exc] / F["u"][k_exc],
               snr1=np.array([snr(F["t1"], k) for k in k_exc]),
               snr2=np.array([snr(F["t2"], k) for k in k_exc]),
               pend_amp=pend_amp, turns=turns, u_amp=float(np.abs(log["cmd"][a:b]).max()),
               t_range=(t[0], t[-1]), dur=n / FS)
    return out


def collect(log_dirs):
    pts = []
    for d in log_dirs:
        d = Path(d)
        if NAME_FILTER not in d.name:
            print(f"skip {d.name}: not '{NAME_FILTER}' (closed-loop or other data)")
            continue
        for p in sorted(d.glob("*.pkl")):
            log = load_log(p)
            kind = "step" if "step" in d.name else "sine"
            for a, b in segments(log):
                r = segment_frf(log, a, b, kind)
                if r is None:
                    continue
                r.update(log=f"{d.name}", kind=kind)
                pts.append(r)
                print(f"  {d.name:24s} {r['t_range'][0]:6.1f}-{r['t_range'][1]:6.1f} s  "
                      f"|u| {r['u_amp']:.2f} Nm  pend max {r['pend_amp']:.2f} rad "
                      f"({r['turns']:.1f} turns)  {len(r['f'])} lines "
                      f"{np.array2string(r['f'], precision=1, max_line_width=200)}")
    return pts


def fit_delay(pts, M, B, mgl, max_pend=0.6, snr_min=SNR_MIN, f_min=3.0):
    """Pure time delay [s] that best explains the phase lag of the linear-range
    data vs the model above f_min (both channels pooled): least squares on
    wrapped(phase_data - phase_model) = -360 f tau."""
    f_all, d_all = [], []
    for p in pts:
        if p["pend_amp"] > max_pend:
            continue
        Hm = model_frf(p["f"], M, B, mgl)
        for col, key in enumerate(("H1", "H2")):
            ok = (p["f"] >= f_min) & (p[f"snr{col + 1}"] >= snr_min)
            dph = np.angle(p[key][ok] / Hm[col][ok])  # wrapped residual [rad]
            f_all.append(p["f"][ok])
            d_all.append(dph)
    f, d = np.concatenate(f_all), np.concatenate(d_all)
    if not len(f):
        return 0.0, 0
    tau = -np.sum(d * 2 * np.pi * f) / np.sum((2 * np.pi * f) ** 2)
    return float(tau), len(f)


def plot_bode(pts, max_pend=0.6, snr_min=SNR_MIN, show_upright=True):
    M, B, mgl = load_model()
    fm = np.logspace(np.log10(0.3), np.log10(F_MAX), 600)
    Hm = model_frf(fm, M, B, mgl)
    tau, n_tau = fit_delay(pts, M, B, mgl, max_pend, snr_min)
    print(f"fitted delay {1000 * tau:.1f} ms from {n_tau} linear-range points >= 3 Hz")
    Hu = model_frf(fm, M, B, mgl, upright=True) if show_upright else None
    f_res = np.sqrt(mgl / M[1, 1]) / (2 * np.pi)

    fig, axes = plt.subplots(2, 2, figsize=(16, 7), sharex=True)
    names = ("Motor angle t1 / torque cmd", "Pendulum angle (from hanging) / torque cmd")
    for col, key in enumerate(("H1", "H2")):
        ax_m, ax_p = axes[0, col], axes[1, col]
        ax_m.semilogx(fm, 20 * np.log10(np.abs(Hm[col])), color="k", lw=1.5,
                      label="model, hanging (linearized)")
        ph_model = np.degrees(np.unwrap(np.angle(Hm[col])))
        ax_p.semilogx(fm, ph_model, color="k", lw=1.5, label="model")
        ax_p.semilogx(fm, ph_model - 360 * fm * tau, color="tab:red", lw=1.2, ls="--",
                      label=f"model + {1000 * tau:.1f} ms delay (fit)")
        ax_p.legend(fontsize=7, loc="lower left")
        if Hu is not None:
            ax_m.semilogx(fm, 20 * np.log10(np.abs(Hu[col])), color="gray", lw=1, ls=":",
                          label="model, upright (unstable; not measurable open-loop)")
        n_used = 0
        for kind, marker in (("sine", "o"), ("step", "^")):
            for used in (True, False):
                sel = [(p, i) for p in pts if p["kind"] == kind
                       for i in range(len(p["f"]))
                       if p[f"snr{col + 1}"][i] >= snr_min and ((p["pend_amp"] <= max_pend) == used)]
                if not sel:
                    continue
                f = np.array([p["f"][i] for p, i in sel])
                H = np.array([p[key][i] for p, i in sel])
                ph = np.degrees(np.angle(H))
                # Show each phase on the branch nearest the model at that frequency
                ref = np.interp(f, fm, ph_model)
                ph = ph + 360 * np.round((ref - ph) / 360)
                kw = dict(marker=marker, ls="none", ms=6 if used else 5, alpha=0.85 if used else 0.5,
                          color="tab:blue" if kind == "sine" else "tab:orange",
                          mfc=None if used else "none")
                lbl = f"{kind} data" + ("" if used else f" (pendulum > {max_pend} rad)")
                ax_m.semilogx(f, 20 * np.log10(np.abs(H)), label=lbl, **kw)
                ax_p.semilogx(f, ph, **kw)
                n_used += len(sel) if used else 0
        for ax in (ax_m, ax_p):
            ax.axvline(f_res, color="tab:green", ls="--", lw=0.8)
            ax.grid(True, which="both", alpha=0.3)
        ax_m.set_title(f"{names[col]}   ({n_used} points within the linear range)", fontsize=10)
        ax_m.set_ylabel("Magnitude (dB re 1 rad/Nm)")
        ax_p.set_ylabel("Phase (deg)")
        ax_p.set_xlabel("Frequency (Hz)")
        ax_m.legend(fontsize=7, loc="lower left")
    axes[0, 1].text(f_res, axes[0, 1].get_ylim()[1], f" pendulum {f_res:.2f} Hz", color="tab:green",
                    fontsize=8, va="top")
    axes[1, 0].set_xlim(0.3, F_MAX)
    fig.suptitle("Furuta open-loop frequency response: torque cmd -> angles "
                 "(sinetau / steptau cogd_all logs) vs linearized model", fontsize=11)
    fig.tight_layout()
    return fig


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("log_dirs", nargs="*",
                        default=sorted(p for p in LOGS_ROOT.iterdir() if NAME_FILTER in p.name),
                        help=f"Log folders (default: every logs/*{NAME_FILTER}* folder)")
    parser.add_argument("--max-pend", type=float, default=0.6,
                        help="Max |pendulum angle from hanging| [rad] for a segment to count as linear")
    parser.add_argument("--snr-min", type=float, default=SNR_MIN)
    parser.add_argument("--save", default=None, help="Save the figure here instead of showing it")
    args = parser.parse_args()

    pts = collect(args.log_dirs)
    fig = plot_bode(pts, args.max_pend, args.snr_min)
    if args.save:
        fig.savefig(args.save, dpi=120)
        print(f"saved {args.save}")
    else:
        plt.show()
