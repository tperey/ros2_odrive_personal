"""
Model motor current response: predict actual current from the current setpoint.

Five models are fit and compared. All minimize the same thing: squared error of the
SIMULATED current, every sample weighted equally.
    firN              N-tap FIR (--taps). Weights' running sum is the step response.
    iir3              3rd order linear filter. Same order as PI loop + inductance + back-EMF.
    firN_speed        FIR whose weights blend from a "stopped" set to a "fast" set with speed.
    physics           PI loop + inductance + resistance + back-EMF from measured speed.
    physics_deadtime  physics + voltage loss opposing current, which stalls the current
                      at zero crossings (looks like inverter dead-time).

All currents are in A, in the sign convention of the logged iq_set/iq_act:
    iq_cmd = commanded current = (logged torque command) / Kt
    iq_set = ODrive current setpoint
    iq_act = ODrive measured current

Data:
    train/validation = full_control*   (split by segment)
    test             = generated*      (stand-in until dedicated test logs are collected.
                                        Then change TEST_IDENTIFIERS)
    NOTE: generated has no fast same-sign jumps (the swing-up kick), so judge those
    on validation.

Usage: python CurrentAnalyzer.py                    fit, save weights to json, print train/val/test error
       python CurrentAnalyzer.py --taps 30          same, with 30-tap FIRs (default 20)
       python CurrentAnalyzer.py --test             only score saved weights on test
       python CurrentAnalyzer.py --plot-logs        plot generated logs, one at a time
    Add to any of the first three:
       --plot-test [N]   plot N test segments (default 5), one at a time, with predictions
       --plot            plot each model's response to two example steps
       --plot-errors     histogram of each model's errors on ALL data (train + validation + test),
                         with a normal fit. The mean/std are also saved to each model's json
"""

import argparse
import json
import pickle
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt
from scipy.linalg import hankel
from scipy.optimize import least_squares
from scipy.signal import lfilter, ss2tf

# Kt the ODrive is configured with (tau_set/iq_set = 0.0827 in the logs).
# Other scripts round this to 0.083.
TORQUE_CONSTANT = 0.0827  # [N-m/A]

DT = 0.001              # [s] sample time the models are fit at
MAX_GAP_MS = 5          # Cut segments where consecutive samples are further apart than this
MIN_FROZEN = 50         # [samples] iq_set AND iq_act unchanged this long = motor idle
MIN_SEGMENT = 500       # [samples] drop segments shorter than this
WARMUP = 50             # [samples] not fit/scored at segment start (no filter history yet)
STEP_THRESH = 1.5       # [A] setpoint jump in one sample that counts as a step
STEP_WINDOW = 20        # [samples] after a step, scored separately

VAL_FRACTION = 0.2      # Of the segments in each log
SEED = 0

DEFAULT_TAPS = 20

TRAIN_IDENTIFIERS = ["full_control"]
TEST_IDENTIFIERS = ["generated"]  # Don't tune anything based on these!

FULL_SPEED = 10.0       # [rev/s] firN_speed uses purely the "fast" weights above this

# Physics models
SUBSTEPS = 8            # Integration steps per sample
FIT_PRE, FIT_POST = 40, 40  # [samples] fitting window around each jump/random point
FIT_SKIP = 25           # [samples] not fit at window start (initial state is a guess)
N_RANDOM_WINDOWS = 1000 # Fitting windows away from jumps

# FurataStateMachine.hpp states (full_control logs only)
STATE_NAMES = {1: "SWING_UP", 2: "BALANCE", 5: "RESET"}

MODEL_COLORS = ["tab:blue", "tab:orange", "tab:purple", "tab:brown", "tab:red"]

CONFIG_DIR = Path(__file__).resolve().parents[4] / "config" / "m8325s_furata"
LOGS_DIR = Path(__file__).resolve().parent.parent / "logs"


@dataclass
class Segment:
    """Continuous stretch of data with the motor active. No time gaps inside."""
    log_name: str
    time: np.ndarray
    iq_set: np.ndarray
    iq_act: np.ndarray
    vel: np.ndarray    # [rev/s]
    state: np.ndarray


def previous(x):
    """x delayed by one sample, so a model only uses speed it already knows"""
    return np.concatenate([x[:1], x[:-1]])


def lag_matrix(u, n_taps):
    """[u[n], u[n-1], ...] per row. Steady state assumed before the first sample."""
    padded = np.concatenate([np.full(n_taps - 1, u[0]), u])
    return np.lib.stride_tricks.sliding_window_view(padded, n_taps)[:, ::-1]


@dataclass
class LinearModel:
    """iq_act = lfilter(b, a, iq_set) + offset"""
    name: str
    b: np.ndarray
    a: np.ndarray
    offset: float

    equation = "iq_act = scipy.signal.lfilter(b, a, iq_set) + offset"

    def simulate(self, iq_set):
        """Predict actual current from setpoint only. Assumes steady state at iq_set[0]."""
        u0 = iq_set[0]
        dc_gain = self.b.sum() / self.a.sum()
        return lfilter(self.b, self.a, iq_set - u0) + dc_gain * u0 + self.offset

    def predict(self, segments):
        return [self.simulate(s.iq_set) for s in segments]

    def params(self):
        return {"b": self.b.tolist(), "a": self.a.tolist(), "offset": float(self.offset)}

    @classmethod
    def from_params(cls, name, d):
        return cls(name, np.array(d["b"]), np.array(d["a"]), d["offset"])


@dataclass
class SpeedFIR:
    """FIR with weights that depend on speed"""
    name: str
    b_stopped: np.ndarray
    b_extra: np.ndarray   # Added on top, scaled by r = min(|vel| / FULL_SPEED, 1)
    vel_gain: float
    offset: float

    equation = ("iq_act[n] = sum_k (b_stopped[k] + r*b_extra[k])*iq_set[n-k] + vel_gain*vel[n-1] + offset, "
                "r = min(|vel[n-1]|/full_speed, 1), vel in rev/s")

    @staticmethod
    def features(segment, n_taps):
        U = lag_matrix(segment.iq_set, n_taps)
        v = previous(segment.vel)[:, None]
        r = np.minimum(np.abs(v) / FULL_SPEED, 1.0)
        return np.hstack([U, r * U, v, np.ones_like(v)])

    def predict(self, segments):
        w = np.concatenate([self.b_stopped, self.b_extra, [self.vel_gain, self.offset]])
        return [self.features(s, len(self.b_stopped)) @ w for s in segments]

    def params(self):
        return {"b_stopped": self.b_stopped.tolist(), "b_extra": self.b_extra.tolist(),
                "vel_gain": float(self.vel_gain), "offset": float(self.offset), "full_speed": FULL_SPEED}

    @classmethod
    def from_params(cls, name, d):
        return cls(name, np.array(d["b_stopped"]), np.array(d["b_extra"]), d["vel_gain"], d["offset"])


@dataclass
class PhysicsModel:
    """
    PI current controller on an R-L winding. Everything is divided by the inductance L,
    since only the ratios can be identified:

        dz/dt = e,   e = iq_set - i
        di/dt = kp*e + ki*z - r*i - ke*w - vd*tanh(i/i0)
        iq_act = i + offset
    """
    name: str
    kp: float       # Kp/L [1/s]
    ki: float       # Ki/L [1/s^2]
    r: float        # R/L  [1/s]
    ke: float       # Ke/L [A/rad]
    vd: float       # Vd/L [A/s]. 0 = no zero crossing term
    i0: float       # [A] width of the zero crossing
    arrival: float  # Fraction of a sample before n at which the setpoint logged at n took effect
    offset: float   # [A]

    equation = ("dz/dt = e; di/dt = kp*e + ki*z - r*i - ke*w - vd*tanh(i/i0); e = iq_set - i; "
                "iq_act = i + offset. w in rad/s, from the previous sample")
    PARAMS = ["kp", "ki", "r", "ke", "vd", "i0", "arrival", "offset"]

    def simulate_batch(self, iq_set, vel):
        """Simulate many equal length runs at once. Inputs are (time, run). vel in rev/s."""
        w = vel * 2.0 * np.pi
        h = DT / SUBSTEPS
        # Portion of each setpoint change that is active in each substep
        blend = np.clip(np.arange(1, SUBSTEPS + 1) - SUBSTEPS * (1 - self.arrival), 0, 1)

        i = iq_set[0].copy()  # Start in steady state
        z = (self.r * i + self.ke * w[0] + self.vd * np.tanh(i / self.i0)) / self.ki
        out = np.empty_like(iq_set)
        out[0] = i
        for n in range(1, len(iq_set)):
            du = iq_set[n] - iq_set[n-1]
            emf = self.ke * w[n-1]
            for m in blend:
                e = iq_set[n-1] + m * du - i
                z = z + h * e
                di = self.kp * e + self.ki * z - self.r * i - emf
                stiffness = self.r
                if self.vd:
                    sat = np.tanh(i / self.i0)
                    di = di - self.vd * sat
                    stiffness = stiffness + self.vd / self.i0 * (1 - sat**2)
                i = i + h * di / (1 + h * stiffness)  # Linearly implicit: stable through the steep tanh
            out[n] = i
        return out + self.offset

    def predict(self, segments):
        """Runs all segments together (padded to the longest), much faster than one by one"""
        n = max(len(s.time) for s in segments)
        def pad(x):
            return np.pad(x, (0, n - len(x)), mode="edge")
        U = np.column_stack([pad(s.iq_set) for s in segments])
        V = np.column_stack([pad(s.vel) for s in segments])
        Y = self.simulate_batch(U, V)
        return [Y[:len(s.time), k] for k, s in enumerate(segments)]

    def params(self):
        return {**{k: float(getattr(self, k)) for k in self.PARAMS}, "substeps": SUBSTEPS}

    @classmethod
    def from_params(cls, name, d):
        return cls(name, *[d[k] for k in cls.PARAMS])


MODEL_TYPES = {cls.__name__: cls for cls in (LinearModel, SpeedFIR, PhysicsModel)}


def save_model(model, path, extra):
    out = {"name": model.name, "type": type(model).__name__, "equation": model.equation,
           "units": "A", "dt": DT, **model.params(), **extra}
    with open(path, "w") as f:
        json.dump(out, f, indent=2)
    print(f"Wrote {path}")


def save_error_stats(models, errors, identifiers):
    """Add the normal fit of the errors (predicted - measured) to each model's json"""
    for m in models:
        path = model_path(m.name)
        with open(path) as f:
            d = json.load(f)
        err = errors[m.name]
        d["error_all_data"] = {"mean": float(err.mean()), "std": float(err.std()),
                               "n_samples": len(err), "logs": identifiers}
        with open(path, "w") as f:
            json.dump(d, f, indent=2)
        print(f"Saved error std = {err.std():.4f} A to {path.name}")


def load_model(path):
    with open(path) as f:
        d = json.load(f)
    return MODEL_TYPES[d["type"]].from_params(d["name"], d)


def find_jumps(iq_set):
    """True where the setpoint jumped by more than STEP_THRESH in one sample"""
    return np.abs(np.diff(iq_set, prepend=iq_set[0])) > STEP_THRESH


class CurrentAnalyzer:

    def __init__(self):
        self.log_dict = {}

    def add_all_logs(self, top_path, identifier="generated"):
        """Add the logs in every folder under top_path whose name contains identifier"""
        for folder in sorted(Path(top_path).rglob("*")):
            if folder.is_dir() and identifier in folder.name:
                for path in sorted(folder.glob("*.pkl")):
                    self.add_log(path, f"{folder.name}/{path.stem}")

    def add_log(self, log_path, log_name):
        with open(log_path, "rb") as f:
            log = pickle.load(f)
        log = {k: np.asarray(v) for k, v in log.items()}
        self._postprocess(log, log_name)
        self.log_dict[log_name] = log

    def _postprocess(self, log, name):
        log["time"] = (log["time"] - log["time"][0]) / 1000.0  # [ms] -> [s]

        if "nocog" in name:
            # cmd has the opposite sign, and is sent BEFORE polling (so no shift needed)
            log["iq_cmd"] = -log["cmd"] / TORQUE_CONSTANT
            log["iq_set_aligned"] = log["iq_set"]
        else:
            log["iq_cmd"] = log["cmd"] / TORQUE_CONSTANT

            # Telemetry is polled BEFORE the command is sent, so the setpoint
            # for the command at N is logged at N+1. Shift it back by 1.
            # (Last sample has no successor, so it is held.)
            # ONLY for comparing against iq_cmd! iq_set and iq_act come from the same
            # CAN message, so models must be fit with the raw iq_set.
            log["iq_set_aligned"] = np.append(log["iq_set"][1:], log["iq_set"][-1])

    # ---------------------------------------------------------------------------
    # Segments
    # ---------------------------------------------------------------------------
    def build_segments(self, name):
        """Split a log at time gaps and idle stretches, dropping short leftovers"""
        log = self.log_dict[name]
        u, y, t = log["iq_set"], log["iq_act"], log["time"]
        n = len(t)

        # Idle: both currents exactly repeat for a long time
        repeat = np.concatenate([[False], (np.diff(u) == 0) & (np.diff(y) == 0)])
        edges = np.diff(np.concatenate([[0], repeat.astype(int), [0]]))
        starts, ends = np.where(edges == 1)[0], np.where(edges == -1)[0]
        active = np.ones(n, dtype=bool)
        for start, end in zip(starts, ends):
            if end - start >= MIN_FROZEN:
                active[start:end] = False

        # New segment wherever activity toggles or time jumps
        is_cut = (np.diff(active.astype(int)) != 0) | (np.diff(t) > MAX_GAP_MS / 1000.0)
        bounds = np.concatenate([[0], np.where(is_cut)[0] + 1, [n]])

        state = log.get("sm_state", np.zeros(n, dtype=int))
        segments = []
        for start, end in zip(bounds[:-1], bounds[1:]):
            if active[start] and (end - start) >= MIN_SEGMENT:
                segments.append(Segment(name, t[start:end], u[start:end].astype(float),
                                        y[start:end].astype(float), log["vel"][start:end].astype(float),
                                        state[start:end]))

        kept = sum(len(s.time) for s in segments)
        print(f"  {name}: {len(segments)} segments, kept {100*kept/n:.0f}% of {n} samples")
        return segments

    def build_all_segments(self):
        return [s for name in self.log_dict for s in self.build_segments(name)]

    @staticmethod
    def split_segments(segments, val_fraction=VAL_FRACTION, seed=SEED):
        """Randomly hold out whole segments for validation, from every log"""
        rng = np.random.default_rng(seed)
        train, val = [], []
        for name in dict.fromkeys(s.log_name for s in segments):
            group = [s for s in segments if s.log_name == name]
            n_val = max(1, round(val_fraction * len(group)))
            val_idx = set(rng.permutation(len(group))[:n_val].tolist())
            for i, s in enumerate(group):
                (val if i in val_idx else train).append(s)
        return train, val

    # ---------------------------------------------------------------------------
    # Fitting
    # ---------------------------------------------------------------------------
    @staticmethod
    def solve_linear(segments, features, n_taps):
        """
        Linear least squares of iq_act on features(segment). Lags are built per segment, so
        they never cross a cut. The QR factor is updated segment by segment: same answer as
        one big lstsq, without the big matrix.
        """
        first = max(WARMUP, n_taps - 1)  # First sample with a full history
        R = None
        for s in segments:
            block = np.column_stack([features(s), s.iq_act])[first:]
            R = np.linalg.qr(block if R is None else np.vstack([R, block]), mode="r")
        return np.linalg.lstsq(R[:, :-1], R[:, -1], rcond=None)[0]

    @classmethod
    def fit_fir(cls, segments, n_taps=DEFAULT_TAPS):
        w = cls.solve_linear(segments, lambda s: np.column_stack(
            [lag_matrix(s.iq_set, n_taps), np.ones(len(s.time))]), n_taps)
        return LinearModel(f"fir{n_taps}", w[:-1], np.array([1.0]), float(w[-1]))

    @classmethod
    def fit_speed_fir(cls, segments, n_taps=DEFAULT_TAPS):
        w = cls.solve_linear(segments, lambda s: SpeedFIR.features(s, n_taps), n_taps)
        return SpeedFIR(f"fir{n_taps}_speed", w[:n_taps], w[n_taps:2*n_taps], float(w[-2]), float(w[-1]))

    @staticmethod
    def fit_physics(segments, deadtime, seed=SEED):
        """
        Fit the physics model by simulating short windows: every setpoint jump, plus random
        points elsewhere. Windows are weighted by how many samples they stand for, so this
        approximates the error over all samples, like the other fits.
        """
        rng = np.random.default_rng(seed)
        jump_windows, other = [], []
        n_other = 0
        for k, s in enumerate(segments):
            last = -FIT_POST
            is_jump = find_jumps(s.iq_set)
            for j in np.where(is_jump)[0]:
                if j - last >= FIT_POST - 10 and FIT_PRE <= j < len(s.time) - FIT_POST:
                    jump_windows.append((k, j))
                    last = j
            near = np.convolve(is_jump, np.ones(FIT_PRE + FIT_POST), mode="same") > 0.5
            centers = np.where(~near)[0]
            centers = centers[(centers >= FIT_PRE) & (centers < len(s.time) - FIT_POST)]
            n_other += len(centers)
            other.append((k, centers))
        random_windows = []
        for k, centers in other:
            n = round(N_RANDOM_WINDOWS * len(centers) / n_other)
            random_windows += [(k, c) for c in rng.choice(centers, n, replace=False)]

        windows = jump_windows + random_windows
        def stack(field):
            return np.column_stack([getattr(segments[k], field)[c-FIT_PRE:c+FIT_POST] for k, c in windows])
        U, Y, V = stack("iq_set"), stack("iq_act"), stack("vel")
        n_fit = FIT_PRE + FIT_POST - FIT_SKIP
        weight = np.ones(len(windows))
        weight[len(jump_windows):] = max(1.0, n_other / (len(random_windows) * n_fit))
        root_weight = np.sqrt(weight)

        #                 kp    ki   r    ke   vd   i0   arrival offset
        scale = np.array([1e3, 1e5, 1e2, 1e2, 1e3, 1.0, 1.0,    1.0])
        lower = np.array([.02, .001, 0., -5., 0.,  .03, 0.,    -1.0])
        upper = np.array([6.,  60., 20., 20., 30., 3.0, 1.0,    1.0])
        starts = np.array([[1.0, 1.5, 1., 1., 1.5, 0.3, 0.4, 0.0],
                           [1.7, 10., 3., 1.4, 8., 0.5, 0.3, 0.0]])
        free = np.ones(8, dtype=bool)
        if not deadtime:
            free[[4, 5]] = False
        name = "physics_deadtime" if deadtime else "physics"

        def unpack(x):
            full = np.array([0, 0, 0, 0, 0, 1.0, 0, 0])
            full[free] = x * scale[free]
            return PhysicsModel(name, *full.tolist())

        def residuals(x):
            err = (unpack(x).simulate_batch(U, V) - Y)[FIT_SKIP:]
            return (err * root_weight).ravel()

        best = None
        for start in starts:
            fit = least_squares(residuals, start[free], bounds=(lower[free], upper[free]),
                                diff_step=1e-3, max_nfev=30)
            rms = np.sqrt(2 * fit.cost / (weight.sum() * n_fit))
            print(f"  start: rms = {rms:.4f} A, {fit.nfev} evals ({fit.message})")
            if best is None or fit.cost < best.cost:
                best = fit
        for x, lo, hi, param in zip(best.x, lower[free], upper[free], np.array(PhysicsModel.PARAMS)[free]):
            if min(x - lo, hi - x) < 1e-3 * (hi - lo):
                print(f"  WARNING: {param} ended at a bound")
        return unpack(best.x)

    @staticmethod
    def fit_iir(segments, fir, order=3, n_starts=6, seed=SEED):
        """
        Fit b, a, offset by minimizing the SIMULATED current error (not one-step-ahead
        prediction from measured current, which noise biases).

        Nonlinear, so: start from the FIR's response plus perturbed copies, optimize each
        on a subset of segments, then refine the best one on all of them.
        """
        def unpack(x):
            return LinearModel(f"iir{order}", x[:order+1],
                                np.concatenate([[1.0], x[order+1:-1]]), x[-1])

        def residuals(x, segs):
            model = unpack(x)
            if np.abs(np.roots(model.a)).max() >= 0.999:  # Unstable: reject
                return np.full(sum(len(s.time) - WARMUP for s in segs), 10.0)
            return np.concatenate([(model.simulate(s.iq_set) - s.iq_act)[WARMUP:] for s in segs])

        # Initial guess: low order state space model with the FIR's impulse response
        h = fir.b
        half = len(h) // 2
        U, sv, Vt = np.linalg.svd(hankel(h[1:half+1], h[half:]))
        root = np.sqrt(sv[:order])
        obs, ctrl = U[:, :order] * root, (Vt[:order].T * root).T
        A = np.linalg.lstsq(obs[:-1], obs[1:], rcond=None)[0]
        poles, vecs = np.linalg.eig(A)
        poles = poles * np.minimum(1.0, 0.98 / np.abs(poles))  # Force stable
        A = np.real(vecs @ np.diag(poles) @ np.linalg.inv(vecs))
        b0, a0 = ss2tf(A, ctrl[:, :1], obs[:1], [[h[0]]])
        x0 = np.concatenate([b0[0], a0[1:], [fir.offset]])

        rng = np.random.default_rng(seed)
        subset = [segments[i] for i in rng.permutation(len(segments))[:max(1, len(segments)//10)]]
        best = None
        for i in range(n_starts):
            start = x0 if i == 0 else x0 * (1 + 0.15 * rng.standard_normal(len(x0)))
            if np.abs(np.roots(np.concatenate([[1.0], start[order+1:-1]]))).max() >= 0.999:
                continue
            fit = least_squares(residuals, start, x_scale="jac", args=(subset,), max_nfev=40)
            print(f"  start {i}: subset rms = {np.sqrt(2*fit.cost/len(fit.fun)):.4f} A")
            if best is None or fit.cost < best.cost:
                best = fit
        if best is None:
            raise RuntimeError("No stable starting point for the IIR fit")

        fit = least_squares(residuals, best.x, x_scale="jac", args=(segments,), max_nfev=30)
        model = unpack(fit.x)
        print(f"  final: {fit.message} |poles| = {np.round(np.abs(np.roots(model.a)), 3)}")
        return model

    # ---------------------------------------------------------------------------
    # Evaluation
    # ---------------------------------------------------------------------------
    @staticmethod
    def evaluate(models, segments, title):
        """
        Print RMS error [A] of each model, next to the "actual = setpoint" baseline.
        Returns the RMS errors, and every individual error (predicted - measured).
        """
        after_step, state = [], []
        for s in segments:
            jumps = find_jumps(s.iq_set)
            window = np.convolve(jumps, np.ones(STEP_WINDOW))[:len(jumps)] > 0.5
            after_step.append(window[WARMUP:])
            state.append(s.state[WARMUP:])
        after_step, state = np.concatenate(after_step), np.concatenate(state)

        masks = {"all": np.ones(len(state), dtype=bool),
                 "after_step": after_step, "elsewhere": ~after_step}
        for num, label in STATE_NAMES.items():
            masks[label] = state == num
            if label != "RESET":
                masks[f"{label}_step"] = after_step & (state == num)
        masks = {k: m for k, m in masks.items() if m.any()}

        print(f"\n--- {title}: {len(segments)} segments, {len(state)} samples. RMS error [A] ---")
        print(f"{'':18s}" + "".join(f"{k:>14s}" for k in masks))
        actual = np.concatenate([s.iq_act[WARMUP:] for s in segments])
        predictions = {"act=set": [s.iq_set for s in segments]}
        predictions.update({m.name: m.predict(segments) for m in models})
        results, errors = {}, {}
        for name, prediction in predictions.items():
            err = np.concatenate([p[WARMUP:] for p in prediction]) - actual
            errors[name] = err
            results[name] = {k: float(np.sqrt(np.mean(err[m]**2))) for k, m in masks.items()}
            print(f"{name:18s}" + "".join(f"{v:14.3f}" for v in results[name].values()))
        return results, errors

    @staticmethod
    def plot_error_histograms(models, errors, limit=1.5):
        """Histogram of (predicted - measured) for each model, with a normal fit"""
        fig, axes = plt.subplots(2, 3, figsize=(16, 7), sharex=True, sharey=True)
        bins = np.linspace(-limit, limit, 151)
        width = bins[1] - bins[0]
        x = np.linspace(-limit, limit, 500)
        for ax, m, color in zip(axes.flat, models, MODEL_COLORS):
            err = errors[m.name]
            mean, std = err.mean(), err.std()
            # Normalize by ALL samples, so it is comparable to the normal fit
            counts, _ = np.histogram(err, bins)
            ax.bar(bins[:-1], counts / (len(err) * width), width=width, align="edge", color=color, alpha=0.5)
            ax.plot(x, np.exp(-0.5 * ((x - mean) / std)**2) / (std * np.sqrt(2 * np.pi)),
                    color="black", label=f"Normal fit\nmean = {mean:+.4f} A\nstd = {std:.4f} A")
            outside = np.mean(np.abs(err) > limit)
            ax.set_title(f"{m.name} ({100*outside:.2f}% beyond +/-{limit} A)")
            ax.legend(loc="upper right")
            ax.grid(True, alpha=0.3)
            ax.tick_params(labelbottom=True)
        for ax in axes.flat[len(models):]:
            ax.set_visible(False)
        for ax in axes[:, 0]:
            ax.set_ylabel("Probability density (1/A)")
        for ax in axes[1]:
            ax.set_xlabel("Predicted - measured (A)")
        n = len(errors[models[0].name])
        fig.suptitle(f"Model errors on train + validation + test ({n} samples)")
        fig.tight_layout()
        plt.show()

    @staticmethod
    def plot_models(models):
        """Simulated response of every model to two example steps"""
        fig, axes = plt.subplots(1, 2, figsize=(16, 6))
        n, jump = 80, 40
        t = np.arange(n) - jump
        cases = [("Crosses zero, arm stopped", -3.0, 3.0, 0.0),
                 ("Same sign, fast arm (like the swing-up kick)", -8.0, -3.0, 12.0)]
        for ax, (title, before, after, speed) in zip(axes, cases):
            u = np.where(t < 0, before, after)
            segment = Segment("example", t * DT, u, u, np.full(n, speed), np.zeros(n, dtype=int))
            ax.plot(t, u, color="black", label="Iq setpoint")
            for m, color in zip(models, MODEL_COLORS):
                ax.plot(t, m.predict([segment])[0], color=color, marker=".", label=m.name)
            ax.set_xlim(-5, 35)
            ax.set_xlabel("Time after step (ms)")
            ax.set_ylabel("Current (A)")
            ax.set_title(title)
            ax.legend()
            ax.grid(True, alpha=0.3)
        fig.tight_layout()
        plt.show()

    def plot_currents(self):
        """Plot commanded vs setpoint vs actual current, one log at a time"""
        for name, log in self.log_dict.items():
            fig, ax = plt.subplots(figsize=(14, 6))

            ax.plot(log["time"], log["iq_act"], linewidth=1, marker=".", markersize=3, color="tab:green", label="Iq actual")
            ax.plot(log["time"], log["iq_set_aligned"], linewidth=1, marker=".", markersize=3, color="tab:blue", label="Iq setpoint")
            ax.plot(log["time"], log["iq_cmd"], linewidth=1, marker=".", markersize=3, color="black", label="Iq command (cmd/Kt)")
            ax.set_xlabel("Time (s)")
            ax.set_ylabel("Current (A)")
            ax.set_title(f"{name} - Commanded vs Setpoint vs Actual Current")
            ax.legend(loc="upper right")
            ax.grid(True, alpha=0.3)
            fig.tight_layout()

            plt.show()  # Blocks until closed
            plt.close(fig)


    @staticmethod
    def plot_segments(models, segments, n_plots, title):
        """
        Setpoint, measured and predicted current (top) and prediction error (bottom),
        for n_plots segments spread evenly over the list. One at a time.
        The setpoint is the models' input, so there is no predicted setpoint.
        """
        n_plots = min(n_plots, len(segments))
        chosen = np.linspace(0, len(segments) - 1, n_plots).round().astype(int)
        predictions = [m.predict([segments[i] for i in chosen]) for m in models]
        for k, i in enumerate(chosen):
            s = segments[i]
            fig, axes = plt.subplots(2, 1, figsize=(16, 7), sharex=True, height_ratios=[2.5, 1])
            axes[0].plot(s.time, s.iq_act, color="tab:green", linewidth=1, marker=".", markersize=3, label="Iq measured")
            axes[0].plot(s.time, s.iq_set, color="black", linewidth=1, label="Iq setpoint")
            for m, prediction, color in zip(models, predictions, MODEL_COLORS):
                pred = prediction[k]
                rms = np.sqrt(np.mean((pred - s.iq_act)[WARMUP:]**2))
                axes[0].plot(s.time, pred, color=color, linewidth=1.2, label=f"Iq predicted ({m.name})")
                axes[1].plot(s.time, pred - s.iq_act, color=color, linewidth=1, label=f"{m.name} (rms {rms:.3f} A)")
            axes[0].set_ylabel("Current (A)")
            axes[0].set_title(f"{title} segment {i+1}/{len(segments)} - {s.log_name}")
            axes[1].set_ylabel("Predicted - measured (A)")
            axes[1].set_xlabel("Time (s)")
            for ax in axes:
                ax.legend(loc="upper right", fontsize=8)
                ax.grid(True, alpha=0.3)
            fig.tight_layout()
            plt.show()  # Blocks until closed
            plt.close(fig)


def model_path(name):
    return CONFIG_DIR / f"current_model_{name}.json"


def load_segments(identifiers):
    analyzer = CurrentAnalyzer()
    for identifier in identifiers:
        analyzer.add_all_logs(LOGS_DIR, identifier=identifier)
    return analyzer.build_all_segments()


def fit_and_save(n_taps, show_plot):
    print("Building train/validation segments")
    train, val = CurrentAnalyzer.split_segments(load_segments(TRAIN_IDENTIFIERS))
    print(f"{len(train)} train segments, {len(val)} validation segments")

    print(f"Fitting {n_taps}-tap FIR")
    fir = CurrentAnalyzer.fit_fir(train, n_taps)
    print("Fitting 3rd order")
    # Always started from the default FIR, so the result doesn't depend on --taps
    iir_init = fir if n_taps == DEFAULT_TAPS else CurrentAnalyzer.fit_fir(train)
    iir = CurrentAnalyzer.fit_iir(train, iir_init)
    print(f"Fitting speed-dependent {n_taps}-tap FIR")
    speed_fir = CurrentAnalyzer.fit_speed_fir(train, n_taps)
    print("Fitting physics model")
    physics = CurrentAnalyzer.fit_physics(train, deadtime=False)
    print("Fitting physics model with zero crossing term")
    physics_dt = CurrentAnalyzer.fit_physics(train, deadtime=True)
    models = [fir, iir, speed_fir, physics, physics_dt]

    train_rmse, train_errors = CurrentAnalyzer.evaluate(models, train, "TRAIN")
    val_rmse, val_errors = CurrentAnalyzer.evaluate(models, val, "VALIDATION")
    for m in models:
        save_model(m, model_path(m.name), {
            "train_rmse": train_rmse[m.name],
            "validation_rmse": val_rmse[m.name],
            "validation_rmse_act_equals_set": val_rmse["act=set"],
            "logs": sorted({s.log_name for s in train}),
            "val_fraction": VAL_FRACTION, "seed": SEED})
    if show_plot:
        CurrentAnalyzer.plot_models(models)
    return models, val, [train_errors, val_errors]


def load_models(n_taps):
    names = [f"fir{n_taps}", "iir3", f"fir{n_taps}_speed", "physics", "physics_deadtime"]
    paths = [model_path(name) for name in names]
    for path in paths:
        if not path.exists():
            raise SystemExit(f"{path} not found. Fit it first: python CurrentAnalyzer.py --taps {n_taps}")
    return [load_model(path) for path in paths]


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--taps", type=int, default=DEFAULT_TAPS, help="Number of FIR taps (default %(default)s)")
    parser.add_argument("--test", action="store_true", help="Skip fitting, just score the saved models on test")
    parser.add_argument("--plot", action="store_true", help="Plot each model's response to two example steps")
    parser.add_argument("--plot-test", type=int, nargs="?", const=5, default=0, metavar="N",
                        help="Plot N test segments with predictions (default 5)")
    parser.add_argument("--plot-errors", action="store_true",
                        help="Plot error histograms with a normal fit, over all data")
    parser.add_argument("--plot-logs", action="store_true", help="Plot generated logs, one at a time")
    args = parser.parse_args()
    if not 1 <= args.taps < MIN_SEGMENT:
        parser.error(f"--taps must be between 1 and {MIN_SEGMENT - 1}")
    if args.plot_test < 0:
        parser.error("--plot-test can't be negative")

    if args.plot_logs:
        analyzer = CurrentAnalyzer()
        analyzer.add_all_logs(LOGS_DIR, identifier="generated")
        analyzer.plot_currents()
    else:
        if args.test:
            models, val, errors = load_models(args.taps), [], []
            if args.plot_errors:
                _, train_val_errors = CurrentAnalyzer.evaluate(
                    models, load_segments(TRAIN_IDENTIFIERS), "TRAIN + VALIDATION")
                errors.append(train_val_errors)
        else:
            models, val, errors = fit_and_save(args.taps, args.plot)

        title = "TEST"
        print("Building test segments")
        test = load_segments(TEST_IDENTIFIERS)
        if test:
            errors.append(CurrentAnalyzer.evaluate(models, test, title)[1])
            if args.test and args.plot:
                CurrentAnalyzer.plot_models(models)
        else:
            print(f"  No test logs yet (looked for {TEST_IDENTIFIERS} folders in {LOGS_DIR})")
            test, title = val, "VALIDATION"

        if not args.test or args.plot_errors:
            all_errors = {m.name: np.concatenate([e[m.name] for e in errors]) for m in models}
            save_error_stats(models, all_errors, TRAIN_IDENTIFIERS + (TEST_IDENTIFIERS if title == "TEST" else []))
            if args.plot_errors:
                CurrentAnalyzer.plot_error_histograms(models, all_errors)

        if args.plot_test and test:
            CurrentAnalyzer.plot_segments(models, test, args.plot_test, title)
