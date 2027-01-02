"""
Postprocess full Furata pendulum control logs (swing-up + balance performance).

Loads every .pkl log in one or more folders, then splits each log into runs
using the logged state machine state (`sm_state`).

State numbers mirror `enum class State` in
Teensy_ODrive_PIO/lib/FurataSM/FurataStateMachine.hpp.

Run kinds:
  "full"      IDLE->SWING_UP transition, through BALANCE, RESET, IDLE, ending at
              the next IDLE->SWING_UP transition. The state sequence must be
              exactly SWING_UP, BALANCE, RESET, IDLE (e.g. a FELL -> IDLE cycle,
              with no RESET, is skipped).
  "swing_bal" IDLE->SWING_UP transition, through BALANCE, ending at the
              BALANCE->RESET transition.

A run needs to SEE its IDLE->SWING_UP transition, so a log that starts partway
through SWING_UP drops that first partial cycle. Runs never cross log files.

Log dict keys (logger_teensy_node.py, full Furata protocol):
    time (ms), pos, vel, iq_set, iq_act, tau_set, tau_act, cmd,
    pend_pos, pend_vel, pend_acc, sm_state, sm_fault, t1_meas, t2_meas
  cmd      = torque commanded by the state machine (tau)
  tau_set  = ODrive torque setpoint
  tau_act  = ODrive measured torque
  pend_pos = estimated pendulum angle, wrapped, 0 = upright

Logs and all internal math are in radians. Plots, titles and the disturbance printout
show angles in degrees (deg, deg/s) by default; pass --rad (or deg=False) for radians.
"""

import argparse
import pickle
import re
from dataclasses import dataclass, field
from enum import IntEnum
from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt


class State(IntEnum):
    """Mirror of FurataStateMachine.hpp State enum."""
    IDLE = 0
    SWING_UP = 1
    BALANCE = 2
    FAULT = 3
    BOOT = 4
    RESET = 5


STATE_COLORS = {
    State.IDLE: "lightgray",
    State.SWING_UP: "tab:orange",
    State.BALANCE: "tab:green",
    State.FAULT: "tab:red",
    State.BOOT: "tab:purple",
    State.RESET: "tab:blue",
}

# Expected state sequence (one entry per contiguous state block) for each run kind
FULL_SEQ = [State.SWING_UP, State.BALANCE, State.RESET, State.IDLE]
SWING_BAL_SEQ = [State.SWING_UP, State.BALANCE]

RUN_KINDS = ("full", "swing_bal")
# --kind choices: parsed run kinds, plus "log" = each whole log file as one run
KIND_CHOICES = RUN_KINDS + ("log",)

# Disturbance detection (BALANCE only, logs whose name contains "dist").
# Balanced noise floor measured ~0.026 rad / ~0.7 rad/s, so the quiet band is ~2x that.
DIST_TRIG_ANGLE = 0.05     # [rad]   |t2| above this, OR ...
DIST_TRIG_VEL = 2.0        # [rad/s] ... |t2d| above this, leaves the quiet band
DIST_QUIET_S = 0.3         # [s] must have been inside the quiet band this long before
DIST_MIN_SPIKE_VEL = 2.5   # [rad/s] and |t2d| must exceed this within ...
DIST_SPIKE_WINDOW_S = 0.15 # [s] ... this long after leaving the band (a hit, not slow drift)
DIST_SETTLE_ANGLE = 0.05   # [rad]   recovered when |t2| below this AND ...
DIST_SETTLE_VEL = 1.0      # [rad/s] ... |t2d| below this ...
DIST_SETTLE_HOLD_S = 0.2   # [s] ... continuously for this long

# Repo root is 4 levels up from sys_id/
CONFIG_DIR = (Path(__file__).resolve().parents[4]
              / "Teensy_ODrive_PIO/lib/config/m8325s_furata")
DEFAULT_LQR_HPP = CONFIG_DIR / "lqr.hpp"
DEFAULT_ARM2_HPP = CONFIG_DIR / "arm2.hpp"        # what FurataStateMachine.cpp includes
DEFAULT_SM_HPP = CONFIG_DIR / "sm_config.hpp"
G = 9.81  # matches the 9.81f in _swingUpTorque

# LQR state x = [t1 - t1_center, wrap(t2 - pi), t1d, t2d] = logged
# [pos - pos@catch, pend_pos, vel, pend_vel] (telemetry sends x_hat directly).
LQR_STATE_KEYS = ("pos", "pend_pos", "vel", "pend_vel")
LQR_TERM_LABELS = (r"$-K_{\theta_1}(\theta_1-\theta_{1,c})$", r"$-K_{\theta_2}\,\theta_2$",
                   r"$-K_{\dot\theta_1}\,\dot\theta_1$", r"$-K_{\dot\theta_2}\,\dot\theta_2$")
LQR_TERM_LABEL_UNCENTERED = r"$-K_{\theta_1}\,\theta_1$"
LQR_TERM_COLORS = ("tab:blue", "tab:green", "tab:purple", "tab:brown")


def load_lqr_gains(hpp_path):
    """Parse `constexpr float K[4] = {...};` out of lqr.hpp."""
    text = Path(hpp_path).read_text()
    m = re.search(r"K\s*\[\s*4\s*\]\s*=\s*\{([^}]*)\}", text)
    if m is None:
        raise ValueError(f"No K[4] found in {hpp_path}")
    return np.array([float(v.strip().rstrip("fF")) for v in m.group(1).split(",")])


def load_hpp_constants(hpp_path):
    """Scalar `constexpr <type> NAME = <number>;` entries of a config header -> dict."""
    text = Path(hpp_path).read_text()
    pat = r"constexpr\s+\w+\s+(\w+)\s*=\s*([-+]?[0-9]*\.?[0-9]+(?:[eE][-+]?[0-9]+)?)[fFuU]*\s*;"
    return {name: float(val) for name, val in re.findall(pat, text)}


def load_hpp_expr(hpp_path, name, consts):
    """
    Evaluate `constexpr <type> NAME = <arithmetic expression>;` from a config header,
    e.g. 0.1f*2.0f*Arm2Config::m2*9.81f*Arm2Config::l2. `Namespace::X` names are looked
    up in `consts` (a dict of name -> value). Only plain arithmetic is allowed.
    """
    text = Path(hpp_path).read_text()
    m = re.search(rf"constexpr\s+\w+\s+{name}\s*=\s*([^;]+);", text)
    if m is None:
        raise ValueError(f"No {name} in {hpp_path}")
    expr = re.sub(r"\w+::(\w+)", lambda mm: repr(consts[mm.group(1)]), m.group(1))
    expr = re.sub(r"(\d\.?\d*(?:[eE][-+]?\d+)?)[fF]", r"\1", expr)   # drop float suffixes
    if not re.fullmatch(r"[0-9eE.+\-*/() ]+", expr):
        raise ValueError(f"Unsupported expression for {name}: {m.group(1)}")
    return float(eval(expr, {"__builtins__": {}}))


def load_hpp_token(hpp_path, name):
    """Raw right-hand side of `constexpr ... NAME = <token>;` (enums, bools)."""
    m = re.search(rf"constexpr\s+\w+\s+{name}\s*=\s*([^;]+);", Path(hpp_path).read_text())
    if m is None:
        raise ValueError(f"No {name} in {hpp_path}")
    return m.group(1).strip()


@dataclass
class Run:
    log_name: str
    kind: str
    i0: int  # start index into the log (first SWING_UP sample)
    i1: int  # end index into the log (exclusive)
    # (state, start_idx, end_idx) blocks, indices relative to the log
    segments: list = field(default_factory=list)
    run_id: int = -1  # index within its kind, across all logs
    # Disturbance runs only ("dist"): run spans the BALANCE block it happened in
    i_event: int = -1   # first sample outside the quiet band
    i_catch: int = -1   # start of that BALANCE block (catch), for LQR t1 centering
    info: dict = field(default_factory=dict)  # recovery stats, see parse_disturbances


class FurataPostprocessor:

    def __init__(self, log_dirs, lqr_hpp=DEFAULT_LQR_HPP, arm2_hpp=DEFAULT_ARM2_HPP,
                 sm_hpp=DEFAULT_SM_HPP, deg=True):
        # Display units only: data stays in rad; plots/prints scale by self.ang_scale
        self.deg = deg
        self.ang_scale = 180.0 / np.pi if deg else 1.0
        self.ang_unit = "deg" if deg else "rad"
        if isinstance(log_dirs, (str, Path)):
            log_dirs = [log_dirs]
        self.log_dirs = [Path(d) for d in log_dirs]

        # NOTE: these are the CURRENT values in the repo. If they changed since a
        # log was recorded, recomputed laws won't match cmd (check the residuals).
        self.K = load_lqr_gains(lqr_hpp)
        print(f"LQR K from {Path(lqr_hpp).name}: {self.K}")

        arm2 = load_hpp_constants(arm2_hpp)
        sm = load_hpp_constants(sm_hpp)
        self.J2zz, self.m2, self.l2 = arm2["J2zz_hat"], arm2["m2"], arm2["l2"]
        self.swingup_gain, self.tau_max = sm["SWINGUP_GAIN"], sm["TAU_MAX"]
        # Energy target offset (law drives E -> E_offset) and optional CENTER_PD
        # arm-centering term: -(s_kp*(t1 - t1@SWING_UP entry) + s_kd*t1d)
        self.e_offset = load_hpp_expr(sm_hpp, "SWINGUP_ENERGY_OFFSET", arm2)
        self.swing_pd = load_hpp_token(sm_hpp, "SWING_CONTROLLER").endswith("CENTER_PD")
        self.s_kp, self.s_kd = sm["s_kp"], sm["s_kd"]
        # LQR: subtract t1 at the catch only if CENTER_AT_CATCH, else regulate t1 to 0.
        # Informational only: the analysis detects this per BALANCE block (lqr_centered),
        # since older logs were recorded with a different setting.
        self.center_at_catch = load_hpp_token(sm_hpp, "CENTER_AT_CATCH") == "true"
        print(f"Swing-up: J2zz_hat={self.J2zz}, m2={self.m2}, l2={self.l2}, "
              f"SWINGUP_GAIN={self.swingup_gain}, TAU_MAX={self.tau_max}, "
              f"E_offset={self.e_offset:.5f} J, CENTER_PD={self.swing_pd} "
              f"(kp={self.s_kp}, kd={self.s_kd}), CENTER_AT_CATCH={self.center_at_catch}")

        self._center_cache = {}  # (log_name, i_catch) -> LQR centered at catch?
        self.logs = {}  # log_name -> dict of np arrays
        self.runs = {kind: [] for kind in RUN_KINDS}

        for d in self.log_dirs:
            self.add_log_dir(d)

    # ------------------------------------------------------------------ loading
    def add_log_dir(self, log_dir):
        log_dir = Path(log_dir)
        pkl_files = sorted(log_dir.glob("*.pkl"))
        if not pkl_files:
            print(f"[warn] no .pkl logs in {log_dir}")
        for p in pkl_files:
            self.add_log(p, f"{log_dir.name}/{p.stem}")

    def add_log(self, pkl_path, log_name):
        with open(pkl_path, "rb") as f:
            raw = pickle.load(f)
        log = {k: np.asarray(v) for k, v in raw.items()}
        if "sm_state" not in log:
            print(f"[warn] {log_name} has no sm_state, skipping")
            return
        # Relative time in seconds (log time is Teensy ms)
        log["t"] = (log["time"] - log["time"][0]) / 1000.0
        self.logs[log_name] = log
        print(f"Loaded {log_name}: {len(log['t'])} samples, {log['t'][-1]:.1f} s")
        self._print_dt_stats(log["time"])

    @staticmethod
    def _print_dt_stats(time_ms, gap_ms=10):
        dt = np.diff(time_ms.astype(np.int64))
        print(f"    dt (ms): mean {dt.mean():.4f}, median {np.median(dt):.0f}, "
              f"min {dt.min()}, max {dt.max()} | "
              f"{np.sum(dt == 0)} repeats (dt=0), {np.sum(dt > gap_ms)} gaps > {gap_ms} ms")

    # ------------------------------------------------------------------ parsing
    @staticmethod
    def _state_blocks(sm_state):
        """Contiguous blocks of constant state: list of (state, start, end_exclusive)."""
        change = np.flatnonzero(np.diff(sm_state)) + 1
        starts = np.r_[0, change]
        ends = np.r_[change, len(sm_state)]
        return [(int(sm_state[s]), int(s), int(e)) for s, e in zip(starts, ends)]

    def parse_runs(self):
        self.runs = {kind: [] for kind in RUN_KINDS}
        skipped = {kind: 0 for kind in RUN_KINDS}

        for log_name, log in self.logs.items():
            blocks = self._state_blocks(log["sm_state"])
            states = [b[0] for b in blocks]

            # Block indices where a SWING_UP block is entered from IDLE
            start_blocks = [k for k in range(1, len(blocks))
                            if states[k] == State.SWING_UP and states[k - 1] == State.IDLE]

            for n, k0 in enumerate(start_blocks):
                # ---- full: up to the next IDLE->SWING_UP
                if n + 1 < len(start_blocks):
                    k1 = start_blocks[n + 1]
                    if states[k0:k1] == FULL_SEQ:
                        segs = blocks[k0:k1]
                        self.runs["full"].append(
                            Run(log_name, "full", segs[0][1], segs[-1][2], list(segs)))
                    else:
                        skipped["full"] += 1
                # (last start in a log has no closing transition -> not a full run)

                # ---- swing_bal: SWING_UP, BALANCE, then a RESET block
                k1 = k0 + len(SWING_BAL_SEQ)
                if (states[k0:k1] == SWING_BAL_SEQ and k1 < len(blocks)
                        and states[k1] == State.RESET):
                    segs = blocks[k0:k1]
                    self.runs["swing_bal"].append(
                        Run(log_name, "swing_bal", segs[0][1], segs[-1][2], list(segs)))
                else:
                    skipped["swing_bal"] += 1

        for kind, runs in self.runs.items():
            for i, r in enumerate(runs):
                r.run_id = i
            print(f"Parsed {len(runs)} '{kind}' runs ({skipped[kind]} skipped)")

        self.runs["log"] = self.whole_log_runs()
        self.parse_disturbances()

    def whole_log_runs(self):
        """Each whole log file (every state, start to end) as one Run of kind 'log'.
        Needs no transitions, so it covers logs that start mid-SWING_UP or end
        without a RESET."""
        return [Run(name, "log", 0, len(log["t"]), self._state_blocks(log["sm_state"]), i)
                for i, (name, log) in enumerate(self.logs.items())]

    def parse_disturbances(self, name_filter="dist"):
        """
        Disturbance recoveries inside BALANCE, for logs whose name contains name_filter.
        An event starts at the first sample that leaves the quiet band
        (|t2| > DIST_TRIG_ANGLE or |t2d| > DIST_TRIG_VEL) after at least DIST_QUIET_S
        inside it, so the catch transient and rebounds within a recovery don't count,
        and only if |t2d| then spikes past DIST_MIN_SPIKE_VEL within DIST_SPIKE_WINDOW_S
        (an impulsive hit, not slow drift out of the band).
        Each event is stored as a Run (kind "dist") in self.runs["dist"], with info:
          i_limit     next event's start, or the end of the BALANCE block
          push_peak   peak deflection in the push direction, before the controller
                      turns it around (push_peak below) [rad, > 0]
          peak_angle  max deflection from the event to i_limit, recovery included [rad]
          settle_s    time from the event until |t2| < DIST_SETTLE_ANGLE and
                      |t2d| < DIST_SETTLE_VEL hold for DIST_SETTLE_HOLD_S (None if never)
          fell        BALANCE ended (FELL -> IDLE) without settling after this event
        """
        runs = []
        for log_name, log in self.logs.items():
            if name_filter not in log_name:
                continue
            t, p, v, sm = log["t"], log["pend_pos"], log["pend_vel"], log["sm_state"]
            for state, a, b in self._state_blocks(sm):
                if state != State.BALANCE:
                    continue
                out = np.flatnonzero((np.abs(p[a:b]) > DIST_TRIG_ANGLE)
                                     | (np.abs(v[a:b]) > DIST_TRIG_VEL)) + a
                events = []
                for k, i in enumerate(out):
                    if k > 0 and out[k - 1] == i - 1:
                        continue  # not the first sample of an excursion
                    quiet_start = out[k - 1] + 1 if k > 0 else a
                    if t[i] - t[quiet_start] < DIST_QUIET_S:
                        continue
                    j_end = int(np.searchsorted(t, t[i] + DIST_SPIKE_WINDOW_S, side="right"))
                    if np.abs(v[i:min(j_end, b)]).max() >= DIST_MIN_SPIKE_VEL:
                        events.append(int(i))
                ended_by_fall = b < len(sm) and sm[b] == State.IDLE
                for j, e in enumerate(events):
                    lim = events[j + 1] if j + 1 < len(events) else b
                    ok = (np.abs(p[e:lim]) < DIST_SETTLE_ANGLE) & (np.abs(v[e:lim]) < DIST_SETTLE_VEL)
                    settle_s = None
                    # first index where `ok` holds continuously for DIST_SETTLE_HOLD_S
                    starts = np.flatnonzero(ok & ~np.r_[False, ok[:-1]])
                    ends = np.flatnonzero(ok & ~np.r_[ok[1:], False])
                    for s0, s1 in zip(starts, ends):
                        if t[e + s1] - t[e + s0] >= DIST_SETTLE_HOLD_S:
                            settle_s = float(t[e + s0] - t[e])
                            break
                    info = dict(i_limit=int(lim),
                                push_peak=self.push_peak(log, e, lim),
                                peak_angle=float(np.abs(self.raw_pend(log)[e:lim]).max()),
                                settle_s=settle_s,
                                fell=bool(ended_by_fall and j == len(events) - 1
                                          and settle_s is None))
                    runs.append(Run(log_name, "dist", a, b, [(int(state), a, b)],
                                    i_event=e, i_catch=a, info=info))
        for i, r in enumerate(runs):
            r.run_id = i
        self.runs["dist"] = runs
        if runs:
            print(f"Parsed {len(runs)} 'dist' disturbance recoveries:")
            for r in runs:
                inf = r.info
                rec = "FELL" if inf["fell"] else (
                    f"settled {inf['settle_s']:.3f} s" if inf["settle_s"] is not None
                    else "not settled before next event")
                a, u = self.ang_scale, self.ang_unit
                print(f"  #{r.run_id:2d} t={self.logs[r.log_name]['t'][r.i_event]:7.2f} s  "
                      f"push peak {a * inf['push_peak']:.3g} {u}, "
                      f"overall peak {a * inf['peak_angle']:.3g} {u}, {rec}")

    @staticmethod
    def raw_pend(log):
        """Raw pendulum encoder angle from upright [rad]: wrap(t2_meas - pi) (0 = hanging raw)."""
        return (log["t2_meas"] - np.pi + np.pi) % (2 * np.pi) - np.pi

    def push_peak(self, log, e, lim, pre_s=0.03):
        """
        Peak deflection in the push direction [rad, > 0], from the raw encoder
        (no derivatives, no KF). Measured against the pre-hit angle (mean over the
        pre_s before the event). The push direction is the sign of the first sample
        more than 2 deg away from it. The push peak is the largest deflection that
        way inside that first lobe, i.e. before the angle comes back through the
        pre-hit value. Reported as the absolute angle from upright at that sample.
        """
        th, t = self.raw_pend(log), log["t"]
        a = int(np.searchsorted(t, t[e] - pre_s))
        ref = th[a:e].mean() if e > a else th[e]
        dev = th[e:lim] - ref
        far = np.flatnonzero(np.abs(dev) > np.deg2rad(2.0))
        k0 = int(far[0]) if len(far) else int(np.argmax(np.abs(dev)))
        sgn = np.sign(dev[k0])
        back = np.flatnonzero(sgn * dev[k0:] < 0)  # first return through the pre-hit angle
        k1 = k0 + (int(back[0]) if len(back) else len(dev) - k0)
        k = k0 + int(np.argmax(sgn * dev[k0:k1]))
        return float(abs(th[e + k]))

    def get_run_data(self, run):
        """Slice every log array to the run. Adds 't_run' (s, zero at run start)."""
        log = self.logs[run.log_name]
        data = {k: v[run.i0:run.i1] for k, v in log.items()}
        data["t_run"] = data["t"] - data["t"][0]
        return data

    def catch_window(self, run, t_after=2.0, t_before=None, from_catch=False,
                     with_t_start=False):
        """
        Log index window [i0, i1) around the SWING_UP->BALANCE catch.
          i0 = default: first sample after the LAST +/-pi wrap of pend_pos in SWING_UP
               (falls back to the SWING_UP start if it never wrapped)
               t_before given: the last sample at or before t_before seconds
               before the SWING_UP start (reaches back into the preceding IDLE;
               clipped to the log start). If that start time falls inside the
               ~150 ms motor-start logging gap, i0 is the last sample before the
               gap, whose values hold until the next sample.
               from_catch: the catch itself (no swing-up shown; overrides t_before)
          i1 = t_after seconds after the catch, clipped to the run end
        Returns (i0, i_catch, i1), or None if the run has no SWING_UP->BALANCE.
        with_t_start: also return t_start, the log time the window should start
        at (t_before s before SWING_UP exactly, else t[i0]): (i0, i_catch, i1, t_start).
        """
        segs = run.segments
        k = next((k for k in range(1, len(segs))
                  if segs[k][0] == State.BALANCE and segs[k - 1][0] == State.SWING_UP), None)
        if k is None:
            return None
        log = self.logs[run.log_name]
        su_start, i_catch = segs[k - 1][1], segs[k][1]

        t = log["t"]
        if from_catch:
            i0 = i_catch
        elif t_before is not None:
            # last sample at or before the start time (holds through a logging gap)
            i0 = max(int(np.searchsorted(t, t[su_start] - t_before, side="right")) - 1, 0)
            i0 = min(i0, su_start)
        else:
            # A wrap is a jump of more than pi between consecutive samples
            pend = log["pend_pos"][su_start:i_catch]
            wraps = np.flatnonzero(np.abs(np.diff(pend)) > np.pi)
            i0 = su_start + wraps[-1] + 1 if len(wraps) else su_start

        i1 = int(np.searchsorted(t, t[i_catch] + t_after, side="right"))
        i1 = min(i1, run.i1)
        if with_t_start:
            t_start = (max(t[su_start] - t_before, t[i0])
                       if (t_before is not None and not from_catch) else t[i0])
            return i0, i_catch, i1, t_start
        return i0, i_catch, i1

    # ----------------------------------------------------------------- plotting
    def _window_blocks(self, run, i0, i1):
        """(state, start, end) blocks of the LOG's sm_state over [i0, i1), log indices.
        Unlike run.segments, this covers samples outside the run (e.g. a pre-roll)."""
        blocks = self._state_blocks(self.logs[run.log_name]["sm_state"][i0:i1])
        return [(st, i0 + a, i0 + b) for st, a, b in blocks]

    def _shade_states(self, ax, run, t0, i0=None, i1=None):
        """Shade each state's span. Over [i0, i1) of the log if given, else the run."""
        log_t = self.logs[run.log_name]["t"]
        blocks = run.segments if i0 is None else self._window_blocks(run, i0, i1)
        for state, s, e in blocks:
            ax.axvspan(log_t[s] - t0, log_t[e - 1] - t0,
                       color=STATE_COLORS.get(State(state), "white"), alpha=0.12, lw=0)

    def _plot_pend_angle(self, ax, t, pend_pos, unwrap=False, anchor=None):
        """
        Pendulum angle with reference lines. unwrap=False: wrapped pend_pos with the
        upright line at 0. unwrap=True: np.unwrap (continuous from where the window
        starts) with upright (2pi*k) and hanging (pi + 2pi*k) lines; the nearest
        upright is always shown.
        anchor (index into pend_pos, with unwrap=True): shift the unwrapped trace by
        whole turns so it is nearest 0 at that sample (e.g. the catch); then only the
        upright line at 0 and the hanging lines within the data range are drawn.
        Computed in rad, drawn in display units (self.ang_scale).
        """
        a = self.ang_scale
        if not unwrap:
            ax.plot(t, a * pend_pos, color="tab:blue", lw=1, label=r"$\theta_2$")
            ax.axhline(0.0, color="k", ls="--", lw=1, label="upright")
            return
        y = np.unwrap(pend_pos)
        if anchor is not None:
            y = y - 2 * np.pi * np.round(y[anchor] / (2 * np.pi))
            ax.plot(t, a * y, color="tab:blue", lw=1, label=r"$\theta_2$")
            ax.axhline(0.0, color="k", ls="--", lw=1, label="upright")
            lo, hi = y.min(), y.max()
            lbl = "hanging"
            for k in range(int(np.floor(lo / (2 * np.pi))) - 1, int(np.ceil(hi / (2 * np.pi))) + 1):
                down = np.pi + 2 * np.pi * k
                if lo - 0.2 <= down <= hi + 0.2:
                    ax.axhline(a * down, color="gray", ls=":", lw=1, label=lbl)
                    lbl = None
            return
        ax.plot(t, a * y, color="tab:blue", lw=1, label=r"$\theta_2$")
        lo, hi = y.min(), y.max()
        up_lbl, down_lbl = "upright", "hanging"
        for k in range(int(np.floor(lo / (2 * np.pi))) - 1, int(np.ceil(hi / (2 * np.pi))) + 2):
            up, down = 2 * np.pi * k, np.pi + 2 * np.pi * k
            if lo - np.pi <= up <= hi + np.pi:
                ax.axhline(a * up, color="k", ls="--", lw=1, label=up_lbl)
                up_lbl = None
            if lo - np.pi <= down <= hi + np.pi:
                ax.axhline(a * down, color="gray", ls=":", lw=1, label=down_lbl)
                down_lbl = None

    def _plot_window(self, run, i0, i1, t_ref, title, xlabel, vline=None, show_vel=False,
                     unwrap=False, anchor=None, show_motor=False):
        """Pendulum angle on top, (optionally pendulum velocity, motor position),
        motor torques on bottom, for log samples [i0, i1).
        Time axis is log time minus t_ref. vline: optional time (same axis) to mark."""
        log = self.logs[run.log_name]
        sl = slice(i0, i1)
        t = log["t"][sl] - t_ref

        n_ax = 2 + show_vel + show_motor
        fig, axes = plt.subplots(n_ax, 1, figsize=(13, min(7, 2.33 * n_ax)), sharex=True)
        fig.suptitle(title)

        # Pendulum position
        ax = axes[0]
        self._shade_states(ax, run, t_ref, i0, i1)
        self._plot_pend_angle(ax, t, log["pend_pos"][sl], unwrap,
                              None if anchor is None else anchor - i0)
        ax.set_ylabel(f"Pendulum angle ({self.ang_unit})")

        # Pendulum velocity
        if show_vel:
            ax = axes[1]
            self._shade_states(ax, run, t_ref, i0, i1)
            ax.plot(t, self.ang_scale * log["pend_vel"][sl], color="tab:purple", lw=1,
                    label="pend_vel (est)")
            ax.axhline(0.0, color="k", ls="--", lw=1)
            ax.set_ylabel(f"Pendulum vel ({self.ang_unit}/s)")

        # Motor position
        if show_motor:
            ax = axes[-2]
            self._shade_states(ax, run, t_ref, i0, i1)
            ax.plot(t, self.ang_scale * log["pos"][sl], color="tab:blue", lw=1, label="pos (est)")
            ax.axhline(0.0, color="k", ls="--", lw=1, label="0")
            ax.set_ylabel(f"Motor pos ({self.ang_unit})")
            # Fit y to SWING_UP/BALANCE, so motion after a fall doesn't squash it
            act = np.isin(log["sm_state"][sl], (State.SWING_UP, State.BALANCE))
            if act.any():
                y = self.ang_scale * log["pos"][sl][act]
                pad = 0.08 * (y.max() - y.min() or 1.0)
                ax.set_ylim(min(y.min(), 0.0) - pad, max(y.max(), 0.0) + pad)

        # Motor torque
        ax = axes[-1]
        self._shade_states(ax, run, t_ref, i0, i1)
        ax.plot(t, log["cmd"][sl], color="k", lw=1, label="cmd (SM commanded)")
        ax.plot(t, log["tau_set"][sl], color="tab:orange", lw=1, label="tau_set (ODrive setpoint)")
        ax.plot(t, log["tau_act"][sl], color="tab:red", lw=0.8, alpha=0.7, label="tau_act (measured)")
        ax.set_ylabel("Motor torque (Nm)")
        ax.set_xlabel(xlabel)

        for ax in axes:
            if vline is not None:
                ax.axvline(vline, color="tab:green", ls=":", lw=1.5)
            ax.set_xlim(t[0], t[-1])  # shading spans whole segments; clip to window
            ax.grid(True, alpha=0.3)
            ax.legend(loc="upper right")

        # States covered by the window, small text at the top
        state_names = [State(s).name for s, _, _ in self._window_blocks(run, i0, i1)]
        axes[0].set_title(" -> ".join(state_names), fontsize=9)

        fig.tight_layout()
        return fig

    def plot_run(self, run):
        log_t = self.logs[run.log_name]["t"]
        t0 = log_t[run.i0]
        title = (f"{run.kind} run #{run.run_id}  |  {run.log_name}  |  "
                 f"log t = {t0:.1f} s, duration {log_t[run.i1 - 1] - t0:.2f} s")
        return self._plot_window(run, run.i0, run.i1, t0, title, "Time from run start (s)",
                                 show_motor=True)

    def plot_catch(self, run, t_after=2.0, t_before=None, from_catch=False):
        win = self.catch_window(run, t_after, t_before, from_catch)
        if win is None:
            print(f"  {run.kind} run #{run.run_id}: no SWING_UP->BALANCE, skipping")
            return None
        i0, i_catch, i1 = win
        log_t = self.logs[run.log_name]["t"]
        t_c = log_t[i_catch]
        if from_catch:
            start = "window starts at catch"
        elif t_before is not None:
            start = f"window starts {t_before:g} s before SWING_UP"
        else:
            start = f"last wrap {t_c - log_t[i0]:.3f} s before catch"
        title = (f"Catch: {run.kind} run #{run.run_id}  |  {run.log_name}  |  "
                 f"catch at log t = {t_c:.1f} s, {start}")
        return self._plot_window(run, i0, i1, t_c, title, "Time from catch (s)", vline=0.0,
                                 unwrap=t_before is not None and not from_catch,
                                 anchor=i_catch,
                                 show_vel=True)

    def lqr_terms(self, run, i0, i1, i_catch):
        """
        Per-term LQR torque -K[i]*x[i] over log samples [i0, i1), matching
        FurataStateMachine::_lqrTorque. If CENTER_AT_CATCH, t1_center is x_hat[0]
        at BALANCE entry, i.e. `pos` at the first BALANCE sample (i_catch);
        otherwise t1 is regulated to 0 (start-up position). Terms are NaN outside
        BALANCE, where the LQR isn't running.
        Returns (terms [4, N], sum [N]).
        """
        log = self.logs[run.log_name]
        sl = slice(i0, i1)
        x = np.vstack([log[k][sl] for k in LQR_STATE_KEYS])
        x[0] = x[0] - self.t1_target(run, i_catch)
        terms = -self.K[:, None] * x
        terms[:, log["sm_state"][sl] != State.BALANCE] = np.nan
        return terms, terms.sum(axis=0)

    def lqr_centered(self, run, i_catch, n_check=2000):
        """
        Whether the LQR in this BALANCE block subtracted t1 at the catch
        (CENTER_AT_CATCH). Decided from the log itself: whichever choice reproduces
        the logged cmd better over the block's first n_check samples. That way logs
        recorded under either firmware setting are analyzed correctly. Cached.
        """
        key = (run.log_name, i_catch)
        if key not in self._center_cache:
            log = self.logs[run.log_name]
            sm = log["sm_state"][i_catch:i_catch + n_check]
            n = int(np.argmax(sm != State.BALANCE)) if np.any(sm != State.BALANCE) else len(sm)
            sl = slice(i_catch, i_catch + max(n, 1))
            x = np.vstack([log[k][sl] for k in LQR_STATE_KEYS])
            err = []
            for t1c in (0.0, log["pos"][i_catch]):
                x0 = x.copy()
                x0[0] -= t1c
                u = np.clip(-(self.K[:, None] * x0).sum(axis=0), -self.tau_max, self.tau_max)
                err.append(np.mean(np.abs(u - log["cmd"][sl])))
            self._center_cache[key] = bool(err[1] < err[0])
        return self._center_cache[key]

    def t1_target(self, run, i_catch):
        """What the LQR regulates t1 to: pos at the catch (if centered), or 0."""
        return self.logs[run.log_name]["pos"][i_catch] if self.lqr_centered(run, i_catch) else 0.0

    def plot_catch_terms(self, run, t_after=2.0, t_before=None, from_catch=False):
        """2x3 catch plot. Columns: pendulum (angle, vel), motor (pos, vel),
        control (LQR terms, torques). Top row positions/terms, bottom row
        velocities/torques."""
        win = self.catch_window(run, t_after, t_before, from_catch)
        if win is None:
            print(f"  {run.kind} run #{run.run_id}: no SWING_UP->BALANCE, skipping")
            return None
        i0, i_catch, i1 = win
        t_c = self.logs[run.log_name]["t"][i_catch]
        title = (f"Catch control terms: {run.kind} run #{run.run_id}  |  {run.log_name}  |  "
                 f"catch at log t = {t_c:.1f} s")
        return self._plot_terms(run, i0, i1, i_catch, i_catch, title, "Time from catch (s)",
                                unwrap=t_before is not None and not from_catch)

    def _plot_terms(self, run, i0, i1, i_ref, i_catch, title, xlabel, unwrap=False,
                    extra_vlines=(), motor_line_at_zero=False):
        """
        2x3 control-term layout over log samples [i0, i1), time zero at i_ref.
        Columns: pendulum (angle, vel), motor (pos, vel), control (LQR terms, torques).
        i_catch: start of the BALANCE block (LQR t1 target if CENTER_AT_CATCH).
        extra_vlines: (time, color, label) markers drawn on every axis.
        motor_line_at_zero: draw the motor-pos reference at 0 instead of the LQR t1
        target (display only; the LQR terms still use the real target).
        """
        log = self.logs[run.log_name]
        sl = slice(i0, i1)
        t_c = log["t"][i_ref]
        t = log["t"][sl] - t_c
        terms, lqr_sum = self.lqr_terms(run, i0, i1, i_catch)

        # Sanity check: clamped LQR sum vs logged (clamped) cmd during BALANCE
        bal = ~np.isnan(lqr_sum)
        resid = np.abs(np.clip(lqr_sum[bal], -self.tau_max, self.tau_max) - log["cmd"][sl][bal])
        sat = np.mean(np.abs(lqr_sum[bal]) > self.tau_max)
        print(f"  |clamped LQR sum - cmd| in BALANCE: max {resid.max():.2e}, mean {resid.mean():.2e} Nm"
              f" | saturated {100 * sat:.1f}% of samples")

        t1_center = self.t1_target(run, i_catch)

        fig, axes = plt.subplots(2, 3, figsize=(16, 7), sharex=True)
        fig.suptitle(title)

        # Column 0: pendulum state
        ax = axes[0, 0]
        anchor = i_ref - i0 if i0 <= i_ref < i1 else None
        self._plot_pend_angle(ax, t, log["pend_pos"][sl], unwrap=unwrap, anchor=anchor)
        ax.set_ylabel(f"Pendulum angle ({self.ang_unit})")

        ax = axes[1, 0]
        ax.plot(t, self.ang_scale * log["pend_vel"][sl], color="tab:purple", lw=1,
                label="pend_vel (est)")
        ax.axhline(0.0, color="k", ls="--", lw=1, label="0")
        ax.set_ylabel(f"Pendulum vel ({self.ang_unit}/s)")

        # Column 1: motor state
        ax = axes[0, 1]
        a = self.ang_scale
        ax.plot(t, a * log["pos"][sl], color="tab:blue", lw=1, label="pos (est)")
        if motor_line_at_zero:
            ax.axhline(0.0, color="k", ls="--", lw=1, label="0")
        else:
            ax.axhline(a * t1_center, color="k", ls="--", lw=1,
                       label=f"LQR t1 target ({a * t1_center:.3g} {self.ang_unit})")
        ax.set_ylabel(f"Motor pos ({self.ang_unit})")

        ax = axes[1, 1]
        ax.plot(t, a * log["vel"][sl], color="tab:purple", lw=1, label="vel (est)")
        ax.axhline(0.0, color="k", ls="--", lw=1, label="0")
        ax.set_ylabel(f"Motor vel ({self.ang_unit}/s)")

        # Column 2 top: each LQR term (already includes the minus sign)
        ax = axes[0, 2]
        labels = list(LQR_TERM_LABELS)
        if not self.lqr_centered(run, i_catch):
            labels[0] = LQR_TERM_LABEL_UNCENTERED
        for term, lbl, c, k in zip(terms, labels, LQR_TERM_COLORS, self.K):
            ax.plot(t, term, color=c, lw=1, label=f"{lbl}  (K={k:+.3f})")
        ax.plot(t, lqr_sum, color="k", lw=1.2, ls="--", label="sum")
        ax.axhline(0.0, color="gray", lw=0.8)
        ax.set_ylabel("LQR term torque (Nm)")

        # Column 2 bottom: torques
        ax = axes[1, 2]
        ax.plot(t, log["cmd"][sl], color="k", lw=1, label="cmd (SM, clamped)")
        ax.plot(t, log["tau_set"][sl], color="tab:orange", lw=1, label="tau_set (ODrive setpoint)")
        ax.plot(t, log["tau_act"][sl], color="tab:red", lw=0.8, alpha=0.7, label="tau_act (measured)")
        ax.set_ylabel("Motor torque (Nm)")

        for ax in axes.flat:
            self._shade_states(ax, run, t_c, i0, i1)
            ax.axvline(0.0, color="tab:green", ls=":", lw=1.5)
            for tv, col, lbl in extra_vlines:
                ax.axvline(tv, color=col, ls="--", lw=1.2, label=lbl)
            ax.set_xlim(t[0], t[-1])
            ax.grid(True, alpha=0.3)
            ax.legend(loc="upper right", fontsize=7)
        for ax in axes[1]:
            ax.set_xlabel(xlabel)

        fig.tight_layout()
        return fig

    def swingup_window(self, run):
        """(i0, i1) log indices of the run's first SWING_UP block, or None."""
        seg = next((s for s in run.segments if s[0] == State.SWING_UP), None)
        return None if seg is None else (seg[1], seg[2])

    def swingup_terms(self, t2, t2d, t1_rel, t1d):
        """
        Pieces of FurataStateMachine::_swingUpTorque (Astrom-Furuta energy pumping):
          KE   = 0.5*J2zz_hat*t2d^2
          PE   = m2*g*l2*(cos(t2) - 1)     (0 upright, -2*m2*g*l2 hanging)
          E    = KE + PE                   (target E_offset)
          pump = -SWINGUP_GAIN * (E - E_offset) * t2d*cos(t2)
          pd   = -(s_kp*t1_rel + s_kd*t1d)  if CENTER_PD, else 0
          tau  = pump + pd                  (then clamped to TAU_MAX)
        t2 is pend_pos (0 = upright); cos is 2pi-periodic, so wrapped or not doesn't matter.
        t1_rel is pos minus pos at SWING_UP entry (the firmware's _x0[0]).
        """
        c = np.cos(t2)
        ke = 0.5 * self.J2zz * t2d**2
        pe = self.m2 * G * self.l2 * (c - 1.0)
        e = ke + pe
        cv = c * t2d
        pump = -self.swingup_gain * (e - self.e_offset) * cv
        pd = -(self.s_kp * t1_rel + self.s_kd * t1d) if self.swing_pd else np.zeros_like(t2)
        return dict(ke=ke, pe=pe, e=e, cos=c, cos_vel=cv, pump=pump, pd=pd, law=pump + pd)

    def plot_swingup(self, run):
        """
        2x2 over the whole SWING_UP region:
          left  : unwrapped pendulum angle (continuous from its starting value), velocity
          right : energy-pumping terms (KE, PE, E | cos, cos*t2d), torques
        """
        win = self.swingup_window(run)
        if win is None:
            print(f"  {run.kind} run #{run.run_id}: no SWING_UP, skipping")
            return None
        i0, i1 = win
        log = self.logs[run.log_name]
        sl = slice(i0, i1)
        t0 = log["t"][i0]
        t = log["t"][sl] - t0

        t2d = log["pend_vel"][sl]
        sw = self.swingup_terms(log["pend_pos"][sl], t2d,
                                log["pos"][sl] - log["pos"][i0], log["vel"][sl])

        # Sanity check: recomputed (clamped) law vs logged cmd
        law_c = np.clip(sw["law"], -self.tau_max, self.tau_max)
        resid = np.abs(law_c - log["cmd"][sl])
        sat = np.mean(np.abs(sw["law"]) > self.tau_max)
        print(f"  |clamped law - cmd| in SWING_UP: max {resid.max():.2e}, mean {resid.mean():.2e} Nm"
              f" | saturated {100 * sat:.1f}% of samples")

        fig = plt.figure(figsize=(16, 7))
        gs = fig.add_gridspec(2, 2)
        gs_tr = gs[0, 1].subgridspec(2, 1, hspace=0.08)
        ax_pos = fig.add_subplot(gs[0, 0])
        ax_vel = fig.add_subplot(gs[1, 0], sharex=ax_pos)
        ax_en = fig.add_subplot(gs_tr[0], sharex=ax_pos)
        ax_cos = fig.add_subplot(gs_tr[1], sharex=ax_pos)
        ax_tau = fig.add_subplot(gs[1, 1], sharex=ax_pos)
        fig.suptitle(f"Swing-up: {run.kind} run #{run.run_id}  |  {run.log_name}  |  "
                     f"log t = {t0:.1f} s, duration {t[-1]:.2f} s, "
                     f"{100 * sat:.0f}% saturated at TAU_MAX={self.tau_max}")

        # Left top: unwrapped pendulum angle, with upright (2pi*k) and hanging (pi+2pi*k) refs
        ax = ax_pos
        self._plot_pend_angle(ax, t, log["pend_pos"][sl], unwrap=True)
        ax.set_ylabel(f"Pendulum angle ({self.ang_unit})")

        ax = ax_vel
        ax.plot(t, self.ang_scale * t2d, color="tab:purple", lw=1, label="pend_vel (est)")
        ax.axhline(0.0, color="k", ls="--", lw=1, label="0")
        ax.set_ylabel(f"Pendulum vel ({self.ang_unit}/s)")

        # Right top (upper): energies
        ax = ax_en
        ax.plot(t, sw["ke"], color="tab:red", lw=1, label="KE = ½J·t2d²")
        ax.plot(t, sw["pe"], color="tab:blue", lw=1, label="PE = mgl(cos t2 − 1)")
        ax.plot(t, sw["e"], color="k", lw=1.2, ls="--", label="E = KE + PE")
        ax.axhline(self.e_offset, color="tab:green", lw=1, label=f"E target ({self.e_offset:.4f})")
        ax.set_ylabel("Energy (J)")
        ax.tick_params(labelbottom=False)

        # Right top (lower): cos(t2) on left axis, cos(t2)*t2d on right axis
        ax = ax_cos
        ax.plot(t, sw["cos"], color="tab:olive", lw=1, label="cos(t2)")
        ax.set_ylabel("cos(t2)")
        ax.set_ylim(-1.1, 1.1)
        ax_cv = ax.twinx()
        ax_cv.plot(t, self.ang_scale * sw["cos_vel"], color="tab:cyan", lw=1, label="cos(t2)·t2d")
        ax_cv.axhline(0.0, color="gray", lw=0.8)
        ax_cv.set_ylabel(f"cos(t2)·t2d ({self.ang_unit}/s)")
        h1, l1 = ax.get_legend_handles_labels()
        h2, l2 = ax_cv.get_legend_handles_labels()
        ax.legend(h1 + h2, l1 + l2, loc="upper right", fontsize=7)
        ax.tick_params(labelbottom=False)

        # Right bottom: torques
        ax = ax_tau
        ax.plot(t, log["cmd"][sl], color="k", lw=1, label="cmd (SM, clamped)")
        ax.plot(t, sw["pump"], color="tab:green", lw=0.8, ls="--", label="energy pump term")
        if self.swing_pd:
            ax.plot(t, sw["pd"], color="tab:purple", lw=0.8, ls="--", label="CENTER_PD term")
        ax.plot(t, log["tau_set"][sl], color="tab:orange", lw=1, label="tau_set (ODrive setpoint)")
        ax.plot(t, log["tau_act"][sl], color="tab:red", lw=0.8, alpha=0.7, label="tau_act (measured)")
        for s in (-1, 1):
            ax.axhline(s * self.tau_max, color="gray", ls=":", lw=1)
        ax.set_ylabel("Motor torque (Nm)")

        for ax in (ax_pos, ax_vel, ax_en, ax_cos, ax_tau):
            ax.set_xlim(t[0], t[-1])
            ax.grid(True, alpha=0.3)
            if ax is not ax_cos:
                ax.legend(loc="upper right", fontsize=7)
        for ax in (ax_vel, ax_tau):
            ax.set_xlabel("Time from SWING_UP start (s)")

        fig.tight_layout()
        return fig

    def dist_window(self, run, t_pre=0.2, t_after=2.0):
        """(i0, i1) for a disturbance run: t_pre s before the event (not before the
        catch) to t_after s after it. A long t_after may include the next event(s).
        After a fall it may run past BALANCE into IDLE."""
        t = self.logs[run.log_name]["t"]
        e = run.i_event
        i0 = max(int(np.searchsorted(t, t[e] - t_pre, side="left")), run.i_catch)
        i1 = int(np.searchsorted(t, t[e] + t_after, side="right"))
        return i0, min(i1, len(t))

    def plot_disturbance(self, run, t_pre=0.2, t_after=2.0):
        """2x3 control-term plot of one disturbance recovery, time zero at the event."""
        i0, i1 = self.dist_window(run, t_pre, t_after)
        inf = run.info
        t_e = self.logs[run.log_name]["t"][run.i_event]
        if inf["fell"]:
            rec = "FELL"
        elif inf["settle_s"] is not None:
            rec = f"settled in {inf['settle_s']:.3f} s"
        else:
            rec = "not settled before next event"
        title = (f"Disturbance #{run.run_id}  |  {run.log_name}  |  log t = {t_e:.2f} s  |  "
                 f"push peak {self.ang_scale * inf['push_peak']:.3g} {self.ang_unit}, "
                 f"overall peak {self.ang_scale * inf['peak_angle']:.3g} {self.ang_unit}, {rec}")
        return self._plot_terms(run, i0, i1, run.i_event, run.i_catch, title,
                                "Time from disturbance (s)", motor_line_at_zero=True)

    def plot_disturbances(self, t_pre=0.2, t_after=2.0, seed=0, max_runs=None):
        """Each disturbance recovery (see parse_disturbances), one window at a time."""
        self._plot_each("dist", seed, max_runs,
                        lambda r: self.plot_disturbance(r, t_pre, t_after))

    def recovery_work(self, run):
        """
        Total work the controller does to recover from a disturbance [J]:
          W = integral of |cmd * t1d| dt   (commanded torque x motor velocity)
        from the event until it settles (settle_s), or until the next event / end
        of BALANCE if it never settles (a fall). The absolute value counts work in
        both directions (speeding the arm up and braking it) as effort, rather than
        letting them cancel. Commanded torque, not measured: a controller-effort
        metric, not an exact energy.
        """
        log = self.logs[run.log_name]
        t = log["t"]
        e = run.i_event
        inf = run.info
        end = (int(np.searchsorted(t, t[e] + inf["settle_s"])) if inf["settle_s"] is not None
               else inf["i_limit"])
        p = np.abs(log["cmd"][e:end] * log["vel"][e:end])
        return float(np.sum(0.5 * (p[1:] + p[:-1]) * np.diff(t[e:end])))

    def plot_dist_summary(self):
        """
        All disturbances, caught or fell, by push peak (how far the push tipped
        the pendulum before the controller turned it around; raw encoder):
          left    push peak vs overall peak deflection (recovery included)
          middle  push peak vs settling time (fell: no settling time, marked at the top)
          right   push peak vs controller work to recover (recovery_work)
        The dashed line is the BALANCE fall limit FALL_ANGLE (sm_config.hpp).
        """
        runs = self.runs.get("dist", [])
        if not runs:
            print("No 'dist' disturbances to plot")
            return None
        a, u = self.ang_scale, self.ang_unit
        fall = load_hpp_constants(CONFIG_DIR / "sm_config.hpp").get("FALL_ANGLE")
        push = np.array([a * r.info["push_peak"] for r in runs])
        over = np.array([a * r.info["peak_angle"] for r in runs])
        fell = np.array([bool(r.info["fell"]) for r in runs])
        settle = np.array([np.nan if r.info["settle_s"] is None else r.info["settle_s"]
                           for r in runs])
        ids = np.array([r.run_id for r in runs])
        groups = ((~fell, "tab:green", "o", f"caught ({(~fell).sum()})"),
                  (fell, "tab:red", "X", f"fell ({fell.sum()})"))
        x_max = 1.1 * max(push.max(), a * fall if fall else 0)

        fig, axs = plt.subplots(1, 3, figsize=(16, 5.5), sharex=True)
        # 3. vs controller work to recover
        ax = axs[2]
        work = np.array([1000 * self.recovery_work(r) for r in runs])  # mJ
        for sel, c, m, lab in groups:
            ax.scatter(push[sel], work[sel], color=c, marker=m, s=60, zorder=3, label=lab)
        ax.set_ylim(0, 1.1 * work.max())
        ax.set_ylabel("Controller work to recover (mJ)")
        ax.set_title(r"Push peak vs controller work  $\int |\tau_{cmd}\,\dot\theta_1|\,dt$"
                     "  (to settled, or to the fall)", fontsize=10)
        # 1. vs overall peak
        ax = axs[0]
        for sel, c, m, lab in groups:
            ax.scatter(push[sel], over[sel], color=c, marker=m, s=60, zorder=3, label=lab)
        lim = 1.1 * max(over.max(), x_max)
        ax.plot([0, lim], [0, lim], color="0.6", lw=0.8, ls=":", label="overall = push peak")
        if fall:
            ax.axhline(a * fall, color="k", ls="--", lw=1)
        ax.set_ylim(0, lim)
        ax.set_ylabel(f"Overall peak deflection, recovery included ({u})")
        ax.set_title("Push peak vs overall peak")
        # 2. vs settling time
        ax = axs[1]
        ok = ~np.isnan(settle)
        for sel, c, m, lab in groups:
            ax.scatter(push[sel & ok], settle[sel & ok], color=c, marker=m, s=60, zorder=3,
                       label=lab)
        top = 1.15 * np.nanmax(settle) if ok.any() else 1.0
        for x in push[~ok]:  # fell (or never settled): no settling time
            ax.scatter(x, top, color="tab:red", marker="X", s=60, zorder=3, clip_on=False)
            ax.annotate("fell", (x, top), xytext=(0, -12), textcoords="offset points",
                        ha="center", fontsize=8, color="tab:red")
        ax.set_ylim(0, 1.05 * top)
        ax.set_ylabel(f"Settling time (s):  |t2| < {a * DIST_SETTLE_ANGLE:.3g} {u} and "
                      f"|t2d| < {a * DIST_SETTLE_VEL:.3g} {u}/s for {DIST_SETTLE_HOLD_S:g} s",
                      fontsize=9)
        ax.set_title("Push peak vs settling time")
        for ax in axs:
            if fall:
                ax.axvline(a * fall, color="k", ls="--", lw=1,
                           label=f"fall limit {a * fall:.3g} {u}" if ax is axs[0] else None)
            ax.set_xlim(0, x_max)
            ax.set_xlabel(f"Push peak: deflection in the push direction ({u}, raw encoder)")
            ax.grid(True, alpha=0.3)
        axs[0].legend(loc="lower right", fontsize=8)
        logs = sorted({r.log_name.split("/")[0] for r in runs})
        fig.suptitle(f"Disturbance rejection  |  {', '.join(logs)}", fontsize=11)
        fig.tight_layout()
        return fig

    def plot_logs(self, seed=0, max_runs=None):
        """Each whole log file, same panels as plot_runs (see whole_log_runs)."""
        self.runs["log"] = self.whole_log_runs()
        self._plot_each("log", seed, max_runs, self.plot_run)

    def meas_vs_est(self, run):
        """
        Measured vs KF-estimated positions over the run, in the filter's frame:
          motor:    t1_meas            vs pos
          pendulum: wrap(t2_meas - pi) vs pend_pos   (raw encoder is 0 = hanging;
                    the KF feeds z[1] = t2_meas - pi, see FurataKFBase::update)
        Residual = measured - estimated (wrapped for the pendulum) [rad].
        """
        log = self.logs[run.log_name]
        sl = slice(run.i0, run.i1)
        wrap = lambda a: (a + np.pi) % (2 * np.pi) - np.pi
        t2_m = wrap(log["t2_meas"][sl] - np.pi)
        return {"t1_m": log["t1_meas"][sl], "t1_e": log["pos"][sl],
                "t2_m": t2_m, "t2_e": log["pend_pos"][sl],
                "r1": log["t1_meas"][sl] - log["pos"][sl],
                "r2": wrap(t2_m - log["pend_pos"][sl])}

    def plot_meas(self, run):
        """2x2: estimated vs measured position (top), measured - estimated (bottom);
        pendulum left, motor right. Residual stats (rms, max) per state in the title
        and printout."""
        log = self.logs[run.log_name]
        t0 = log["t"][run.i0]
        t = log["t"][run.i0:run.i1] - t0
        m = self.meas_vs_est(run)
        a, u = self.ang_scale, self.ang_unit
        sm = log["sm_state"][run.i0:run.i1]

        stats = []
        for st in (State.SWING_UP, State.BALANCE):
            k = sm == st
            if k.any():
                stats.append(f"{st.name}: pend rms {a * np.sqrt(np.mean(m['r2'][k] ** 2)):.3g}, "
                             f"motor rms {a * np.sqrt(np.mean(m['r1'][k] ** 2)):.3g} {u}")
        print("  meas - est  " + "  |  ".join(stats))

        fig, axes = plt.subplots(2, 2, figsize=(16, 7), sharex=True)
        fig.suptitle(f"Measured vs estimated: {run.kind} run #{run.run_id}  |  {run.log_name}  |  "
                     f"log t = {t0:.1f} s\n" + "   ".join(stats), fontsize=10)
        for col, (j, name) in enumerate((("2", "Pendulum"), ("1", "Motor"))):
            ax = axes[0, col]
            ax.plot(t, a * m[f"t{j}_m"], color="tab:gray", lw=1.6, alpha=0.7,
                    label=f"t{j}_meas" + (" - π (wrapped)" if j == "2" else ""))
            ax.plot(t, a * m[f"t{j}_e"], color="tab:blue", lw=0.9,
                    label="pend_pos (KF est)" if j == "2" else "pos (KF est)")
            ax.axhline(0.0, color="k", ls="--", lw=0.8)
            ax.set_ylabel(f"{name} angle ({u})")

            ax = axes[1, col]
            ax.plot(t, a * m[f"r{j}"], color="tab:red", lw=0.8, label="meas - est")
            ax.axhline(0.0, color="k", ls="--", lw=0.8)
            ax.set_ylabel(f"{name} meas - est ({u})")
            ax.set_xlabel("Time from run start (s)")
            # Fit y to the bulk: one-sample spikes at logging gaps (state changes)
            # would otherwise squash it. They run off the axis instead.
            lim = 1.3 * a * np.nanpercentile(np.abs(m[f"r{j}"]), 99)
            if lim > 0:
                ax.set_ylim(-lim, lim)

        for ax in axes.flat:
            self._shade_states(ax, run, t0)
            ax.set_xlim(t[0], t[-1])
            ax.grid(True, alpha=0.3)
            ax.legend(loc="upper right", fontsize=8)
        fig.tight_layout()
        return fig

    def plot_meas_all(self, kind="full", seed=0, max_runs=None):
        """Measured vs estimated positions for each run of `kind`."""
        self._plot_each(kind, seed, max_runs, self.plot_meas)

    def _plot_each(self, kind, seed, max_runs, plot_fn):
        """Call plot_fn(run) for runs of `kind` in random (seeded) order, one
        blocking window at a time. seed=None: in order (by log, then time)."""
        runs = self.runs[kind]
        if not runs:
            print(f"No '{kind}' runs to plot (did you call parse_runs()?)")
            return
        order = (np.arange(len(runs)) if seed is None
                 else np.random.default_rng(seed).permutation(len(runs)))
        if max_runs is not None:
            order = order[:max_runs]

        for n, idx in enumerate(order):
            run = runs[idx]
            print(f"[{n + 1}/{len(order)}] {kind} run #{run.run_id} from {run.log_name}")
            if plot_fn(run) is not None:
                plt.show()  # blocks until the window is closed

    def plot_runs(self, kind="full", seed=0, max_runs=None):
        """Whole runs of `kind`, one window at a time, random (seeded) order."""
        self._plot_each(kind, seed, max_runs, self.plot_run)

    def plot_catches(self, kind="swing_bal", t_after=2.0, seed=0, max_runs=None, t_before=None,
                     from_catch=False):
        """Zoom on each SWING_UP->BALANCE catch: from the last pend_pos wrap in
        SWING_UP (or t_before s before SWING_UP starts, or the catch itself if
        from_catch) to t_after seconds (float) after the catch."""
        self._plot_each(kind, seed, max_runs,
                        lambda r: self.plot_catch(r, t_after, t_before, from_catch))

    def plot_catches_terms(self, kind="swing_bal", t_after=2.0, seed=0, max_runs=None,
                           t_before=None, from_catch=False):
        """Same catch window as plot_catches, as a 2x2 LQR control-term breakdown."""
        self._plot_each(kind, seed, max_runs,
                        lambda r: self.plot_catch_terms(r, t_after, t_before, from_catch))

    def plot_swingups(self, kind="swing_bal", seed=0, max_runs=None):
        """Whole SWING_UP region of each run, as a 2x2 energy-pumping breakdown."""
        self._plot_each(kind, seed, max_runs, self.plot_swingup)


if __name__ == "__main__":
    logs_root = Path(__file__).resolve().parent.parent / "logs"

    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("log_dirs", nargs="*",
                        default=[logs_root / "full_control_004"],
                        help="One or more folders of .pkl logs (default: logs/full_control_004)")
    parser.add_argument("--plot", choices=("runs", "log", "catch", "terms", "swingup", "dist", "dist_summary",
                                           "meas", "anim_catch", "anim_dist"),
                        default="runs",
                        help="log = each whole log file, unparsed; "
                             "anim_catch / anim_dist = animated rig replay + plots "
                             "(FurataRigAnimation.py) of each catch (uses --kind) / "
                             "disturbance; "
                             "meas = measured vs KF-estimated positions (uses --kind); "
                             "dist = each disturbance recovery in logs with 'dist' in the name; "
                             "dist_summary = all of them by push peak deflection, caught or not")
    parser.add_argument("--kind", choices=KIND_CHOICES, default="full",
                        help="log = each whole log file, unparsed")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--in-order", action="store_true",
                        help="Plot in time order (by log, then time) instead of seeded random order")
    parser.add_argument("--max-runs", type=int, default=None)
    parser.add_argument("--t-after", type=float, default=2.0,
                        help="Seconds after the catch / disturbance to show (--plot catch / terms / dist)")
    parser.add_argument("--t-pre", type=float, default=0.2,
                        help="Seconds before each disturbance to show (--plot dist)")
    parser.add_argument("--from-catch", action="store_true",
                        help="Start the catch window AT the catch, showing no swing-up "
                             "(overrides --t-before; --plot catch / terms)")
    parser.add_argument("--t-before", type=float, default=None,
                        help="Start the catch window this many seconds BEFORE SWING_UP starts "
                             "(through any logging gap, holding the last value), instead of at "
                             "the last pendulum wrap (--plot catch / terms / anim_catch)")
    parser.add_argument("--rad", action="store_true",
                        help="Show angles in radians instead of degrees")
    parser.add_argument("--speed", type=float, default=0.25,
                        help="Animation playback speed vs real time (anim_*; 0.25 = 4x slow-mo)")
    parser.add_argument("--fps", type=int, default=30, help="Animation frame rate (anim_*)")
    parser.add_argument("--anim-layout", choices=("terms", "plots"), default="terms",
                        help="anim_*: terms = rig top left, torques top right, control terms "
                             "bottom right; plots = rig across the top, torques bottom right")
    parser.add_argument("--save-dir", default=None,
                        help="Save every animation here without showing it (anim_*). "
                             "Otherwise press s in the live window to save to ./anims")
    parser.add_argument("--format", choices=("gif", "mp4"), default="gif",
                        help="Saved animation format (anim_*)")
    parser.add_argument("--dpi", type=int, default=80,
                        help="Saved animation dpi (anim_*); 80 -> 1280x560 px")
    parser.add_argument("--no-swing-pd", action="store_true",
                        help="Recompute swing-up terms WITHOUT the centering PD, whatever "
                             "sm_config.hpp says (older logs, e.g. Dec 20)")
    parser.add_argument("--e-offset", type=float, default=None,
                        help="Swing-up energy target [J] for recomputed terms, instead of "
                             "SWINGUP_ENERGY_OFFSET (older logs, e.g. Dec 20: 0)")
    parser.add_argument("--tau-max", type=float, default=None,
                        help="Torque clamp [Nm] instead of TAU_MAX (older logs, e.g. Dec 20: 0.75)")
    args = parser.parse_args()
    if args.in_order:
        args.seed = None

    pp = FurataPostprocessor(args.log_dirs, deg=not args.rad)
    if args.no_swing_pd:
        pp.swing_pd = False
    if args.e_offset is not None:
        pp.e_offset = args.e_offset
    if args.tau_max is not None:
        pp.tau_max = args.tau_max
    if args.no_swing_pd or args.e_offset is not None or args.tau_max is not None:
        print(f"Config override: CENTER_PD={pp.swing_pd}, E_offset={pp.e_offset:.5f} J, "
              f"TAU_MAX={pp.tau_max} Nm")
    pp.parse_runs()
    if args.plot == "runs":
        pp.plot_runs(kind=args.kind, seed=args.seed, max_runs=args.max_runs)
    elif args.plot == "catch":
        pp.plot_catches(kind=args.kind, t_after=args.t_after, seed=args.seed,
                        max_runs=args.max_runs, t_before=args.t_before,
                        from_catch=args.from_catch)
    elif args.plot == "swingup":
        pp.plot_swingups(kind=args.kind, seed=args.seed, max_runs=args.max_runs)
    elif args.plot in ("anim_catch", "anim_dist"):
        from FurataRigAnimation import RigAnimator
        ra = RigAnimator(pp, speed=args.speed, fps=args.fps, layout=args.anim_layout)
        if args.plot == "anim_catch":
            # Default: start right at SWING_UP, so the whole swing is shown (--t-before adds lead-up)
            t_before = 0.0 if (args.t_before is None and not args.from_catch) else args.t_before
            runs = pp.runs[args.kind]
            spec_fn = lambda r: ra.catch_spec(r, args.t_after, t_before, args.from_catch)
        else:
            runs = pp.runs["dist"]
            spec_fn = lambda r: ra.dist_spec(r, args.t_pre, args.t_after)
        ra.run_all(runs, spec_fn, seed=args.seed, max_runs=args.max_runs,
                   save_dir=args.save_dir, fmt=args.format, dpi=args.dpi)
    elif args.plot == "meas":
        pp.plot_meas_all(kind=args.kind, seed=args.seed, max_runs=args.max_runs)
    elif args.plot == "log":
        pp.plot_logs(seed=args.seed, max_runs=args.max_runs)
    elif args.plot == "dist_summary":
        if pp.plot_dist_summary() is not None:
            plt.show()
    elif args.plot == "dist":
        pp.plot_disturbances(t_pre=args.t_pre, t_after=args.t_after, seed=args.seed,
                             max_runs=args.max_runs)
    else:
        pp.plot_catches_terms(kind=args.kind, t_after=args.t_after, seed=args.seed,
                              max_runs=args.max_runs, t_before=args.t_before,
                              from_catch=args.from_catch)
