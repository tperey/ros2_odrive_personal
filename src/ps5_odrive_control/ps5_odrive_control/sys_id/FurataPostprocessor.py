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
LQR_TERM_LABELS = ("-K0*(t1-t1c)", "-K1*t2", "-K2*t1d", "-K3*t2d")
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


class FurataPostprocessor:

    def __init__(self, log_dirs, lqr_hpp=DEFAULT_LQR_HPP, arm2_hpp=DEFAULT_ARM2_HPP,
                 sm_hpp=DEFAULT_SM_HPP):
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
        # LQR: subtract t1 at the catch only if CENTER_AT_CATCH, else regulate t1 to 0
        self.center_at_catch = load_hpp_token(sm_hpp, "CENTER_AT_CATCH") == "true"
        print(f"Swing-up: J2zz_hat={self.J2zz}, m2={self.m2}, l2={self.l2}, "
              f"SWINGUP_GAIN={self.swingup_gain}, TAU_MAX={self.tau_max}, "
              f"E_offset={self.e_offset:.5f} J, CENTER_PD={self.swing_pd} "
              f"(kp={self.s_kp}, kd={self.s_kd}), CENTER_AT_CATCH={self.center_at_catch}")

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

    def get_run_data(self, run):
        """Slice every log array to the run. Adds 't_run' (s, zero at run start)."""
        log = self.logs[run.log_name]
        data = {k: v[run.i0:run.i1] for k, v in log.items()}
        data["t_run"] = data["t"] - data["t"][0]
        return data

    def catch_window(self, run, t_after=2.0, t_before=None, from_catch=False):
        """
        Log index window [i0, i1) around the SWING_UP->BALANCE catch.
          i0 = default: first sample after the LAST +/-pi wrap of pend_pos in SWING_UP
               (falls back to the SWING_UP start if it never wrapped)
               t_before given: t_before seconds BEFORE the SWING_UP start (reaches
               back into the preceding IDLE; clipped to the log start)
               from_catch: the catch itself (no swing-up shown; overrides t_before)
          i1 = t_after seconds after the catch, clipped to the run end
        Returns (i0, i_catch, i1), or None if the run has no SWING_UP->BALANCE.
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
            i0 = int(np.searchsorted(t, t[su_start] - t_before, side="left"))
        else:
            # A wrap is a jump of more than pi between consecutive samples
            pend = log["pend_pos"][su_start:i_catch]
            wraps = np.flatnonzero(np.abs(np.diff(pend)) > np.pi)
            i0 = su_start + wraps[-1] + 1 if len(wraps) else su_start

        i1 = int(np.searchsorted(t, t[i_catch] + t_after, side="right"))
        i1 = min(i1, run.i1)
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

    @staticmethod
    def _plot_pend_angle(ax, t, pend_pos, unwrap=False, anchor=None):
        """
        Pendulum angle with reference lines. unwrap=False: wrapped pend_pos with the
        upright line at 0. unwrap=True: np.unwrap (continuous from where the window
        starts) with upright (2pi*k) and hanging (pi + 2pi*k) lines; the nearest
        upright is always shown.
        anchor (index into pend_pos, with unwrap=True): shift the unwrapped trace by
        whole turns so it is nearest 0 at that sample (e.g. the catch); then only the
        upright line at 0 and the hanging lines within the data range are drawn.
        """
        if not unwrap:
            ax.plot(t, pend_pos, color="tab:blue", lw=1, label="pend_pos (est)")
            ax.axhline(0.0, color="k", ls="--", lw=1, label="upright target (0)")
            return
        y = np.unwrap(pend_pos)
        if anchor is not None:
            y = y - 2 * np.pi * np.round(y[anchor] / (2 * np.pi))
            ax.plot(t, y, color="tab:blue", lw=1, label="pend_pos (unwrapped)")
            ax.axhline(0.0, color="k", ls="--", lw=1, label="upright target (0)")
            lo, hi = y.min(), y.max()
            lbl = "hanging (π+2πk)"
            for k in range(int(np.floor(lo / (2 * np.pi))) - 1, int(np.ceil(hi / (2 * np.pi))) + 1):
                down = np.pi + 2 * np.pi * k
                if lo - 0.2 <= down <= hi + 0.2:
                    ax.axhline(down, color="gray", ls=":", lw=1, label=lbl)
                    lbl = None
            return
        ax.plot(t, y, color="tab:blue", lw=1, label="pend_pos (unwrapped)")
        lo, hi = y.min(), y.max()
        up_lbl, down_lbl = "upright (2πk)", "hanging (π+2πk)"
        for k in range(int(np.floor(lo / (2 * np.pi))) - 1, int(np.ceil(hi / (2 * np.pi))) + 2):
            up, down = 2 * np.pi * k, np.pi + 2 * np.pi * k
            if lo - np.pi <= up <= hi + np.pi:
                ax.axhline(up, color="k", ls="--", lw=1, label=up_lbl)
                up_lbl = None
            if lo - np.pi <= down <= hi + np.pi:
                ax.axhline(down, color="gray", ls=":", lw=1, label=down_lbl)
                down_lbl = None

    def _plot_window(self, run, i0, i1, t_ref, title, xlabel, vline=None, show_vel=False,
                     unwrap=False, anchor=None):
        """Pendulum angle on top, (optionally pendulum velocity), motor torques on
        bottom, for log samples [i0, i1).
        Time axis is log time minus t_ref. vline: optional time (same axis) to mark."""
        log = self.logs[run.log_name]
        sl = slice(i0, i1)
        t = log["t"][sl] - t_ref

        n_ax = 3 if show_vel else 2
        fig, axes = plt.subplots(n_ax, 1, figsize=(13, 2.33 * n_ax), sharex=True)
        fig.suptitle(title)

        # Pendulum position
        ax = axes[0]
        self._shade_states(ax, run, t_ref, i0, i1)
        self._plot_pend_angle(ax, t, log["pend_pos"][sl], unwrap,
                              None if anchor is None else anchor - i0)
        ax.set_ylabel("Pendulum angle (rad)")

        # Pendulum velocity
        if show_vel:
            ax = axes[1]
            self._shade_states(ax, run, t_ref, i0, i1)
            ax.plot(t, log["pend_vel"][sl], color="tab:purple", lw=1, label="pend_vel (est)")
            ax.axhline(0.0, color="k", ls="--", lw=1)
            ax.set_ylabel("Pendulum vel (rad/s)")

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
        return self._plot_window(run, run.i0, run.i1, t0, title, "Time from run start (s)")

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

    def t1_target(self, run, i_catch):
        """What the LQR regulates t1 to: pos at the catch, or 0."""
        return self.logs[run.log_name]["pos"][i_catch] if self.center_at_catch else 0.0

    def plot_catch_terms(self, run, t_after=2.0, t_before=None, from_catch=False):
        """2x3 catch plot. Columns: pendulum (angle, vel), motor (pos, vel),
        control (LQR terms, torques). Top row positions/terms, bottom row
        velocities/torques."""
        win = self.catch_window(run, t_after, t_before, from_catch)
        if win is None:
            print(f"  {run.kind} run #{run.run_id}: no SWING_UP->BALANCE, skipping")
            return None
        i0, i_catch, i1 = win
        log = self.logs[run.log_name]
        sl = slice(i0, i1)
        t_c = log["t"][i_catch]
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
        fig.suptitle(f"Catch control terms: {run.kind} run #{run.run_id}  |  {run.log_name}  |  "
                     f"catch at log t = {t_c:.1f} s")

        # Column 0: pendulum state
        ax = axes[0, 0]
        self._plot_pend_angle(ax, t, log["pend_pos"][sl],
                              unwrap=t_before is not None and not from_catch,
                              anchor=i_catch - i0)
        ax.set_ylabel("Pendulum angle (rad)")

        ax = axes[1, 0]
        ax.plot(t, log["pend_vel"][sl], color="tab:purple", lw=1, label="pend_vel (est)")
        ax.axhline(0.0, color="k", ls="--", lw=1, label="0")
        ax.set_ylabel("Pendulum vel (rad/s)")

        # Column 1: motor state
        ax = axes[0, 1]
        ax.plot(t, log["pos"][sl], color="tab:blue", lw=1, label="pos (est)")
        ax.axhline(t1_center, color="k", ls="--", lw=1, label=f"LQR t1 target ({t1_center:.3f})")
        ax.set_ylabel("Motor pos (rad)")

        ax = axes[1, 1]
        ax.plot(t, log["vel"][sl], color="tab:purple", lw=1, label="vel (est)")
        ax.axhline(0.0, color="k", ls="--", lw=1, label="0")
        ax.set_ylabel("Motor vel (rad/s)")

        # Column 2 top: each LQR term (already includes the minus sign)
        ax = axes[0, 2]
        labels = list(LQR_TERM_LABELS)
        if not self.center_at_catch:
            labels[0] = "-K0*t1"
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
            ax.set_xlim(t[0], t[-1])
            ax.grid(True, alpha=0.3)
            ax.legend(loc="upper right", fontsize=7)
        for ax in axes[1]:
            ax.set_xlabel("Time from catch (s)")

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
        ax.set_ylabel("Pendulum angle (rad)")

        ax = ax_vel
        ax.plot(t, t2d, color="tab:purple", lw=1, label="pend_vel (est)")
        ax.axhline(0.0, color="k", ls="--", lw=1, label="0")
        ax.set_ylabel("Pendulum vel (rad/s)")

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
        ax_cv.plot(t, sw["cos_vel"], color="tab:cyan", lw=1, label="cos(t2)·t2d")
        ax_cv.axhline(0.0, color="gray", lw=0.8)
        ax_cv.set_ylabel("cos(t2)·t2d (rad/s)")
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

    def _plot_each(self, kind, seed, max_runs, plot_fn):
        """Call plot_fn(run) for runs of `kind` in random (seeded) order, one
        blocking window at a time."""
        runs = self.runs[kind]
        if not runs:
            print(f"No '{kind}' runs to plot (did you call parse_runs()?)")
            return
        order = np.random.default_rng(seed).permutation(len(runs))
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
    parser.add_argument("--plot", choices=("runs", "catch", "terms", "swingup"), default="runs")
    parser.add_argument("--kind", choices=RUN_KINDS, default="full")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--max-runs", type=int, default=None)
    parser.add_argument("--t-after", type=float, default=2.0,
                        help="Seconds after the catch to show (--plot catch / terms)")
    parser.add_argument("--from-catch", action="store_true",
                        help="Start the catch window AT the catch, showing no swing-up "
                             "(overrides --t-before; --plot catch / terms)")
    parser.add_argument("--t-before", type=float, default=None,
                        help="Start the catch window this many seconds BEFORE SWING_UP starts, "
                             "instead of at the last pendulum wrap (--plot catch / terms)")
    args = parser.parse_args()

    pp = FurataPostprocessor(args.log_dirs)
    pp.parse_runs()
    if args.plot == "runs":
        pp.plot_runs(kind=args.kind, seed=args.seed, max_runs=args.max_runs)
    elif args.plot == "catch":
        pp.plot_catches(kind=args.kind, t_after=args.t_after, seed=args.seed,
                        max_runs=args.max_runs, t_before=args.t_before,
                        from_catch=args.from_catch)
    elif args.plot == "swingup":
        pp.plot_swingups(kind=args.kind, seed=args.seed, max_runs=args.max_runs)
    else:
        pp.plot_catches_terms(kind=args.kind, t_after=args.t_after, seed=args.seed,
                              max_runs=args.max_runs, t_before=args.t_before,
                              from_catch=args.from_catch)
