"""
FurataRigAnimation: animated replay of a Furuta run, for viewing live and saving
as a GIF (or MP4).

Top: the rig drawn from the LOGGED state (pos, pend_pos), in a 3D view and a top
view, using the real dimensions from the config (Arm1Config::L_1,
Arm2Config::L_2 / l2). Nothing is simulated: it is a replay of what the
estimator says the rig did. A red arc at the hub shows the commanded torque.
Bottom: pendulum angle/vel, motor angle/vel, and torques, with a cursor
that follows the playback.

Geometry follows the KF model (FurataKFBase::_dynamics, coupling
+m2*L_1*l2*cos(t2)): the arm tip sits at A = L_1*(cos t1, sin t1, 0); with the
pendulum angle dt2 (0 = upright) the pendulum points along
    -sin(dt2) * e_t + cos(dt2) * e_z,   e_t = (-sin t1, cos t1, 0)
so the pendulum swings in the plane perpendicular to the arm. If the encoder
directions on the real rig are flipped, the picture is a mirror image, but it
stays self-consistent with the model the controller uses.

Usually run through FurataPostprocessor:
    python FurataPostprocessor.py ../logs/full_control_008 --plot anim_catch --kind swing_bal
    python FurataPostprocessor.py ../logs/dist_reject_flick_001 --plot anim_dist
Live window keys: space = pause/resume, s = save this one, close = next.
--save-dir DIR saves every animation without showing it.
"""

from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter, FFMpegWriter
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure

from FurataPostprocessor import (CONFIG_DIR, LQR_TERM_COLORS, LQR_TERM_LABELS,
                                 LQR_TERM_LABEL_UNCENTERED, State,
                                 load_hpp_constants)

GAP_HOLD_S = 0.005  # [s] sample spacing above this is a logging gap: hold, don't ramp
DEFAULT_ARM1_HPP = CONFIG_DIR / "arm1.hpp"
DEFAULT_ARM2_HPP = CONFIG_DIR / "arm2.hpp"

# Drawing-only dimensions [m] (not in the config): motor housing below the hub
MOTOR_R, MOTOR_TOP, MOTOR_BOT = 0.035, -0.02, -0.11

ARM_COLOR, PEND_COLOR, TAU_COLOR = "tab:blue", "tab:orange", "tab:red"


class RigAnimator:
    def __init__(self, pp, speed=0.25, fps=30, trail_s=0.12, az_deg=35.0, el_deg=22.0,
                 layout="terms", arm1_hpp=DEFAULT_ARM1_HPP, arm2_hpp=DEFAULT_ARM2_HPP):
        """
        pp: a FurataPostprocessor with logs loaded and runs parsed.
        speed: playback speed vs real time (0.25 = 4x slow motion).
        fps: frames per second of the animation (live and saved).
        trail_s: length of the pendulum-tip trail [s of log time].
        az_deg, el_deg: 3D camera azimuth / elevation.
        layout: "terms" = rig top left/middle, torques top right, control-term
                breakdown bottom right (swing-up: energy pump vs centering PD;
                balance: LQR terms); "plots" = rig across the top, torques bottom right.
        """
        self.layout = layout
        self.pp = pp
        self.speed, self.fps, self.trail_s = speed, fps, trail_s
        a1, a2 = load_hpp_constants(arm1_hpp), load_hpp_constants(arm2_hpp)
        self.L1, self.L2, self.l2 = a1["L_1"], a2["L_2"], a2["l2"]
        az, el = np.radians(az_deg), np.radians(el_deg)
        # Orthographic camera: screen right, screen up, toward-viewer unit vectors
        self._right = np.array([-np.sin(az), np.cos(az), 0.0])
        self._up = np.array([-np.cos(az) * np.sin(el), -np.sin(az) * np.sin(el), np.cos(el)])
        self._toward = np.array([np.cos(az) * np.cos(el), np.sin(az) * np.cos(el), np.sin(el)])
        print(f"Rig: L_1={self.L1} m, L_2={self.L2} m, l2={self.l2} m | "
              f"playback {speed}x at {fps} fps")

    # ------------------------------------------------------------- geometry
    def rig_points(self, t1, dt2):
        """3D points (each [3]): hub, arm tip A, pendulum CoM, pendulum tip."""
        e_r = np.array([np.cos(t1), np.sin(t1), 0.0])
        e_t = np.array([-np.sin(t1), np.cos(t1), 0.0])
        d = -np.sin(dt2) * e_t + np.array([0.0, 0.0, np.cos(dt2)])
        A = self.L1 * e_r
        return np.zeros(3), A, A + self.l2 * d, A + self.L2 * d

    def proj(self, p):
        """Project 3D point(s) [..., 3] to screen (u, v) and depth (toward viewer)."""
        p = np.asarray(p, float)
        return p @ self._right, p @ self._up, p @ self._toward

    def _circle3d(self, r, z, n=100, a0=0.0, a1=2 * np.pi):
        a = np.linspace(a0, a1, n)
        return np.stack([r * np.cos(a), r * np.sin(a), np.full_like(a, z)], axis=-1)

    # ------------------------------------------------------- control terms
    def control_terms(self, run, i0, i1, i_catch):
        """
        Torque terms over log samples [i0, i1), NaN where a controller isn't running:
          SWING_UP: energy pump and (if CENTER_PD) centering PD, as in
                    FurataPostprocessor.swingup_terms; the PD's t1 offset is measured
                    from pos at the first sample of that SWING_UP block (the filter
                    seed _x0), even if the block starts before the window.
          BALANCE:  each -K_i*x_i (FurataPostprocessor.lqr_terms, from i_catch).
        Returns (list of (label, color, linestyle, array), unclamped total).
        """
        pp = self.pp
        log = pp.logs[run.log_name]
        sm_all = log["sm_state"]
        n = i1 - i0
        pump, pd = np.full(n, np.nan), np.full(n, np.nan)
        total = np.full(n, np.nan)
        for st, a, b in pp._window_blocks(run, i0, i1):
            if st != State.SWING_UP:
                continue
            s0 = a
            while s0 > 0 and sm_all[s0 - 1] == State.SWING_UP:
                s0 -= 1
            sl = slice(a, b)
            sw = pp.swingup_terms(log["pend_pos"][sl], log["pend_vel"][sl],
                                  log["pos"][sl] - log["pos"][s0], log["vel"][sl])
            pump[a - i0:b - i0] = sw["pump"]
            pd[a - i0:b - i0] = sw["pd"]
            total[a - i0:b - i0] = sw["law"]
        terms = [("energy pump", "tab:cyan", "-", pump)]
        if pp.swing_pd:
            terms.append(("centering PD", "tab:olive", "-", pd))

        if i_catch is not None and i_catch >= 0:
            lqr, lqr_sum = pp.lqr_terms(run, i0, i1, i_catch)
            labels = list(LQR_TERM_LABELS)
            if not pp.lqr_centered(run, i_catch):
                labels[0] = LQR_TERM_LABEL_UNCENTERED
            for term, lbl, c in zip(lqr, labels, LQR_TERM_COLORS):
                terms.append((lbl, c, "-", term))
            bal = ~np.isnan(lqr_sum)
            total[bal] = lqr_sum[bal]
        terms = [tm for tm in terms if np.any(np.isfinite(tm[3]))]
        return terms, total

    # -------------------------------------------------------------- figure
    def build(self, run, i0, i1, i_ref, title, unwrap=False, i_catch=None, fig=None,
              zero_t1=False, t_start=None):
        """
        Lay out the figure and return (fig, FuncAnimation) for log samples
        [i0, i1), time zero at i_ref. unwrap: unwrap the pendulum angle plot
        (anchored at i_ref), for windows that include the swing-up.
        i_catch: start of the BALANCE block in the window (LQR terms, "terms" layout).
        fig: a Figure to draw into (e.g. an Agg one for saving); default pyplot.
        zero_t1: show the motor angle relative to its value at the window start
        (plot and rig); otherwise the logged pos as is.
        t_start: log time to start the window at (default t[i0]); may fall inside
        a logging gap. Across a gap (> GAP_HOLD_S between samples) every trace
        and the rig hold the last logged value (zero-order hold), not a ramp.
        """
        pp = self.pp
        log = pp.logs[run.log_name]
        sl = slice(i0, i1)
        t_log = log["t"][sl]
        t = t_log - log["t"][i_ref]
        t_lo = (t_start - log["t"][i_ref]) if t_start is not None else t[0]
        t1, t2 = log["pos"][sl], log["pend_pos"][sl]
        if zero_t1:
            t1 = t1 - t1[0]
        a, u = pp.ang_scale, pp.ang_unit
        sm = log["sm_state"][sl]

        if fig is None:
            fig = plt.figure(figsize=(16, 7))
        terms_layout = self.layout == "terms"
        gs = fig.add_gridspec(3, 6, height_ratios=[2.6 if terms_layout else 3.2, 1, 1],
                              hspace=0.3, wspace=0.45 if not terms_layout else 0.55,
                              left=0.05, right=0.99, top=0.95, bottom=0.07)
        fig.suptitle(f"{title}  |  {self.speed:g}x speed", fontsize=11)

        # ---------------- top: 3D view and top view
        # 3D view: the whole top row, centered (its box shrinks to the scene's shape).
        # Top view: a small inset in the free space at the right.
        # "terms" layout: same idea, in the top left/middle (cols 0-3).
        rig_slot = gs[0, 0:4] if terms_layout else gs[0, :]
        ax3 = fig.add_subplot(rig_slot)
        ax3.set_anchor("C")
        top_bb = rig_slot.get_position(fig)
        inset_w = 0.12 if terms_layout else 0.16
        axt = fig.add_axes([top_bb.x1 - inset_w, top_bb.y0 + 0.02, inset_w, top_bb.height - 0.04])
        axt.set_anchor("E")
        for ax in (ax3, axt):
            ax.set_aspect("equal", adjustable="box")  # shrink the box, keep the limits
            ax.set_xticks([]), ax.set_yticks([])
            for s in ax.spines.values():
                s.set_visible(False)

        # Static scenery (3D): ground ring, arm-tip path, motor housing
        reach = self.L1 + self.L2
        ring = self._circle3d(self.L1, 0.0)  # path of the arm tip
        pu, pv, _ = self.proj(ring)
        ax3.plot(pu, pv, color="0.75", lw=0.8, ls=":")
        top_u, top_v, _ = self.proj(self._circle3d(MOTOR_R, MOTOR_TOP))
        bot_u, bot_v, _ = self.proj(self._circle3d(MOTOR_R, MOTOR_BOT))
        ax3.fill(np.r_[top_u[:50], bot_u[49::-1]], np.r_[top_v[:50], bot_v[49::-1]],
                 color="0.35", zorder=1)  # front half of the can
        ax3.fill(top_u, top_v, color="0.55", zorder=1.1)
        su, sv, _ = self.proj(np.array([[0, 0, MOTOR_TOP], [0, 0, 0]]))
        ax3.plot(su, sv, color="0.2", lw=4, zorder=1.2)
        # Fixed view box: everywhere the rig goes in this window, plus the motor
        step = max((i1 - i0) // 400, 1)
        pts = [q for j in range(0, i1 - i0, step) for q in self.rig_points(t1[j], t2[j])]
        pts += [np.array([x, y, z]) for x in (-MOTOR_R, MOTOR_R) for y in (-MOTOR_R, MOTOR_R)
                for z in (MOTOR_TOP, MOTOR_BOT)]
        pts += list(ring)
        cu, cv, _ = self.proj(np.array(pts))
        pad = 0.008
        ax3.set_xlim(cu.min() - pad, cu.max() + pad)
        ax3.set_ylim(cv.min() - pad, cv.max() + pad)

        # Moving parts (3D)
        arm3, = ax3.plot([], [], color=ARM_COLOR, lw=6, solid_capstyle="round", zorder=3)
        pend3, = ax3.plot([], [], color=PEND_COLOR, lw=4, solid_capstyle="round", zorder=4)
        com3, = ax3.plot([], [], "o", color="k", ms=5, zorder=5)
        pivot3, = ax3.plot([], [], "o", color="0.2", ms=6, zorder=5)
        trail3, = ax3.plot([], [], color=PEND_COLOR, lw=1, alpha=0.5, zorder=2)
        tau3, = ax3.plot([], [], color=TAU_COLOR, lw=2.5, zorder=6)
        tau3_end, = ax3.plot([], [], ">", color=TAU_COLOR, ms=6, zorder=6)

        # Top view (looking down z): tip path, arm, pendulum projection
        ang = np.linspace(0, 2 * np.pi, 200)
        axt.plot(self.L1 * np.cos(ang), self.L1 * np.sin(ang), color="0.75", lw=0.8, ls=":")
        axt.plot([0], [0], "o", color="0.35", ms=14)
        axt.set_xlim(-reach * 1.05, reach * 1.05)
        axt.set_ylim(-reach * 1.05, reach * 1.05)
        axt.text(0.5, 0.02, "top view", transform=axt.transAxes, ha="center", fontsize=8,
                 color="0.4")
        armt, = axt.plot([], [], color=ARM_COLOR, lw=4, solid_capstyle="round")
        pendt, = axt.plot([], [], color=PEND_COLOR, lw=3, solid_capstyle="round")
        tipt, = axt.plot([], [], "o", color=PEND_COLOR, ms=5)

        # ---------------- bottom: state and torque plots
        ax_p = fig.add_subplot(gs[1, 0:2])
        ax_pv = fig.add_subplot(gs[2, 0:2], sharex=ax_p)
        ax_m = fig.add_subplot(gs[1, 2:4], sharex=ax_p)
        ax_mv = fig.add_subplot(gs[2, 2:4], sharex=ax_p)
        if terms_layout:
            ax_tau = fig.add_subplot(gs[0, 4:6], sharex=ax_p)
            ax_terms = fig.add_subplot(gs[1:3, 4:6], sharex=ax_p)
        else:
            ax_tau = fig.add_subplot(gs[1:3, 4:6], sharex=ax_p)

        anchor = i_ref - i0 if (unwrap and i0 <= i_ref < i1) else None
        pp._plot_pend_angle(ax_p, t, t2, unwrap=unwrap, anchor=anchor)
        y_p = ax_p.get_lines()[0].get_ydata()  # the trace as drawn (unwrapped/shifted)
        ax_p.set_ylabel(f"Pend angle ({u})")
        y_pv = a * log["pend_vel"][sl]
        ax_pv.plot(t, y_pv, color="tab:purple", lw=1, label=r"$\dot\theta_2$")
        ax_pv.set_ylabel(f"Pend vel ({u}/s)")
        y_m = a * t1
        ax_m.plot(t, y_m, color=ARM_COLOR, lw=1, label=r"$\theta_1$")
        ax_m.set_ylabel(f"Motor angle ({u})")
        y_mv = a * log["vel"][sl]
        ax_mv.plot(t, y_mv, color="tab:purple", lw=1, label=r"$\dot\theta_1$")
        ax_mv.set_ylabel(f"Motor vel ({u}/s)")
        cmd = log["cmd"][sl]
        ax_tau.plot(t, cmd, color="k", lw=1, label=r"$\tau_{cmd}$")
        ax_tau.plot(t, log["tau_set"][sl], color="tab:orange", lw=1, label=r"$\tau_{set}$")
        ax_tau.plot(t, log["tau_act"][sl], color="tab:red", lw=0.8, alpha=0.7,
                    label=r"$\tau_{meas}$")
        ax_tau.set_ylabel("Motor torque (Nm)")
        for ax in (ax_pv, ax_m, ax_mv):
            ax.axhline(0.0, color="k", ls="--", lw=0.8)
        for ax in (ax_pv, ax_mv, ax_terms if terms_layout else ax_tau):
            ax.set_xlabel("Time (s)")

        plots = [(ax_p, y_p), (ax_pv, y_pv), (ax_m, y_m), (ax_mv, y_mv), (ax_tau, cmd)]
        if terms_layout:
            terms, total = self.control_terms(run, i0, i1, i_catch)
            for lbl, c, ls, y in terms:
                ax_terms.plot(t, y, color=c, ls=ls, lw=1, label=lbl)
            ax_terms.plot(t, total, color="k", ls="--", lw=1, label="sum")
            ax_terms.axhline(0.0, color="gray", lw=0.8)
            ax_terms.set_ylabel("Control terms (Nm)")
            plots.append((ax_terms, None))  # cursor only; per-term dots below
        # Same-color dots riding each control term (hidden where NaN, e.g. IDLE)
        term_dots = []
        if terms_layout:
            term_dots = [(ax_terms.plot([], [], "o", color=c, ms=5, zorder=10)[0], y)
                         for _, c, _, y in terms]
        cursors, dots = [], []
        for ax, y in plots:
            pp._shade_states(ax, run, log["t"][i_ref], i0, i1)
            ax.set_xlim(t_lo, t[-1])
            for ln in ax.get_lines():  # hold the last value across logging gaps
                if len(np.atleast_1d(ln.get_xdata())) == len(t):
                    ln.set_drawstyle("steps-post")
            ax.grid(True, alpha=0.3)
            ax.legend(loc="upper right", fontsize=7)
            ax.tick_params(labelsize=8)
            cursors.append(ax.axvline(t[0], color="k", lw=1.2, alpha=0.8))
            dots.append(ax.plot([], [], "o", color="k", ms=5, zorder=10)[0] if y is not None else None)

        # ---------------- frames
        n_frames = max(int(np.ceil((t[-1] - t_lo) / self.speed * self.fps)) + 1, 2)
        t_frames = np.linspace(t_lo, t[-1], n_frames)
        # Last sample at or before each frame (for discrete things: state, trail).
        # Continuous things are interpolated between samples at the frame time,
        # except across a logging gap (~150 ms at state changes), where they hold
        # the last logged value.
        idx = np.clip(np.searchsorted(t, t_frames, side="right") - 1, 0, len(t) - 1)
        dt_next = np.r_[np.diff(t), 0.0]
        in_gap = dt_next[idx] > GAP_HOLD_S

        def at(f, y):
            """Value of y at frame f: held across gaps, else interpolated."""
            return y[idx[f]] if in_gap[f] else np.interp(t_frames[f], t, y)
        t2u = np.unwrap(t2)
        n_trail = max(int(self.trail_s / max(np.median(np.diff(t)), 1e-4)), 1)
        tau_max = pp.tau_max

        animated = [arm3, pend3, com3, pivot3, trail3, tau3, tau3_end,
                    armt, pendt, tipt, *cursors, *[d for d in dots if d is not None],
                    *[d for d, _ in term_dots]]

        def update(f):
            k, tf = idx[f], t_frames[f]
            th1, th2 = at(f, t1), at(f, t2u)
            cmd_f = at(f, cmd)
            hub, A, C, P = self.rig_points(th1, th2)
            (hu, hv, _), (au, av, ad), (cu_, cv_, _), (pu, pv, pdp) = (self.proj(q) for q in (hub, A, C, P))
            arm3.set_data([hu, au], [hv, av])
            pend3.set_data([au, pu], [av, pv])
            com3.set_data([cu_], [cv_])
            pivot3.set_data([au], [av])
            # Draw the pendulum behind the arm when its middle is farther from the camera
            _, _, mid_d = self.proj(0.5 * (A + P))
            _, _, arm_d = self.proj(0.5 * A)
            pend3.set_zorder(4 if mid_d >= arm_d else 2.5)
            # Tip trail
            j0 = max(k - n_trail, 0)
            tips = np.array([self.rig_points(t1[j], t2[j])[3] for j in range(j0, k + 1, 4)] + [P])
            tu, tv, _ = self.proj(tips)
            trail3.set_data(tu, tv)
            # Torque arc around the hub: sweep proportional to cmd / TAU_MAX
            sweep = np.clip(cmd_f / tau_max, -1, 1) * np.radians(150)
            if abs(sweep) > 1e-3:
                arc = self._circle3d(0.06, 0.015, 30, th1, th1 + sweep)
                gu, gv, _ = self.proj(arc)
                tau3.set_data(gu, gv)
                tau3_end.set_data([gu[-1]], [gv[-1]])
                # Point the end marker along the arc direction on screen
                du, dv = gu[-1] - gu[-2], gv[-1] - gv[-2]
                tau3_end.set_marker((3, 0, np.degrees(np.arctan2(dv, du)) - 90))
            else:
                tau3.set_data([], [])
                tau3_end.set_data([], [])
            # Top view
            armt.set_data([0, A[0]], [0, A[1]])
            pendt.set_data([A[0], P[0]], [A[1], P[1]])
            tipt.set_data([P[0]], [P[1]])
            # Cursors
            for cur, dot, (_, y) in zip(cursors, dots, plots):
                cur.set_xdata([tf, tf])
                if dot is not None:
                    dot.set_data([tf], [at(f, y)])
            for dot, y in term_dots:
                dot.set_data([tf], [at(f, y)])
            return animated

        anim = FuncAnimation(fig, update, frames=n_frames, interval=1000 / self.fps,
                             blit=True, repeat=True)
        anim._rig_update = update  # keep a handle (and the closure) alive
        return fig, anim

    # ------------------------------------------------------------- windows
    def catch_spec(self, run, t_after=2.0, t_before=0.0, from_catch=False):
        """Window spec for a swing-up + catch run: from t_before s before SWING_UP
        starts (default: at the start), so the whole swing is shown. None if no catch."""
        win = self.pp.catch_window(run, t_after, t_before, from_catch, with_t_start=True)
        if win is None:
            return None
        i0, i_catch, i1, t_start = win
        t_c = self.pp.logs[run.log_name]["t"][i_catch]
        title = (f"Swing-up and catch: {run.kind} run #{run.run_id}  |  {run.log_name}  |  "
                 f"catch at log t = {t_c:.1f} s (t = 0)")
        return dict(i0=i0, i1=i1, i_ref=i_catch, title=title, unwrap=not from_catch,
                    i_catch=i_catch, zero_t1=True, t_start=t_start)

    def dist_spec(self, run, t_pre=0.2, t_after=2.0):
        """Window spec for a disturbance recovery (see FurataPostprocessor.dist_window)."""
        i0, i1 = self.pp.dist_window(run, t_pre, t_after)
        inf = run.info
        a, u = self.pp.ang_scale, self.pp.ang_unit
        rec = "FELL" if inf["fell"] else (
            f"settled in {inf['settle_s']:.2f} s" if inf["settle_s"] is not None else "")
        t_e = self.pp.logs[run.log_name]["t"][run.i_event]
        title = (f"Disturbance #{run.run_id}  |  {run.log_name}  |  log t = {t_e:.1f} s (t = 0)  |  "
                 f"push peak {a * inf['push_peak']:.3g} {u}, overall {a * inf['peak_angle']:.3g} {u}, {rec}")
        return dict(i0=i0, i1=i1, i_ref=run.i_event, title=title, unwrap=False,
                    i_catch=run.i_catch)

    # ---------------------------------------------------------- show / save
    def save(self, run, spec, path, dpi=80):
        """Render the animation to path (.gif via Pillow, .mp4 via ffmpeg), off-screen."""
        fig = Figure(figsize=(16, 7))
        FigureCanvasAgg(fig)
        fig, anim = self.build(run, fig=fig, **spec)
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        writer = (FFMpegWriter(fps=self.fps, bitrate=2400) if path.suffix == ".mp4"
                  else PillowWriter(fps=self.fps))
        print(f"  saving {path} ...", flush=True)
        anim.save(path, writer=writer, dpi=dpi)
        print(f"  saved {path} ({path.stat().st_size / 1e6:.1f} MB)")

    def run_all(self, runs, spec_fn, seed=0, max_runs=None, save_dir=None, fmt="gif",
                dpi=80):
        """
        For each run (seeded random order, or in order with seed=None):
          save_dir given -> save it there, no window.
          otherwise -> live window (space = pause, s = save to ./anims, close = next).
        """
        if not runs:
            print("No runs to animate")
            return
        order = (np.arange(len(runs)) if seed is None
                 else np.random.default_rng(seed).permutation(len(runs)))
        if max_runs is not None:
            order = order[:max_runs]
        out_dir = Path(save_dir) if save_dir else Path.cwd() / "anims"
        # Live windows: keep each closed window's figure, animation and timer alive
        # until the end. On the macosx backend, closing a window lets FuncAnimation
        # drop its timer, which gets garbage-collected while the native timer still
        # fires -> segfault ("Python quit unexpectedly") instead of the next window.
        keep_alive = []

        for n, k in enumerate(order):
            run = runs[k]
            spec = spec_fn(run)
            if spec is None:
                print(f"  {run.kind} run #{run.run_id}: nothing to animate, skipping")
                continue
            stem = f"{run.kind}_{Path(run.log_name).name.replace('logs_', '')}_{run.run_id:03d}"
            path = out_dir / f"{stem}.{fmt}"
            print(f"[{n + 1}/{len(order)}] {run.kind} run #{run.run_id} from {run.log_name}")
            if save_dir:
                self.save(run, spec, path, dpi)
                continue

            fig, anim = self.build(run, **spec)
            state = {"paused": False}

            def on_key(ev, anim=anim, run=run, spec=spec, path=path, state=state):
                if ev.key == " ":
                    (anim.resume if state["paused"] else anim.pause)()
                    state["paused"] = not state["paused"]
                elif ev.key == "s":
                    self.save(run, spec, path, dpi)

            fig.canvas.mpl_connect("key_press_event", on_key)
            keep_alive.append((fig, anim, anim.event_source))
            print("  space = pause/resume, s = save, close window = next")
            plt.show()
