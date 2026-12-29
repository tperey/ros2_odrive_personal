"""
Furata pendulum swing-up + catch simulator (headless, fast).

Compares swing-up laws, then hands over to the LQR the same way the Teensy state
machine does. Plant parameters, LQR gains and SM limits are read from
Teensy_ODrive_PIO/lib/config/m8325s_furata/*.hpp, so they follow the firmware.

Usage (from anywhere):
  python3 sim/FurataSwingUpSim.py                          # one run of every law
  python3 sim/FurataSwingUpSim.py --law pump_pd --plot     # one run, plotted
  python3 sim/FurataSwingUpSim.py --law pump_pd --set kp=0.6 kd=0.03
  python3 sim/FurataSwingUpSim.py --mc 100                 # randomized robustness test

Conventions (match FurataStateMachine): x = [t1, dt2, t1d, t2d]
  t1  : arm angle [rad], 0 = where the arm started
  dt2 : pendulum angle FROM UPRIGHT [rad], +/-pi = hanging

NOT modelled: cogging, motor current dynamics, flex, the UKF. Noise and torque
delay (--mc only) act during swing-up but not on the LQR. Not yet validated against
hardware logs, so trust trends more than exact numbers.
"""
import argparse
import random
import re
from collections import deque
from dataclasses import dataclass, replace
from functools import partial
from math import atan2, cos, pi, sin, tanh
from multiprocessing import Pool
from pathlib import Path

import numpy as np

CONFIG_DIR = Path(__file__).resolve().parents[1] / "Teensy_ODrive_PIO/lib/config/m8325s_furata"
G = 9.81          # [m/s^2]
DT = 0.001        # [s] control period (1 kHz, like the Teensy)
SUBSTEPS = 2      # physics steps per control period
HOLD_S = 3.0      # [s] the LQR must hold this long after the catch to count as "held"


def load_constants(name):
    """Scalar `constexpr <type> NAME = <number>;` entries of a config header -> dict."""
    text = (CONFIG_DIR / name).read_text()
    pat = r"constexpr\s+\w+\s+(\w+)\s*=\s*([-+]?[0-9]*\.?[0-9]+(?:[eE][-+]?[0-9]+)?)[fFuU]*\s*;"
    return {k: float(v) for k, v in re.findall(pat, text)}


def load_lqr_gains():
    m = re.search(r"K\s*\[\s*4\s*\]\s*=\s*\{([^}]*)\}", (CONFIG_DIR / "lqr.hpp").read_text())
    return [float(v.strip().rstrip("fF")) for v in m.group(1).split(",")]


ARM1, ARM2, SM = (load_constants(f) for f in ("arm1.hpp", "arm2.hpp", "sm_config.hpp"))
K = load_lqr_gains()
TAU_MAX, CATCH_ANGLE, FALL_ANGLE = SM["TAU_MAX"], SM["CATCH_ANGLE"], SM["FALL_ANGLE"]


def wrap_pi(a):
    return atan2(sin(a), cos(a))


# =====================================================================
#  PLANT
# =====================================================================

@dataclass(frozen=True)
class Plant:
    J1: float = ARM1["J1zz_hat"]   # [kg m^2] arm about motor axis
    b1: float = ARM1["b1"]         # [N m s/rad]
    fs1: float = ARM1["fs1"]       # [N m] arm Coulomb friction, before compensation
    L1: float = ARM1["L_1"]        # [m]
    J2: float = ARM2["J2zz_hat"]   # [kg m^2] pendulum about its pivot
    J2yy: float = ARM2["J2yy_hat"] # [kg m^2] adds to arm inertia as sin^2(dt2)
    J2xx: float = ARM2["J2xx"]     # [kg m^2] adds to arm inertia as cos^2(dt2)
    b2: float = ARM2["b2"]
    m2: float = ARM2["m2"]
    l2: float = ARM2["l2"]
    fric: float = 0.15             # fraction of fs1 left after friction compensation

    @property
    def c(self):                   # arm-pendulum coupling
        return self.m2 * self.L1 * self.l2

    @property
    def mgl(self):
        return self.m2 * G * self.l2

    def terms(self, x):
        """M and the non-inertial terms: M*[t1dd, t2dd] = [tau - h1, -h2] (no Coulomb)."""
        _, a, w, v = x
        s, co = sin(a), cos(a)
        m11 = self.J1 + self.m2 * self.L1**2 + self.J2yy * s * s + self.J2xx * co * co
        m12 = -self.c * co
        h1 = self.b1 * w + 2 * (self.J2yy - self.J2xx) * s * co * w * v + self.c * s * v * v
        h2 = self.b2 * v - (self.J2yy - self.J2xx) * s * co * w * w - self.mgl * s
        return m11, m12, h1, h2

    def accel(self, x, tau):
        m11, m12, h1, h2 = self.terms(x)
        r1 = tau - h1 - self.fric * self.fs1 * tanh(x[2] / 0.1)
        det = m11 * self.J2 - m12 * m12
        return (self.J2 * r1 + m12 * h2) / det, (-m11 * h2 - m12 * r1) / det

    def pend_energy(self, x):
        """Same as the firmware: 0 = upright at rest, -2*m2*g*l2 = hanging at rest."""
        return 0.5 * self.J2 * x[3]**2 + self.mgl * (cos(x[1]) - 1)


NOMINAL = Plant()                          # what the controllers believe
E_OFFSET = 0.1 * 2 * NOMINAL.mgl           # SWINGUP_ENERGY_OFFSET (an expression in the header)


# =====================================================================
#  SWING-UP LAWS: law(x, **gains) -> torque [N-m], before the TAU_MAX clamp
# =====================================================================

def pump(x, gain=SM["SWINGUP_GAIN"]):
    """Astrom-Furuta energy pumping (firmware ENERGY_STD)."""
    return -gain * (NOMINAL.pend_energy(x) - E_OFFSET) * x[3] * cos(x[1])


def pump_pd(x, gain=SM["SWINGUP_GAIN"], kp=0.8, kd=0.03):
    """Energy pumping + PD pulling the arm back to its start."""
    return pump(x, gain) - kp * x[0] - kd * x[2]


def pump_pd_accel(x, gain=2000.0, a_max=30.0, wn=5.0, zeta=0.3):
    """Pump + PD as a desired ARM ACCELERATION, mapped to torque through the dynamics."""
    a = max(-a_max, min(a_max, pump(x, gain))) - wn**2 * x[0] - 2 * zeta * wn * x[2]
    m11, m12, h1, h2 = NOMINAL.terms(x)
    return (m11 - m12**2 / NOMINAL.J2) * a + h1 - m12 * h2 / NOMINAL.J2


def ref_switch(x, rc=0.5, kp=0.4, kd=0.02):
    """Nundrakwang et al. (ICCAS 2005) eqs. 15-16: PD to a reference that flips +/-rc."""
    return kp * (rc * np.sign(x[3] * cos(x[1])) - x[0]) - kd * x[2]


def ref_switch_fade(x, rc=1.0, kp=0.8, kd=0.05):
    """ref_switch, with rc shrinking as the energy nears its target (not in the paper)."""
    fade = max(-1.0, min(1.0, -(NOMINAL.pend_energy(x) - E_OFFSET) / NOMINAL.mgl))
    return ref_switch(x, rc * fade, kp, kd)


# name -> (law, balance about the START angle? False = about the catch angle)
LAWS = {
    "pump": (pump, False),
    "pump_pd": (pump_pd, True),
    "pump_pd_accel": (pump_pd_accel, True),
    "ref_switch": (ref_switch, True),
    "ref_switch_fade": (ref_switch_fade, True),
}


# =====================================================================
#  SIMULATION
# =====================================================================

def simulate(law, plant=NOMINAL, center_start=True, dt2_0=pi - 0.02, t_max=12.0,
             vel_noise=0.0, delay=0, rng=random, log=False):
    """
    One swing-up. Returns a dict:
      held (bool), t_catch [s], catch_deg, peak_deg (arm), highest_deg (pendulum height
      from hanging before the catch), and t/x/tau arrays if log=True.
    t_catch and catch_deg are None if it never caught.
    """
    x = [0.0, dt2_0, 0.0, 0.0]
    queue = deque([0.0] * delay)
    t_catch, catch, center, peak, highest, fell = None, None, 0.0, 0.0, 0.0, False
    rows = []

    for i in range(int(t_max / DT)):
        t = i * DT
        q = [x[0], wrap_pi(x[1]), x[2], x[3]]

        if t_catch is None:
            highest = max(highest, 180 - abs(np.degrees(q[1])))
            if abs(q[1]) < CATCH_ANGLE:
                t_catch, catch = t, q[0]
                center = 0.0 if center_start else q[0]

        if t_catch is None:
            if vel_noise:
                q[2] += rng.gauss(0, vel_noise)
                q[3] += rng.gauss(0, vel_noise)
            queue.append(law(q))
            tau = queue.popleft()
        else:
            fell = abs(q[1]) > FALL_ANGLE
            if fell or t - t_catch > HOLD_S:
                break
            tau = -(K[0] * (q[0] - center) + K[1] * q[1] + K[2] * q[2] + K[3] * q[3])
        tau = max(-TAU_MAX, min(TAU_MAX, tau))

        if log:
            rows.append((t, x[0], wrap_pi(x[1]), x[2], x[3], tau))
        h = DT / SUBSTEPS
        for _ in range(SUBSTEPS):  # semi-implicit Euler
            a1, a2 = plant.accel(x, tau)
            x[2] += a1 * h
            x[3] += a2 * h
            x[0] += x[2] * h
            x[1] += x[3] * h
        peak = max(peak, abs(x[0]))

    out = dict(held=t_catch is not None and not fell, t_catch=t_catch,
               catch_deg=None if catch is None else float(np.degrees(catch)),
               peak_deg=float(np.degrees(peak)), highest_deg=float(highest))
    if log:
        a = np.array(rows)
        out.update(t=a[:, 0], x=a[:, 1:5], tau=a[:, 5])
    return out


def _mc_run(seed, law, center_start):
    r = random.Random(seed)
    plant = replace(NOMINAL, J1=NOMINAL.J1 * r.uniform(0.8, 1.5), J2=NOMINAL.J2 * r.uniform(0.93, 1.07),
                    b2=NOMINAL.b2 * r.uniform(0.5, 1.5), fric=r.uniform(0.0, 0.4))
    return simulate(law, plant, center_start, dt2_0=pi - r.choice([-1, 1]) * r.uniform(0.005, 0.15),
                    vel_noise=0.12, delay=r.choice([1, 2, 3]), rng=r)


def monte_carlo(law, center_start, n, pool):
    """n runs with randomized plant, start angle, velocity noise and torque delay."""
    return pool.map(partial(_mc_run, law=law, center_start=center_start), range(n))


# =====================================================================
#  REPORTING
# =====================================================================

def describe(r):
    if r["t_catch"] is None:
        return f"NO CATCH, highest {r['highest_deg']:.0f} deg from hanging"
    return (f"catch {r['t_catch']:.2f} s, arm at {r['catch_deg']:+.0f} deg, "
            f"peak arm {r['peak_deg']:.0f} deg, {'held' if r['held'] else 'THEN FELL'}")


def describe_mc(runs):
    ok = [r for r in runs if r["held"]]
    s = f"held {len(ok)}/{len(runs)}"
    if ok:
        p = lambda key, q: np.percentile([abs(r[key]) for r in ok], q)
        s += (f" | median (p90): catch offset {p('catch_deg', 50):.0f} ({p('catch_deg', 90):.0f}) deg"
              f", peak arm {p('peak_deg', 50):.0f} ({p('peak_deg', 90):.0f}) deg"
              f", time {p('t_catch', 50):.2f} ({p('t_catch', 90):.2f}) s")
    return s


def plot_run(r, title):
    import matplotlib.pyplot as plt
    energy = [1000 * NOMINAL.pend_energy(x) for x in r["x"]]
    from_hanging = np.degrees(np.unwrap(r["x"][:, 1]))
    from_hanging -= 180 * np.sign(from_hanging[0])
    fig, axes = plt.subplots(4, 1, figsize=(12, 7), sharex=True)
    for ax, y, label in zip(axes, (np.degrees(r["x"][:, 0]), from_hanging, energy, r["tau"]),
                            ("Arm (deg)", "Pend. from\nhanging (deg)", "Pend. energy\n(mJ)", "Torque (Nm)")):
        ax.plot(r["t"], y)
        ax.set_ylabel(label)
        ax.grid(alpha=0.3)
        if r["t_catch"] is not None:
            ax.axvline(r["t_catch"], color="k", ls="--", lw=1)
    axes[-1].set_xlabel("Time (s), dashed = catch")
    fig.suptitle(f"{title}: {describe(r)}")
    fig.tight_layout()


def main():
    ap = argparse.ArgumentParser(description="Furata swing-up simulator")
    ap.add_argument("--law", choices=LAWS, help="default: all of them")
    ap.add_argument("--set", nargs="+", default=[], metavar="GAIN=VALUE",
                    help="override gains of --law, e.g. kp=0.6 kd=0.03")
    ap.add_argument("--center", choices=("start", "catch"), help="angle the LQR balances about")
    ap.add_argument("--mc", type=int, metavar="N", help="N randomized runs per law")
    ap.add_argument("--plot", action="store_true", help="plot the (non-randomized) run")
    args = ap.parse_args()
    if args.set and not args.law:
        ap.error("--set needs --law")
    if args.mc and args.plot:
        ap.error("--plot only works without --mc")
    try:
        gains = {k: float(v) for k, v in (s.split("=") for s in args.set)}
    except ValueError:
        ap.error("--set takes GAIN=VALUE pairs, e.g. kp=0.6")
    if args.law:
        fn = LAWS[args.law][0]
        known = fn.__code__.co_varnames[1:fn.__code__.co_argcount]
        if set(gains) - set(known):
            ap.error(f"{args.law} gains are: {', '.join(known)}")

    names = [args.law] if args.law else list(LAWS)
    pool = Pool() if args.mc else None
    for name in names:
        fn, center_start = LAWS[name]
        if args.center:
            center_start = args.center == "start"
        law = partial(fn, **gains)
        if args.mc:
            print(f"{name:16s} {describe_mc(monte_carlo(law, center_start, args.mc, pool))}", flush=True)
        else:
            r = simulate(law, center_start=center_start, log=args.plot)
            print(f"{name:16s} {describe(r)}")
            if args.plot:
                plot_run(r, name)
    if pool:
        pool.close()
        pool.join()
    if args.plot:
        import matplotlib.pyplot as plt
        plt.show()


if __name__ == "__main__":
    main()
