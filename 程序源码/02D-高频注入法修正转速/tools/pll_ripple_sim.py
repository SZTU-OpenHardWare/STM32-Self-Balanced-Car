#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Simulate a PLL that tracks the commutation ripple of the observed motor
resistance.

Model and assumptions
---------------------
* Output shaft speed is held at 30 rpm.
* Gear ratio is 9.27666.
* Two brushes and three commutator segments: 6 commutation events per rotor
  revolution (LCM(2, 3) = 6).  Use --events-per-rev 3 if the measured R ripple
  really shows only three events per revolution.
* The resistance ripple is modelled by its fundamental component with a
  peak-to-peak amplitude of 1 ohm.  The DC part (R_dc) is assumed to have been
  removed by the commutation-phase observer; only the ripple is processed here.
* The R observation is refreshed every 2 ms and held until the next update
  (zero-order hold, ZOH).  The PLL runs at the same 500 Hz update rate, so the
  sampled-data loop and the 2 ms ZOH are represented directly.
* The phase detector is a quadrature demodulator followed by two cascaded
  first-order low-pass filters.  Its output is the wrapped phase error in
  radians.
* The PLL is a type-II loop: a proportional path plus an integrator that
  estimates the commutation frequency.
* The quadrature-filter states are warm-started at the nominal envelope
  amplitude (half the ripple peak-to-peak value), because the motor is
  already at 30 rpm when the record starts.  This avoids showing an
  artificial low-pass startup transient that is unrelated to the PLL.

The script writes one figure with:
  1. the 2 ms ZOH resistance ripple (zoomed-in time window),
  2. the phase-detector output,
  3. the PLL's observed ripple frequency.

Example:
    python pll_ripple_sim.py
    python pll_ripple_sim.py --speed-rpm 30 --events-per-rev 6 \
        --ripple-pp-ohm 1.0 --fs 500 --duration 2.0
"""

from __future__ import annotations

import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def wrap_to_pi(phase: np.ndarray) -> np.ndarray:
    """Wrap phase values to [-pi, pi)."""
    return (phase + np.pi) % (2.0 * np.pi) - np.pi


def simulate_pll(
    *,
    speed_rpm: float,
    gear_ratio: float,
    events_per_rev: float,
    ripple_pp_ohm: float,
    fs_hz: float,
    duration_s: float,
    f_init_hz: float,
    loop_fn_hz: float,
    loop_zeta: float,
    pd_lp_hz: float,
) -> dict:
    """Run the sampled-data PLL and return time-domain signals."""
    ts = 1.0 / fs_hz
    n = max(int(round(duration_s * fs_hz)), 2)
    t = np.arange(n) * ts

    rotor_rpm = speed_rpm * gear_ratio
    f_true_hz = events_per_rev * rotor_rpm / 60.0
    ripple_amp_ohm = ripple_pp_ohm / 2.0

    # Reference phase at the 2 ms sample instants.  The input is the AC
    # component only: the DC resistance is removed by R_dc before this stage.
    phase_in = 2.0 * np.pi * f_true_hz * t
    r_ac = ripple_amp_ohm * np.cos(phase_in)

    # Type-II loop constants.  With the continuous-time approximation
    #   theta_dot = 2*pi*(f_int + Kp*e)
    #   f_int_dot = Ki*e
    # the closed-loop denominator is s^2 + 2*pi*Kp*s + 2*pi*Ki.
    omega_n = 2.0 * np.pi * loop_fn_hz
    kp = loop_zeta * omega_n / np.pi          # Hz per rad
    ki = omega_n**2 / (2.0 * np.pi)           # Hz per (rad*s)

    # Two cascaded first-order low-passes in the quadrature phase detector.
    # They attenuate the 2*f component produced by the mixer while keeping the
    # loop bandwidth at a few hertz.
    alpha = 1.0 - np.exp(-2.0 * np.pi * pd_lp_hz * ts)

    theta = 0.0
    f_int = f_init_hz
    # The locked envelope is A/2.  Starting from zero would add an artificial
    # quadrature-filter transient; the drive is already running at 30 rpm here.
    z_lp1 = complex(ripple_amp_ohm / 2.0)
    z_lp2 = complex(ripple_amp_ohm / 2.0)

    phase_error = np.empty(n)
    true_phase_error = np.empty(n)
    f_est = np.empty(n)

    for k in range(n):
        # Complex down-conversion: x * exp(-j*theta_hat).
        z = r_ac[k] * np.exp(-1j * theta)
        z_lp1 += alpha * (z - z_lp1)
        z_lp2 += alpha * (z_lp1 - z_lp2)

        # Measured phase error in [-pi, pi).
        e = np.angle(z_lp2)

        # Record the samples used by the update at this instant.
        phase_error[k] = e
        true_phase_error[k] = wrap_to_pi(phase_in[k] - theta)
        f_est[k] = f_int + kp * e

        # Type-II loop filter and NCO.
        f_int += ki * e * ts
        theta += 2.0 * np.pi * (f_int + kp * e) * ts

    # A lightly zoomed time window for the ZOH illustration.
    zoh_zoom_s = min(0.25, duration_s)
    fine_t = np.linspace(0.0, zoh_zoom_s, max(2000, int(zoh_zoom_s * 200000)))
    r_fine = ripple_amp_ohm * np.cos(2.0 * np.pi * f_true_hz * fine_t)

    return {
        "t": t,
        "r_ac": r_ac,
        "phase_in": phase_in,
        "phase_error": phase_error,
        "true_phase_error": true_phase_error,
        "f_est": f_est,
        "f_true_hz": f_true_hz,
        "rotor_rpm": rotor_rpm,
        "zoh_zoom_s": zoh_zoom_s,
        "fine_t": fine_t,
        "r_fine": r_fine,
    }


def make_figure(sim: dict, *, speed_rpm: float, events_per_rev: float,
                ripple_pp_ohm: float, fs_hz: float) -> plt.Figure:
    t = sim["t"]
    t_zoom = sim["t"][sim["t"] <= sim["zoh_zoom_s"]]
    r_zoom = sim["r_ac"][sim["t"] <= sim["zoh_zoom_s"]]
    f_true = sim["f_true_hz"]

    plt.rcParams.update({
        "figure.dpi": 120,
        "axes.grid": True,
        "grid.alpha": 0.25,
        "font.size": 10,
    })

    fig, axes = plt.subplots(3, 1, figsize=(11, 9), constrained_layout=True)

    # --- 1. Ripple with 2 ms sample-and-hold --------------------------------
    ax = axes[0]
    ax.plot(sim["fine_t"], sim["r_fine"], color="0.55", lw=1.0, ls="--",
            label="continuous ripple")
    ax.step(t_zoom, r_zoom, where="post", color="tab:blue", lw=1.4,
            label="2 ms ZOH")
    ax.plot(t_zoom, r_zoom, "o", color="tab:blue", ms=2.5)
    ax.axhline(0.0, color="0.3", lw=0.6)
    ax.set_xlim(0.0, sim["zoh_zoom_s"])
    ax.set_xlabel("Time (s)")
    ax.set_ylabel(r"$R_{ac}$ ($\Omega$)")
    ax.set_title(
        "Resistance ripple before/after 2 ms zero-order hold "
        f"(peak-to-peak = {ripple_pp_ohm:g} $\\Omega$)"
    )
    ax.legend(loc="upper right", ncol=2, fontsize=8)

    # --- 2. Phase detector output -------------------------------------------
    ax = axes[1]
    ax.plot(t, sim["true_phase_error"], color="0.55", lw=0.8, ls="--",
            label="true phase difference (reference)")
    ax.plot(t, sim["phase_error"], color="tab:red", lw=0.9,
            label="phase detector output")
    ax.axhline(0.0, color="0.3", lw=0.6)
    ax.set_xlim(0.0, t[-1])
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Phase error (rad)")
    ax.set_title("Phase detector output from the sampled resistance ripple")
    ax.legend(loc="upper right", ncol=2, fontsize=8)

    # --- 3. PLL observed frequency ------------------------------------------
    ax = axes[2]
    ax.plot(t, sim["f_est"], color="tab:blue", lw=1.0,
            label="PLL frequency estimate")
    ax.axhline(f_true, color="tab:green", lw=1.2, ls="--",
               label=f"true ripple frequency = {f_true:.3f} Hz")
    ax.set_xlim(0.0, t[-1])
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Frequency (Hz)")
    ax.set_title(
        "PLL observed resistance-ripple frequency "
        f"({speed_rpm:g} rpm output, {events_per_rev:g} events/rev)"
    )
    ax.legend(loc="lower right", fontsize=8)

    fig.suptitle(
        "Sampled resistance-ripple PLL tracking "
        f"(fs = {fs_hz:g} Hz, ZOH = {1000.0 / fs_hz:g} ms)",
        fontsize=13,
    )
    return fig


def parse_args() -> argparse.Namespace:
    default_out = Path(__file__).resolve().with_name(
        "pll_ripple_phase_frequency.png"
    )
    parser = argparse.ArgumentParser(
        description=(
            "Simulate a PLL tracking sampled motor-resistance commutation "
            "ripple and plot phase error and frequency estimate."
        )
    )
    parser.add_argument("--speed-rpm", type=float, default=30.0,
                        help="output-shaft speed in rpm (default: 30)")
    parser.add_argument("--gear-ratio", type=float, default=9.27666,
                        help="gear ratio, output-to-rotor (default: 9.27666)")
    parser.add_argument("--events-per-rev", type=float, default=6.0,
                        help=(
                            "commutation events per rotor revolution "
                            "(default: 6 = LCM(2 brushes, 3 segments))"
                        ))
    parser.add_argument("--ripple-pp-ohm", type=float, default=1.0,
                        help="peak-to-peak resistance ripple in ohms (default: 1)")
    parser.add_argument("--fs", type=float, default=500.0,
                        help="R update / PLL sample rate in Hz (default: 500, 2 ms)")
    parser.add_argument("--duration", type=float, default=2.0,
                        help="simulation duration in seconds (default: 2.0)")
    parser.add_argument("--freq-init", type=float, default=24.0,
                        help="initial PLL frequency estimate in Hz (default: 24)")
    parser.add_argument("--loop-fn-hz", type=float, default=2.0,
                        help="PLL natural frequency in Hz (default: 2.0)")
    parser.add_argument("--loop-zeta", type=float, default=0.8,
                        help="PLL damping ratio (default: 0.8)")
    parser.add_argument("--pd-lp-hz", type=float, default=10.0,
                        help="phase-detector low-pass cutoff in Hz (default: 10)")
    parser.add_argument("--out", type=Path, default=default_out,
                        help=f"output PNG path (default: {default_out})")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    if args.fs <= 0 or args.duration <= 0:
        raise SystemExit("--fs and --duration must be positive")
    if args.events_per_rev <= 0 or args.gear_ratio <= 0:
        raise SystemExit("--events-per-rev and --gear-ratio must be positive")
    if args.ripple_pp_ohm <= 0:
        raise SystemExit("--ripple-pp-ohm must be positive")

    sim = simulate_pll(
        speed_rpm=args.speed_rpm,
        gear_ratio=args.gear_ratio,
        events_per_rev=args.events_per_rev,
        ripple_pp_ohm=args.ripple_pp_ohm,
        fs_hz=args.fs,
        duration_s=args.duration,
        f_init_hz=args.freq_init,
        loop_fn_hz=args.loop_fn_hz,
        loop_zeta=args.loop_zeta,
        pd_lp_hz=args.pd_lp_hz,
    )

    fig = make_figure(
        sim,
        speed_rpm=args.speed_rpm,
        events_per_rev=args.events_per_rev,
        ripple_pp_ohm=args.ripple_pp_ohm,
        fs_hz=args.fs,
    )
    args.out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(args.out, dpi=180)
    plt.close(fig)

    # Print a compact lock-quality summary (last 20 % of the record).
    tail = slice(max(len(sim["t"]) // 5, 1), None)
    mean_f = float(np.mean(sim["f_est"][tail]))
    std_f = float(np.std(sim["f_est"][tail]))
    std_phase = float(np.std(sim["phase_error"][tail]))
    print(f"output speed          : {args.speed_rpm:g} rpm")
    print(f"rotor speed           : {sim['rotor_rpm']:.3f} rpm")
    print(f"true ripple frequency : {sim['f_true_hz']:.6f} Hz")
    print(f"PLL mean frequency    : {mean_f:.6f} Hz")
    print(f"PLL frequency std     : {std_f:.6f} Hz")
    print(f"phase-error std       : {std_phase:.6f} rad")
    print(f"saved figure          : {args.out}")


if __name__ == "__main__":
    main()
