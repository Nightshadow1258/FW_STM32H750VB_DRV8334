"""Checks of the magnet model. Run: python test_magsim.py"""
import time

import numpy as np

from magsim import (MU_R, Body, MountParams, Rotor, RotorParams, field, revolve, self_block, sense,
                    solve, with_changes)

FAILED = []


def check(name, ok, detail=""):
    print(f"{'ok  ' if ok else 'FAIL'} {name} {detail}")
    if not ok:
        FAILED.append(name)


def sphere():
    """Steel sphere (R = 2) in a uniform 1 T field: field on the axis at z = 3 is a dipole."""
    R, n = 2.0, 20
    t = np.pi * np.arange(n + 1) / n
    b = revolve([(max(0.0, R * np.sin(a)), R * np.cos(a)) for a in t], 0, 0, 40, 10)
    s = solve([b], [b.n[:, 2].copy()])[0]
    Bz = field(np.column_stack([b.c, s * b.A]), np.array([[0, 0, 3.0]]))[0, 2]
    exact = 2 * (MU_R - 1) / (MU_R + 2) * R ** 3 / 27
    check("steel sphere vs. analytic", abs(Bz / exact - 1) < 0.01, f"{Bz:.4f} vs {exact:.4f}")


def plate():
    """Wide steel disc behind the magnet: field like magnet minus image magnet."""
    p = RotorParams(screw_steel=False, shaft_d=60, shaft_gap=1.0)
    m = MountParams(gap=1.264)
    r = Rotor(p)
    sim = sense(r.charges("With shaft"), m, 24).mean_mT
    free = sense(r.charges("Magnet only"), m, 24).mean_mT
    image = sense(r.charges("Magnet only"), with_changes(m, gap=m.gap + p.h + 2 * p.shaft_gap), 24).mean_mT
    theory = free - image * (MU_R - 1) / (MU_R + 1)
    check("steel plate vs. image theory", abs(sim / theory - 1) < 0.01, f"{sim:.2f} vs {theory:.2f} mT")


def reference():
    """Values of the validated browser version (8 x 1 N42, gap 1.3 mm)."""
    t0 = time.perf_counter()
    r = Rotor(RotorParams())
    m = MountParams()
    v = [sense(r.charges(c), m, 72).mean_mT for c in r.cases()]
    dt = time.perf_counter() - t0
    want = [20.03, 20.00, 19.44, 19.40]
    check("field, four cases", all(abs(a - b) < 0.05 for a, b in zip(v, want)),
          " / ".join(f"{a:.2f}" for a in v) + f" mT, {dt:.2f} s")
    res = sense(r.charges("Shaft and screws"), with_changes(m, chip_x=1.0), 72)
    check("chip 1 mm off: error and spread", abs(res.peak_err - 2.77) < 0.1 and abs(res.spread_pct - 9.25) < 0.3,
          f"±{res.peak_err:.2f} deg, {res.spread_pct:.2f} %")
    res_y = sense(r.charges("Magnet only"), with_changes(m, chip_y=1.0), 72)
    res_x = sense(r.charges("Magnet only"), with_changes(m, chip_x=1.0), 72)
    check("chip offset x and y equivalent (magnet only)", abs(res_x.peak_err - res_y.peak_err) < 0.02,
          f"{res_x.peak_err:.3f} / {res_y.peak_err:.3f} deg")


def patterns():
    m = MountParams()
    base = sense(Rotor(RotorParams()).charges("Shaft and screws"), m)
    check("centred: no error", base.peak_err < 0.01, f"±{base.peak_err:.4f} deg")

    off = Rotor(RotorParams(magnet_x=0.5))
    r = sense(off.charges("Magnet only"), m)
    check("magnet offset alone, chip on the axis: no error (rigid rotation)", r.peak_err < 0.01,
          f"±{r.peak_err:.4f} deg")
    r = sense(off.charges("Shaft and screws"), m)
    check("magnet offset with steel: small error", r.peak_err < 0.3, f"±{r.peak_err:.3f} deg")

    r = sense(off.charges("Magnet only"), with_changes(m, chip_x=0.5))
    check("magnet offset + chip offset: once per turn dominates", r.harmonic(1) > 2 * r.harmonic(2),
          f"1/rev ±{r.harmonic(1):.2f}, 2/rev ±{r.harmonic(2):.2f} deg")

    rot = Rotor(RotorParams())
    r = sense(rot.charges("Magnet only"), with_changes(m, tilt_deg=1.0))
    check("tilt alone: twice per turn dominates", r.harmonic(2) > 3 * r.harmonic(1),
          f"1/rev ±{r.harmonic(1):.2f}, 2/rev ±{r.harmonic(2):.2f} deg")
    # A tilted axis through a pivot L below moves the axis at the chip by about L*sin(tilt)
    L = m.pivot_mm + m.gap + 0.236
    eq = sense(rot.charges("Magnet only"), with_changes(m, chip_x=L * np.sin(np.deg2rad(1.0))))
    check("tilt 1 deg ~ chip offset of L*sin(tilt)", abs(r.peak_err / eq.peak_err - 1) < 0.25,
          f"±{r.peak_err:.2f} vs ±{eq.peak_err:.2f} deg")

    a = sense(rot.charges("Shaft and screws"), with_changes(m, pivot_mm=5.0))
    b = sense(rot.charges("Shaft and screws"), with_changes(m, pivot_mm=90.0))
    check("no tilt: pivot distance has no effect", np.allclose(a.err_deg, b.err_deg) and
          np.allclose(a.amp_mT, b.amp_mT))

    w = sense(Rotor(RotorParams(wobble_deg=2.0)).charges("Magnet only"), m)
    check("wobble alone, chip on the axis: no error", w.peak_err < 0.01, f"±{w.peak_err:.4f} deg")


if __name__ == "__main__":
    sphere()
    plate()
    reference()
    patterns()
    print("all checks passed" if not FAILED else f"{len(FAILED)} check(s) failed: {FAILED}")
    raise SystemExit(1 if FAILED else 0)
