"""AS5047P encoder magnet simulation: field, angle error and amplitude over one turn.

Steel shaft and three steel screws around the magnet, shaft tilt around the motor
mounting surface, magnet and chip offsets. The model is in magsim.py.

Usage:
    python magnet_sim.py                                   window with sliders (config.yaml next to this script)
    python magnet_sim.py config.yaml --rotation --no-show  save one full turn (CSV and images), no window
    python magnet_sim.py --no-gui --set tilt_deg=0.5       print the results for these parameters
    python magnet_sim.py --sweep tilt_deg 0 2 9            sweep one parameter, save CSV and image

--set name=value works for every field of RotorParams and MountParams in magsim.py and
overrides config.yaml. Plot style: Documentation/Plots/PLOT_STYLE.md.
"""
import argparse
import csv
import sys
import time
from dataclasses import asdict, fields
from pathlib import Path

import numpy as np
import yaml

import magsim
from magsim import CASES, MountParams, Rotor, RotorParams, screws_overlap, sense

SCRIPT_DIR = Path(__file__).resolve().parent
DEFAULT_CONFIG = SCRIPT_DIR / "config.yaml"
ROTOR_KEYS = {f.name for f in fields(RotorParams)}
MOUNT_KEYS = {f.name for f in fields(MountParams)}
COLORS = {"Magnet only": "tab:blue", "With shaft": "tab:orange", "With screws": "tab:green",
          "Shaft and screws": "tab:red"}
PRESETS = {"8x1 N42": dict(D=8, h=1, Br=1.30), "8x3 N38": dict(D=8, h=3, Br=1.24),
           "8x3.5 SmCo": dict(D=8, h=3.5, Br=1.08), "6x2.5 N35": dict(D=6, h=2.5, Br=1.19)}
DEFAULT_FORMAT = {
    "size": {"width": 12, "height": 7.5},
    "font_sizes": {"axis": 14, "title": 16, "legend": 12, "ticks": 12},
    "grid": {"major": {"color": "#000000", "linestyle": ":", "linewidth": 0.8},
             "minor": {"color": "#A8A8A8C8", "linestyle": ":", "linewidth": 0.5}},
}


# ---------------------------------------------------------------------------
# Configuration
# ---------------------------------------------------------------------------

def load_config(path):
    if path and Path(path).is_file():
        with open(path, encoding="utf-8") as f:
            return yaml.safe_load(f) or {}
    return {}


def params_from(config, overrides):
    rotor = {k: v for k, v in (config.get("rotor") or {}).items() if k in ROTOR_KEYS}
    mount = {k: v for k, v in (config.get("mount") or {}).items() if k in MOUNT_KEYS}
    for item in overrides or []:
        key, _, value = item.partition("=")
        key = key.strip()
        if key not in ROTOR_KEYS | MOUNT_KEYS:
            raise SystemExit(f"--set: unknown parameter '{key}'. Known: {', '.join(sorted(ROTOR_KEYS | MOUNT_KEYS))}")
        typ = bool if key in ("shaft_steel", "screw_steel") else float
        val = value.strip().lower() in ("1", "true", "yes", "on") if typ is bool else float(value)
        (rotor if key in ROTOR_KEYS else mount)[key] = val
    return RotorParams(**rotor), MountParams(**mount)


def plot_format(config):
    pf = {**DEFAULT_FORMAT, **(config.get("plot_format") or {})}
    for k in ("size", "font_sizes", "grid"):
        pf[k] = {**DEFAULT_FORMAT[k], **(pf.get(k) or {})}
    return pf


# ---------------------------------------------------------------------------
# Plot style (Documentation/Plots/PLOT_STYLE.md)
# ---------------------------------------------------------------------------

def apply_style(pf, ax, xlabel="", ylabel="", title="", x_step=None):
    """Call after plotting, so the legend finds the lines."""
    import matplotlib.ticker as ticker
    fonts = pf["font_sizes"]
    ax.set_xlabel(xlabel, fontsize=fonts["axis"])
    ax.set_ylabel(ylabel, fontsize=fonts["axis"])
    ax.set_title(title, fontsize=fonts["title"])
    if ax.get_legend_handles_labels()[0]:
        ax.legend(fontsize=fonts["legend"], loc="lower right")
    if x_step:
        ax.xaxis.set_major_locator(ticker.MultipleLocator(x_step))
    else:
        ax.xaxis.set_major_locator(ticker.MaxNLocator(nbins="auto", steps=[1, 2, 5, 10]))
    major, minor = pf["grid"]["major"], pf["grid"]["minor"]
    ax.grid(True, which="major", color=major["color"], linestyle=major["linestyle"], linewidth=major["linewidth"])
    ax.grid(True, which="minor", color=minor["color"], linestyle=minor["linestyle"], linewidth=minor["linewidth"])
    ax.minorticks_on()
    ax.tick_params(axis="both", labelsize=fonts["ticks"])


def figsize(pf):
    return pf["size"]["width"], pf["size"]["height"]


# ---------------------------------------------------------------------------
# Computation
# ---------------------------------------------------------------------------

def compute(rotor, mount, n):
    if screws_overlap(rotor.p):
        return None
    return {c: sense(rotor.charges(c), mount, n) for c in rotor.cases()}


def summary_lines(res, rp, mount):
    full = list(res)[-1]
    r, free = res[full], res["Magnet only"].mean_mT
    lines = [f"Magnet {rp.D:g} x {rp.h:g} mm, Br {rp.Br:.2f} T, gap {mount.gap:.2f} mm, "
             f"tilt {mount.tilt_deg:.2f} deg, chip ({mount.chip_x:.2f}, {mount.chip_y:.2f}) mm, "
             f"magnet ({rp.magnet_x:.2f}, {rp.magnet_y:.2f}) mm"]
    for c, t in res.items():
        lines.append(f"{c:<17} field {t.mean_mT:6.1f} mT ({100 * (t.mean_mT / free - 1):+5.1f} %)  "
                     f"spread {t.spread_pct:5.1f} %  error ±{t.peak_err:5.2f} deg  "
                     f"1/rev ±{t.harmonic(1):5.2f}  2/rev ±{t.harmonic(2):5.2f}")
    ok = "inside" if 35 <= r.mean_mT <= 70 else ("below" if r.mean_mT < 35 else "above")
    lines.append(f"=> {full}: {r.mean_mT:.1f} mT, {ok} the 35..70 mT of the datasheet")
    return lines


def rotation_outputs(rp, mount, config, base_dir, steps=360, show=False):
    """One full turn: CSV and three images in the output folder."""
    import matplotlib.pyplot as plt
    pf = plot_format(config)
    out_dir = base_dir / config.get("output_dir", "output")
    out_dir.mkdir(parents=True, exist_ok=True)
    name = config.get("output_name", "magnet_sim")
    rotor = Rotor(rp)
    res = compute(rotor, mount, steps)
    if res is None:
        raise SystemExit("The screw heads touch the magnet: increase circle_d or reduce head_d.")

    path = out_dir / f"{name}_rotation.csv"
    with open(path, "w", newline="", encoding="utf-8") as f:
        for k, v in {**asdict(rp), **asdict(mount)}.items():
            f.write(f"# {k} = {v}\n")
        w = csv.writer(f)
        w.writerow(["case", "Angle [°]", "Error [°]", "Amplitude [mT]", "X [mT]", "Y [mT]",
                    "Bx [mT]", "By [mT]", "Bz [mT]"])
        for c, t in res.items():
            for i in range(steps):
                w.writerow([c, f"{t.angle_deg[i]:.3f}", f"{t.err_deg[i]:.5f}", f"{t.amp_mT[i]:.4f}",
                            f"{1000 * t.X[i]:.4f}", f"{1000 * t.Y[i]:.4f}",
                            *(f"{1000 * b:.4f}" for b in t.B_centre[i])])
    saved = [path]
    title = config.get("plot_title") or "AS5047P magnet simulation"
    x0, x1 = 0.0, float(list(res.values())[0].angle_deg[-1])

    figs = {}
    fig, ax = plt.subplots(figsize=figsize(pf))
    for c, t in res.items():
        ax.plot(t.angle_deg, t.err_deg, color=COLORS[c],
                label=f"{c}: 1/rev ±{t.harmonic(1):.2f}°, 2/rev ±{t.harmonic(2):.2f}°")
    apply_style(pf, ax, "Shaft angle [°]", "Error [°]", f"{title} - error over angle", x_step=45)
    ax.set_xlim(x0, x1)
    figs["error_vs_angle"] = fig

    fig, ax = plt.subplots(figsize=figsize(pf))
    for c, t in res.items():
        ax.plot(t.angle_deg, t.amp_mT, color=COLORS[c], label=f"{c}: {t.mean_mT:.1f} mT, spread {t.spread_pct:.1f} %")
    apply_style(pf, ax, "Shaft angle [°]", "Amplitude [mT]", f"{title} - amplitude over angle", x_step=45)
    ax.set_xlim(x0, x1)
    figs["amplitude_vs_angle"] = fig

    full = list(res)[-1]
    t = res[full]
    fig, (a1, a2) = plt.subplots(2, 1, sharex=True, figsize=figsize(pf), gridspec_kw={"height_ratios": [2, 1]})
    a1.plot(t.angle_deg, 1000 * t.X, color="tab:blue", label="X (Hall +x minus -x) / 2")
    a1.plot(t.angle_deg, 1000 * t.Y, color="tab:orange", label="Y (Hall +y minus -y) / 2")
    a2.plot(t.angle_deg, t.err_deg, color=COLORS[full], label=f"{full}")
    apply_style(pf, a1, "", "Hall signal [mT]", f"{title} - Hall signals ({full})", x_step=45)
    apply_style(pf, a2, "Shaft angle [°]", "Error [°]", x_step=45)
    a2.set_xlim(x0, x1)
    fig.align_ylabels()
    figs["hall_signals"] = fig

    for key, fig in figs.items():
        fig.tight_layout()
        for fmt in (config.get("save_formats") or {}).get("image") or ["png"]:
            p = out_dir / f"{name}_{key}.{fmt}"
            fig.savefig(p, format=fmt)
            saved.append(p)
    for line in summary_lines(res, rp, mount):
        print(line)
    for p in saved:
        print(f"Saved {p}")
    if show:
        plt.show()
    plt.close("all")
    return res


def sweep_outputs(rp, mount, config, base_dir, key, start, stop, n, show=False):
    """Field and error over one parameter: table, CSV and image."""
    import matplotlib.pyplot as plt
    if key not in ROTOR_KEYS | MOUNT_KEYS:
        raise SystemExit(f"--sweep: unknown parameter '{key}'")
    pf = plot_format(config)
    values = np.linspace(start, stop, int(n))
    rows, rotor = [], None
    for v in values:
        if key in ROTOR_KEYS:
            rp_v, m_v, rotor = magsim.with_changes(rp, **{key: v}), mount, None
        else:
            rp_v, m_v = rp, magsim.with_changes(mount, **{key: v})
        rotor = rotor or Rotor(rp_v)
        res = compute(rotor, m_v, 72)
        if res is None:
            print(f"{key} = {v:g}: screw heads touch the magnet, skipped")
            continue
        rows.append((v, res))
        full = list(res)[-1]
        print(f"{key} = {v:8.3f}  " + "  ".join(f"{c}: {t.mean_mT:5.1f} mT" for c, t in res.items()) +
              f"  | {full}: error ±{res[full].peak_err:.2f} deg, 1/rev ±{res[full].harmonic(1):.2f}, "
              f"2/rev ±{res[full].harmonic(2):.2f}, spread {res[full].spread_pct:.1f} %")
    if not rows:
        return
    out_dir = base_dir / config.get("output_dir", "output")
    out_dir.mkdir(parents=True, exist_ok=True)
    name = f"{config.get('output_name', 'magnet_sim')}_sweep_{key}"
    cases = list(rows[0][1])
    with open(out_dir / f"{name}.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow([key] + [f"{c} {q}" for c in cases for q in ("field [mT]", "error [°]", "1/rev [°]",
                                                                 "2/rev [°]", "spread [%]")])
        for v, res in rows:
            w.writerow([f"{v:g}"] + [f"{x:.4f}" for c in cases for x in (
                res[c].mean_mT, res[c].peak_err, res[c].harmonic(1), res[c].harmonic(2), res[c].spread_pct)])
    xs = [v for v, _ in rows]
    fig, (a1, a2) = plt.subplots(2, 1, sharex=True, figsize=figsize(pf))
    for c in cases:
        a1.plot(xs, [r[c].mean_mT for _, r in rows], color=COLORS[c], label=c)
        a2.plot(xs, [r[c].peak_err for _, r in rows], color=COLORS[c], label=c)
    a1.axhspan(35, 70, color="#A8A8A8", alpha=0.25, lw=0)
    apply_style(pf, a1, "", "Field [mT]", f"AS5047P magnet simulation - sweep of {key}")
    apply_style(pf, a2, LABELS.get(key, key), "Peak error [°]")
    a2.set_xlim(xs[0], xs[-1])
    fig.align_ylabels()
    fig.tight_layout()
    for fmt in (config.get("save_formats") or {}).get("image") or ["png"]:
        fig.savefig(out_dir / f"{name}.{fmt}", format=fmt)
    print(f"Saved {out_dir / name}.csv and image(s)")
    if show:
        plt.show()
    plt.close("all")


# ---------------------------------------------------------------------------
# Interactive window
# ---------------------------------------------------------------------------

SLIDERS = [
    ("Magnet", [("D", "Diameter [mm]", 4, 12), ("h", "Thickness [mm]", 0.5, 5), ("Br", "Remanence [T]", 1.0, 1.5),
                ("magnet_x", "Offset x [mm]", -2, 2), ("magnet_y", "Offset y [mm]", -2, 2),
                ("wobble_deg", "Face tilt [°]", 0, 5), ("wobble_dir_deg", "Face tilt dir. [°]", 0, 360)]),
    ("Chip", [("gap", "Gap to package [mm]", 0, 5), ("chip_x", "Offset x [mm]", -3, 3),
              ("chip_y", "Offset y [mm]", -3, 3)]),
    ("Shaft tilt", [("tilt_deg", "Tilt [°]", 0, 3), ("tilt_dir_deg", "Tilt direction [°]", 0, 360),
                    ("pivot_mm", "Mount to magnet [mm]", 0, 120)]),
    ("Shaft", [("shaft_gap", "Distance [mm]", 0, 15), ("shaft_d", "Diameter [mm]", 3, 10)]),
    ("Screws", [("circle_d", "Circle [mm]", 13, 30), ("recess", "Head below face [mm]", -2, 8),
                ("head_d", "Head diameter [mm]", 3, 8), ("head_h", "Head height [mm]", 1, 4),
                ("screw_d", "Thread diameter [mm]", 1.5, 4), ("screw_len", "Length [mm]", 3, 25)]),
]


def _value_box_class():
    from matplotlib.widgets import TextBox

    class _ValueBox(TextBox):
        """TextBox without its full-window redraws (they make the window unresponsive).

        Matplotlib's TextBox redraws the whole figure synchronously on hover, on every click anywhere
        (once per box) and on each text change. Here only a box that is being edited reacts, and the
        redraw is deferred with draw_idle.
        """

        def _motion(self, event):          # no hover colour
            pass

        def stop_typing(self):
            if not self.capturekeystrokes:  # click elsewhere while not editing this box: nothing to do
                return
            self._on_stop_typing()
            self._on_stop_typing = None
            self.capturekeystrokes = False
            self.cursor.set_visible(False)
            self.ax.figure.canvas.draw_idle()
            if self.eventson:
                self._observers.process("submit", self.text)

        def _rendercursor(self):
            canvas = self.ax.figure.canvas
            draw, canvas.draw = canvas.draw, canvas.draw_idle
            try:
                super()._rendercursor()
            finally:
                canvas.draw = draw

    return _ValueBox


def ValueBox(*args, **kwargs):
    return _value_box_class()(*args, **kwargs)


# Axis labels for sweeps: "Group: label" from the slider list
LABELS = {k: f"{g}: {lab}" for g, items in SLIDERS for k, lab, *_ in items}


class App:
    def __init__(self, rp, mount, config, base_dir):
        import matplotlib.pyplot as plt
        from matplotlib.widgets import Button, CheckButtons, Slider
        self.plt, self.config, self.base_dir = plt, config, base_dir
        self.pf = plot_format(config)
        self.rp, self.mount, self.rotor, self.quiet = rp, mount, None, False
        self.fig = plt.figure(figsize=(19, 10.5))
        self.fig.canvas.manager.set_window_title("AS5047P magnet simulation")
        self.sliders, self.boxes = {}, {}
        y = 0.975
        for group, items in SLIDERS:
            self.fig.text(0.012, y - 0.004, group, fontsize=12, weight="bold")
            y -= 0.024
            for key, label, lo, hi in items:
                v = float(getattr(rp if key in ROTOR_KEYS else mount, key))
                ax = self.fig.add_axes([0.105, y - 0.006, 0.092, 0.017])
                # values from config.yaml outside the slider range widen it
                s = Slider(ax, label, min(lo, v), max(hi, v), valinit=v)
                s.label.set_fontsize(10)
                s.valtext.set_visible(False)
                box = ValueBox(self.fig.add_axes([0.201, y - 0.008, 0.04, 0.021]), "", initial=f"{v:.2f}",
                               textalignment="right")
                box.text_disp.set_fontsize(10)
                s.on_changed(lambda val, k=key: self.slider_moved(k, val))
                box.on_submit(lambda text, k=key: self.value_entered(k, text))
                self.sliders[key], self.boxes[key] = s, box
                y -= 0.0262
        ax = self.fig.add_axes([0.012, y - 0.045, 0.2, 0.05])
        ax.set_axis_off()
        self.checks = CheckButtons(ax, ["Steel shaft", "Steel screws"], [rp.shaft_steel, rp.screw_steel])
        self.checks.on_clicked(lambda _l: self.changed("steel"))
        y -= 0.075
        self.buttons = []
        for i, name in enumerate(PRESETS):
            b = Button(self.fig.add_axes([0.012 + (i % 2) * 0.1, y - (i // 2) * 0.035, 0.095, 0.03]), name)
            b.on_clicked(lambda _e, n=name: self.preset(n))
            self.buttons.append(b)
        y -= 0.075
        for i, (name, fn) in enumerate((("Save full rotation", self.save_rotation),
                                        ("Shaft distance sweep", self.shaft_sweep))):
            b = Button(self.fig.add_axes([0.012 + i * 0.1, y, 0.095, 0.03]), name)
            b.on_clicked(lambda _e, f=fn: f())
            self.buttons.append(b)
        gs = self.fig.add_gridspec(2, 2, left=0.27, right=0.99, top=0.85, bottom=0.07, wspace=0.18, hspace=0.3)
        self.ax_geo, self.ax_err = self.fig.add_subplot(gs[0, 0]), self.fig.add_subplot(gs[0, 1])
        self.ax_gap, self.ax_amp = self.fig.add_subplot(gs[1, 0]), self.fig.add_subplot(gs[1, 1])
        self.text = self.fig.text(0.27, 0.885, "", fontsize=10, family="monospace", va="bottom")
        self.timer = self.fig.canvas.new_timer(interval=250)
        self.timer.single_shot = True
        self.timer.add_callback(self.update)
        self.update()

    def changed(self, _key):
        if not self.quiet:
            self.timer.stop()
            self.timer.start()

    def slider_moved(self, key, val):
        """Slider -> input box. Sets the text directly: TextBox.set_val redraws the whole window."""
        box = self.boxes[key]
        if not box.capturekeystrokes:
            box.text_disp.set_text(f"{val:.2f}")
        self.changed(key)

    def value_entered(self, key, text):
        """Input box (Enter or leaving the box) -> slider. Widens the slider for values outside its range."""
        s = self.sliders[key]
        try:
            val = float(text.replace(",", "."))
            if not np.isfinite(val):
                raise ValueError
        except ValueError:
            self.slider_moved(key, s.val)   # restore the old value
            return
        if val == s.val:
            return
        if val < s.valmin or val > s.valmax:
            s.valmin, s.valmax = min(s.valmin, val), max(s.valmax, val)
            s.ax.set_xlim(s.valmin, s.valmax)
        s.set_val(val)

    def read(self):
        r = {k: s.val for k, s in self.sliders.items() if k in ROTOR_KEYS}
        m = {k: s.val for k, s in self.sliders.items() if k in MOUNT_KEYS}
        shaft, screws = self.checks.get_status()
        return magsim.with_changes(self.rp, shaft_steel=shaft, screw_steel=screws, **r), \
            magsim.with_changes(self.mount, **m)

    def preset(self, name):
        self.quiet = True
        for k, v in PRESETS[name].items():
            self.sliders[k].set_val(v)
        self.quiet = False
        self.update()

    def update(self):
        self.rp, self.mount = self.read()
        if self.rotor is None or self.rotor.p != self.rp:
            self.text.set_text("solving ...")
            self.fig.canvas.draw_idle()
            self.fig.canvas.flush_events()
            self.rotor = Rotor(self.rp)
        res = compute(self.rotor, self.mount, 72)
        for ax in (self.ax_geo, self.ax_err, self.ax_gap, self.ax_amp):
            ax.clear()
        self.draw_geometry()
        if res is None:
            self.text.set_text("The screw heads touch the magnet: increase the circle or reduce the head.")
            self.fig.canvas.draw_idle()
            return
        self.text.set_text("\n".join(summary_lines(res, self.rp, self.mount)))
        pf = self.pf
        for c, t in res.items():
            a = np.append(t.angle_deg, 360.0)
            self.ax_err.plot(a, np.append(t.err_deg, t.err_deg[0]), color=COLORS[c],
                             label=f"{c}: 1/rev ±{t.harmonic(1):.2f}°, 2/rev ±{t.harmonic(2):.2f}°")
            self.ax_amp.plot(a, np.append(t.amp_mT, t.amp_mT[0]), color=COLORS[c],
                             label=f"{c}: {t.mean_mT:.1f} mT, spread {t.spread_pct:.1f} %")
        apply_style(pf, self.ax_err, "Shaft angle [°]", "Error [°]", "Error over one turn", x_step=45)
        apply_style(pf, self.ax_amp, "Shaft angle [°]", "Amplitude [mT]", "Amplitude over one turn (MAG)", x_step=45)
        for ax in (self.ax_err, self.ax_amp):
            ax.set_xlim(0, 360)
        g_max = max(5.0, float(np.ceil(self.mount.gap + 0.5)))
        gaps = np.linspace(0, g_max, int(round(g_max / 0.2)) + 1)
        for c in res:
            ch = self.rotor.charges(c)
            self.ax_gap.plot(gaps, [sense(ch, magsim.with_changes(self.mount, gap=g), 24).mean_mT for g in gaps],
                             color=COLORS[c], label=c)
        self.ax_gap.axhspan(35, 70, color="#A8A8A8", alpha=0.25, lw=0)
        self.ax_gap.axvline(self.mount.gap, color="#000000", lw=0.8, ls="--")
        apply_style(pf, self.ax_gap, "Gap magnet to package [mm]", "Field [mT]", "Field vs. gap (35..70 mT shaded)")
        self.ax_gap.set_xlim(gaps[0], gaps[-1])
        self.ax_gap.set_ylim(bottom=0)
        self.fig.canvas.draw_idle()

    def draw_geometry(self):
        """Side view in the lab x/z plane at shaft angle 0, to scale."""
        from matplotlib.patches import Polygon
        rp, m, ax = self.rp, self.mount, self.ax_geo
        Rt = magsim.tilt_matrix(m.tilt_deg, m.tilt_dir_deg)
        piv = np.array([0, 0, -m.pivot_mm])

        def poly(xz, **kw):
            pts = np.array([[x, 0.0, z] for x, z in xz])
            lab = piv + (pts - piv) @ Rt.T
            ax.add_patch(Polygon(lab[:, [0, 2]], closed=True, **kw))

        rect = lambda x0, x1, z0, z1: [(x0, z0), (x1, z0), (x1, z1), (x0, z1)]
        steel = lambda on: dict(facecolor="#7F7F7F" if on else "#D9D9D9", edgecolor="none")
        top = -rp.h - rp.shaft_gap
        poly(rect(-rp.shaft_d / 2, rp.shaft_d / 2, top - rp.shaft_len, top), **steel(rp.shaft_steel))
        for x, a in ((rp.circle_d / 2, 1.0), (-rp.circle_d / 4, 0.45)):
            z0 = -rp.recess
            poly(rect(x - rp.head_d / 2, x + rp.head_d / 2, z0 - rp.head_h, z0), alpha=a, **steel(rp.screw_steel))
            poly(rect(x - rp.screw_d / 2, x + rp.screw_d / 2, z0 - rp.head_h - rp.screw_len, z0 - rp.head_h),
                 alpha=a, **steel(rp.screw_steel))
        mx = rp.magnet_x
        poly(rect(mx - rp.D / 2, mx, -rp.h, 0), facecolor="tab:blue", edgecolor="none", label="Magnet S")
        poly(rect(mx, mx + rp.D / 2, -rp.h, 0), facecolor="tab:red", edgecolor="none", label="Magnet N")
        ax.add_patch(Polygon([(m.chip_x - 2.5, m.gap), (m.chip_x + 2.5, m.gap), (m.chip_x + 2.5, m.gap + 1.0),
                              (m.chip_x - 2.5, m.gap + 1.0)], facecolor="#262626", label="AS5047P"))
        ax.plot([m.chip_x - magsim.HALL_R, m.chip_x + magsim.HALL_R], [m.gap + magsim.DIE_DEPTH] * 2, "o",
                color="tab:green", ms=4, label="Hall sensors")
        axis = piv + np.outer([0, m.pivot_mm + 8], Rt @ [0, 0, 1])
        ax.plot(axis[:, 0], axis[:, 2], color="#000000", lw=0.8, ls="-.", label="Rotation axis")
        ax.plot([], [], color="#7F7F7F", lw=6, label="Steel")
        apply_style(self.pf, ax, "x [mm]", "z [mm]", "Side view at 0° (to scale)")
        ax.set_aspect("equal")
        ax.set_xlim(-16, 16)
        ax.set_ylim(-22, max(5.0, m.gap + 3.0))

    def save_rotation(self):
        self.text.set_text("saving one full turn ...")
        self.fig.canvas.draw_idle()
        self.fig.canvas.flush_events()
        rotation_outputs(self.rp, self.mount, self.config, self.base_dir)
        self.update()

    def shaft_sweep(self):
        self.text.set_text("shaft distance sweep, one solve per point ...")
        self.fig.canvas.draw_idle()
        self.fig.canvas.flush_events()
        sweep_outputs(self.rp, self.mount, self.config, self.base_dir, "shaft_gap", 0, 15, 16)
        self.update()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("config", nargs="?", type=Path, default=DEFAULT_CONFIG, help="YAML config (default: config.yaml)")
    parser.add_argument("--set", action="append", metavar="NAME=VALUE", help="override a parameter (repeatable)")
    parser.add_argument("--rotation", action="store_true", help="save one full turn (CSV and images)")
    parser.add_argument("--steps", type=int, default=360, help="angle steps for --rotation (default 360)")
    parser.add_argument("--sweep", nargs=4, metavar=("NAME", "START", "STOP", "N"), help="sweep one parameter")
    parser.add_argument("--no-gui", action="store_true", help="print the results, no window")
    parser.add_argument("--no-show", action="store_true", help="save images without opening windows")
    args = parser.parse_args()
    if args.config != DEFAULT_CONFIG and not args.config.is_file():
        parser.error(f"config file not found: {args.config}")
    config = load_config(args.config)
    base_dir = args.config.resolve().parent
    rp, mount = params_from(config, args.set)
    batch = args.rotation or args.sweep or args.no_gui
    show = batch and config.get("show_plot", True) and not args.no_show
    if batch and not show:
        import matplotlib
        matplotlib.use("Agg")

    if args.rotation:
        rotation_outputs(rp, mount, config, base_dir, args.steps, show)
    if args.sweep:
        k, a, b, n = args.sweep
        sweep_outputs(rp, mount, config, base_dir, k, float(a), float(b), int(n), show)
    if args.no_gui and not (args.rotation or args.sweep):
        t0 = time.perf_counter()
        res = compute(Rotor(rp), mount, 72)
        if res is None:
            raise SystemExit("The screw heads touch the magnet: increase circle_d or reduce head_d.")
        for line in summary_lines(res, rp, mount):
            print(line)
        print(f"({time.perf_counter() - t0:.2f} s)")
    if not batch:
        import matplotlib.pyplot as plt
        App(rp, mount, config, base_dir)
        plt.show()


if __name__ == "__main__":
    sys.exit(main())
