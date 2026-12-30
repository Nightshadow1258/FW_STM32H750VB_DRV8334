# AS5047P magnet simulation

Field, angle error and amplitude of the AS5047P encoder over one shaft turn, with a steel motor shaft,
three steel screws around the magnet, shaft tilt around the motor mounting surface, and magnet and chip
offsets.

## Setup

Needs Python 3 with tkinter (for the window). Once, in this folder:

```sh
cd tools/magnet_sim
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
.venv/bin/python test_magsim.py      # optional: checks the model, ends with "all checks passed"
```

## Start

```sh
.venv/bin/python magnet_sim.py
```

This opens the window with the values from `config.yaml`.

## How to use it

**Window**

- **Left:** sliders for magnet, chip, shaft tilt, shaft and screws. To enter an exact value, click the box
  beside the slider, type the value and press Enter (a comma works as the decimal point, too). Values
  outside the slider range are accepted and widen the slider. The checkboxes switch the steel of
  shaft and screws on or off, and the buttons below load common magnets (8x1 N42, 8x3 N38, 8x3.5 SmCo,
  6x2.5 N35).
- **Top:** summary per steel case: field, change caused by the steel, amplitude spread, peak error, and
  the once- and twice-per-turn parts of the error.
- **Side view:** the setup to scale, with the tilted rotation axis.
- **Error over one turn:** compare with the measured error over the angle.
- **Amplitude over one turn:** compare with MAG from `mps magnet`.
- **Field vs. gap:** the datasheet range 35..70 mT is shaded, and the dashed line is the current gap.
- **Save full rotation:** writes one turn in 1° steps (CSV and images) to `output/`.
- **Shaft distance sweep:** field and error for shaft distances of 0..15 mm. This takes a few seconds.

Changes to tilt, chip position and gap update at once. Changes to the magnet, shaft or screws need a new
steel solve, which takes about 1.5 s.

**Reproducing a measurement**

1. Set magnet, gap and screws as built (or put them in `config.yaml`).
2. Compare the error pattern with the measured one:
   - twice per turn: move `chip_x/y` or `tilt_deg` until the size matches;
   - once per turn: add `magnet_x/y` or `wobble_deg`.
3. The pattern only shows the kind of misalignment, not its direction on the rig: try both signs.
4. Save the result with **Save full rotation**, or set the values in `config.yaml` and run
   `--rotation` for the documentation.

## Command line
.venv/bin/python magnet_sim.py                                  # window with sliders
.venv/bin/python magnet_sim.py config.yaml --rotation --no-show # one full turn: CSV and images in output/
.venv/bin/python magnet_sim.py --no-gui --set tilt_deg=0.5      # print the results
.venv/bin/python magnet_sim.py --sweep chip_x 0 2 9             # sweep one parameter: table, CSV, image
.venv/bin/python test_magsim.py                                 # model checks
```

`config.yaml` holds all parameters and the plot format (Documentation/Plots/PLOT_STYLE.md).
`--set name=value` overrides any parameter of `RotorParams` or `MountParams` in `magsim.py`.

Full turn outputs (`--rotation`, or "Save full rotation" in the window), 1° steps, for every steel case:

| File | Content |
|---|---|
| `<name>_rotation.csv` | per case and angle: error, amplitude, Hall signals X/Y, field at the chip centre; parameters as `#` lines |
| `<name>_error_vs_angle.png` | error over the shaft angle, like the measured plot |
| `<name>_amplitude_vs_angle.png` | amplitude over the shaft angle (compare with `mps magnet`) |
| `<name>_hall_signals.png` | Hall signals X/Y and error |

The error is the measured angle minus the shaft angle, with the mean removed. The amplitude is the size
of the Hall signals; on the sensor it shows up as MAG (the sensor's AGC is not modelled).

## Parameters

| Group | Parameter | Meaning |
|---|---|---|
| Magnet | `D`, `h`, `Br` | Diameter, thickness, remanence |
| | `magnet_x`, `magnet_y` | Magnet mounted beside the shaft axis |
| | `wobble_deg`, `wobble_dir_deg` | Magnet face tilted against the shaft axis |
| Chip | `gap` | Magnet face to package surface |
| | `chip_x`, `chip_y` | Chip beside the motor axis |
| Shaft tilt | `tilt_deg`, `tilt_dir_deg` | Rotation axis tilted against the mount normal |
| | `pivot_mm` | Mounting surface (pivot) below the magnet face |
| Shaft | `shaft_steel`, `shaft_gap`, `shaft_d`, `shaft_len` | Steel shaft behind the magnet |
| Screws | `screw_steel`, `circle_d`, `head_d`, `head_h`, `screw_d`, `screw_len`, `recess` | 3 screws at 120°, `recess` = head top below the magnet face |

## Which pattern means what

| Cause | Error pattern | Amplitude |
|---|---|---|
| Chip beside the axis (`chip_x/y`) | twice per turn | twice per turn |
| Shaft tilt (`tilt_deg`) | twice per turn, like a chip offset of about pivot distance × sin(tilt) | twice per turn |
| Magnet off-centre (`magnet_x/y`) alone | almost none: the whole field turns with the shaft | constant |
| Magnet off-centre plus chip offset or tilt | adds once per turn | once per turn |
| Magnet face tilt (`wobble_deg`) plus offset | once per turn | once per turn |

## Model

- Diametric disc magnet as surface charge Br·cos(φ) on its rim.
- Steel: linear, relative permeability 1000, no saturation, solved with surface charges
  (boundary element method). Magnet, shaft and screws turn together, so the steel is solved once per
  geometry; tilt, chip position and rotation only change where the field is evaluated.
- Sensor: 4 Hall points on a 1.1 mm radius, 0.236 mm below the package surface (datasheet DS000324,
  figure 44), signals = difference of the vertical field of opposite points.
- Checked against a steel sphere (analytic) and a steel plate (image theory), both within 1 %.

Not included: motor can and rotor magnets, other steel parts, steel saturation and remanence, sensor
offset and gain errors, AGC, noise.
