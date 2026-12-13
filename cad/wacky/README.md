# Wacky desk fan

A 3D-printed enclosure for a 120 x 25 mm, 12 V fan. The fan rides in a **pod**,
the pod tilts in a **neck**, and the neck sits on a **body** that holds the
PCB, display, buttons and sensor. The body has standard 1/4"-20 camera threads
underneath and on one side, so it screws onto a tripod, a clamp or the printed
desk dock.

Parts are generated with [build123d](https://github.com/gumyr/build123d).

## Build

From the `cad/` folder:

```
python -m venv .venv
.venv/Scripts/python.exe -m pip install -r requirements.txt
```

Then run these in order, each with `.venv/Scripts/python.exe wacky/<file>`:

1. `accessories.py`: guard and bellmouth in one part, and the vanes
2. `pod.py`: the fan's enclosure
3. `shoe.py`: the thumb knob
4. `body.py`: body, back panel and neck
5. `desk_dock.py`: the desk foot

Output goes to `out/wacky/`. Only the print files and one full assembly
(`ASSEMBLY_desk.step`) are in git; the scripts recreate the rest. `out/creative/` holds input geometry and is only
read. Each script checks its own clearances, overhangs and bed fit, and stops
with an error if one fails.

## Print

Everything prints as exported, with no supports. Suggested: 3 walls, 0.25 mm
layers, 20% gyroid, 4 top and bottom layers.

| STL | part |
|---|---|
| `pod_PRINT.stl` | fan enclosure, rim down |
| `intake_PRINT.stl` | guard and bellmouth |
| `vanes_screw_PRINT.stl` | airflow vanes |
| `body_PRINT.stl` | electronics body, front face down |
| `back_PRINT.stl` | vented back panel |
| `neck_PRINT.stl` | tilt fork |
| `knob_PRINT.stl` | thumb knob |
| `desk_dock_PRINT.stl` | desk foot, 126 x 150 x 16.5 mm |
| `../console/display_clip_PRINT.stl` | display clip, print two |

Print the tilt coupon first (`tilt_coupon_fork_v2_PRINT.stl`,
`tilt_coupon_keel_PRINT.stl` and the knob) to check the insert fit and that the
joint holds. `parts/display_coupon.py` makes a similar test for the display.

## Hardware

- Fan and intake: 4 x M4 x 40 screws
- Vanes: 4 x M3 x 8 screws into 4 x M3 x 5 heat-set inserts in the pod
- Tilt joint: 1 x M4 x 30 hex bolt epoxied into the knob, 1 x M4 x 8 heat-set
  insert, 1 x M4 flat washer between knob and arm
- Body: 18 x M3 x 5 heat-set inserts. M3 x 6 screws for the PCB, back panel and
  button boards (M3 x 8 bottoms out in the back); M3 x 8 for the neck and
  display clips
- Camera threads: 2 x 1/4"-20 hex nuts, trapped in the body
- Desk dock: 1 x 1/4"-20 x 3/4" socket-head screw, 4 x 12 mm rubber feet

## Electronics

The body fits the fan PCB in `trial_vega/` in the top folder (64 x 56 mm), an HT16K33 0.54"
4-digit display, two buttons, an SHT31 sensor and a small wiring board. See
`display_sensor_wiring.html` in the top folder for the wiring.

## Limits

- Tilt range is 50 degrees down to 90 up.
- The DC jack's height is assumed to be 6.5 mm above the PCB. Check the opening
  against your own jack and plug.
- Masses and friction in the balance checks are estimates.

## Note on the shoe

`shoe.py` also exports a `shoe` part from an earlier quick-release version.
Only its knob is used now; `joints.py` is there because `shoe.py` needs it.
