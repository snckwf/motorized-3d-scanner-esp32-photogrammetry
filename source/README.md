# Source

`motorized_3d_scanner.py` builds every printed part and the full assembly. It needs Python with [CadQuery](https://cadquery.readthedocs.io/).

```
pip install cadquery
python motorized_3d_scanner.py
```

The optional phone stand has its own script, which reuses a few functions of the first one:

```
python phone_stand.py
```

`stand_pose.py` holds the arch geometry: run it to print slide position, head tilt and true distance for each value of the scale.

The parameters are at the top of each file, in millimetres, with Italian comments: screws, bearing, motor, gears, electronics, console, backdrop, arch, stops, rails and phone clamp. The output goes to `build/stl` and `build/step`, next to the script, with the same file names used in `stl/` and `step/`. The parts are already oriented for printing.

The part names inside the generated `build/step/assembly.step` and `build/step/phone_stand_assembly.step` are Italian; the ready-made files in `step/` have English names. The ready-made stand assembly also shows the scanner.

Last modified: 27/12/2026
