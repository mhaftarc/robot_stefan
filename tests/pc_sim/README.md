# PC simulator for line tracking

Tests `components/autonomy/autonomy.c` on a PC, no robot needed (task B11).
It simulates a differential drive car with the 5 line sensors and drives it on 7 test tracks.

## Run (from the repo root)

```
mkdir -p out
gcc -O2 -Wall -Wextra -Icomponents/autonomy/include -Icomponents/common/include \
    tests/pc_sim/sim.c components/autonomy/autonomy.c -lm -o sim
./sim
python tests/pc_sim/plot.py      # optional, needs matplotlib, makes out/summary.png
```

Try other parameters: `./sim kp ki kd base_speed` (for example `./sim 0.5 0 0.04 0.6`).

## Tests

| test | what it checks |
|---|---|
| straight_offset | starts beside the line and slightly turned, must find it and follow |
| s_curve | gentle curves left and right |
| corner_90 | sharp 90 degree corner |
| gap_4cm | 4 cm hole in the line |
| oval_3laps | 3 laps without losing the line (like SC1) |
| oval_noise | same, with 1% of the sensor readings flipped |
| oval_tight | 3 laps with radius 15 cm curves |

PASS = the track is finished. A run fails if the sensor bar gets more than 5 cm from the line
or if the time runs out.

## Assumed robot numbers (top of sim.c, replace with measured values)

max wheel speed 0.40 m/s, wheel base 13 cm, sensor bar 7 cm in front of the axle,
line width 1.9 cm, motor time constant 0.08 s, motor dead zone 0.15.
The sensor spacing (1.1 cm) is from Kuba's notes.
