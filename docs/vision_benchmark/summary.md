# Stereo distance benchmark

Rig: STEREO rig baseline 10.0 cm, f 190.0 px, fB 19.00 px*m, 320x240, lens z 0.780 m, pitch 19.9deg, floor seen from 0.75 m, top row 1.00 m high at 1 m, rectification none (already rectified)  (backend sgbm)

| surface | 0.5 m | 1 m | 2 m | 3 m | 4 m | mean bias | worst case |
|---|---|---|---|---|---|---|---|
| plain wall | blind (0% of 38400 px) | -1 cm @ 0% | -3 cm @ 0% | +5 cm @ 0% | -22 cm @ 0% | -5 cm | -22 cm |
| corner (90°, plain) | – | +1 cm @ 5% | +2 cm @ 6% | +1 cm @ 6% | -10 cm @ 6% | -2 cm | -10 cm |
| closed door (recessed) | blind (0% of 38400 px) | blind (0% of 29120 px) | blind (0% of 20000 px) | blind (0% of 16320 px) | +1 cm @ 6% | +1 cm | +1 cm |
| textured box | -0 cm @ 99% | -0 cm @ 100% | +1 cm @ 99% | +12 cm @ 99% | -12 cm @ 100% | +0 cm | +12 cm |
| waist-high table | -0 cm @ 12% | +0 cm @ 7% | +3 cm @ 19% | +80 cm @ 18% | +40 cm @ 26% | +25 cm | +80 cm |

cell = median error (measured − true, same pixels) @ share of target pixels that got a depth.

Hunch (reads 0.3–0.6 m too close): 0 of 19 graded poses .
Blind (<20% valid): plain_wall@0.5m, plain_wall@1m, plain_wall@2m, plain_wall@3m, plain_wall@4m, corner@1m, corner@2m, corner@3m, corner@4m, doorway@0.5m, doorway@1m, doorway@2m, doorway@3m, doorway@4m, obj_table@0.5m, obj_table@1m, obj_table@2m, obj_table@3m.
Poses where the robot was tilted or still moving: none.
Textured wall: skipped, the shipped world has no textured wall (only the speckled obstacle props).
