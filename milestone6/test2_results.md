# Milestone 6 hardware test 2 (2026-12-10, 15:29): main result

Recording: `recordings/2026-12-10_15-29-05_test2.csv`, 33.1 s, 10 elbow curls, recorded in app.py with the twin panel.
Sensor A = forearm (/dev/cu.usbserial-1130), sensor B = upper arm (-1140). The twin angle is the same whichever sensor is on which segment.

| | Result |
| --- | --- |
| Sample rate | A and B both 100 Hz. A dropped about 16 samples in 9 short gaps (20-40 ms); B dropped none. |
| Reps, live twin (2 IMUs) | **10 / 10** |
| Reps, single-sensor counter (A) | **10 / 10**, all "ok" |
| Reps, twin re-run offline from the CSV | 10 / 10 |
| Twin peak elbow angle per rep | 131-138°, mean 134.4° ± 2.0° |
| Forearm tilt peak per rep (1 IMU) | 120-127° |
| Twin minus forearm tilt, whole recording | mean +3.4°, RMS 5.9°, max 15.6° |
| Upper-arm (B) movement during the set | 3-21° |

**Interpretation:** the forearm-only tilt reads about 9° lower than the twin at the top of each curl. That's because the upper arm also swings back during the curl, by up to about 20°. A single sensor can't separate that upper-arm swing from the elbow bend. The twin can, because it measures the forearm relative to the upper arm.
Limits: there's no goniometer reference yet, so this shows that the two methods agree and how they differ, not absolute accuracy. Forearm twist also adds to the twin angle.

Plot: `test2_twin_angle.png`
