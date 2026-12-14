# Milestone 6 hardware test 1 (2026-12-10, 15:23)

Recording: `recordings/2026-12-10_15-23-24_test1.csv`, 35.6 s, recorded in app.py with the twin panel.
Sensor A = forearm (/dev/cu.usbserial-1130), sensor B = upper arm (-1140).
(The twin angle is the same whichever sensor is on which segment.)

- Data: 3560 samples per sensor, both at 100.0 Hz, 0 gaps. A and B samples were never more than 34 ms apart.
- 11 curls are visible in the angle trace.
- Single-sensor rep counter (sensor A, Milestone 4 thresholds): 11 reps. Reps 1-10 ok, rep 11 RUSHED.
- Twin, live in the app: 10 reps logged (flexion events for all 11 curls, but no extension event for the 11th).
- Twin, re-analysed offline from the CSV (reference = first sample, arm straight): 11 reps. Event times match the live log within about 0.05 s.
  The live calibration pose was not saved in this file, so the reason for the missing 11th extension can't be checked.
  app.py now writes the twin calibration into the file header.
- Twin elbow angle vs sensor A tilt from tare: mean difference +1.2°, RMS 4.6°, max 12.5°. Peak twin angles were 126-131°.
  The upper-arm sensor tilted at most 13.7°. The twin removes that upper-arm movement, and the single-sensor tilt can't.

Plot: `test1_twin_angle.png`
