# Milestone 4: offline rep counting, validation

Data: 4 sets of elbow curls recorded on 2026-12-07 with the app (two IM948 sensors, 100 Hz, 0 dropped samples). Analysis uses sensor A; sensor B gives the same rep counts. Settings: 5 Hz low-pass, start rep > 40°, finish rep < 30°, partial if top angle < 80°, rushed if average speed > 115°/s.

## Expected vs detected

| Set | Planned reps | Detected reps | Flagged partial | Flagged rushed | Mean ROM (°) | Mean rep time (s) | Mean speed (°/s) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Normal | 10 | 10 | 1 (rep 1, top 66°) | 0 | 71.3 | 1.59 | 80 |
| Slow | 10 | 10 | 0 | 0 | 92.6 | 2.78 | 58 |
| Fast | 10 (+1 extra) | 11 → first 10 kept | 0 | 10 of 10 | 81.5 | 1.03 | 135 |
| Partial | 10 | 10 | 10 of 10 | 0 | 62.5 | 1.19 | 82 |

Note on the fast set: 11 curls were actually performed (one extra by mistake, confirmed by the subject), and the counter detected all 11, so detection was correct on every set (41 of 41 reps performed were detected, no false counts). The extra 11th rep is excluded from the set statistics with `--max-reps 10`.

Note on the normal set: rep 1 only reached 66° (the other nine reached 82–91°), so the partial flag on it reflects a genuinely shorter first rep.

## Robustness

- Any start threshold from 30° to 46° and finish threshold from 24° to 38° gives the same counts on all four sets (both sensors).
- Margins: lowest rep top 47°, highest bottom between reps 23°. Partial tops 47–76° vs full tops 82–103°. Fast speeds 127–144°/s vs all other reps 48–108°/s.
- Sensor B (same forearm) reads about 4–5° higher at the top of each rep; with the same 80° rule it flags 9 of 10 partial reps (one partial rep reached 80.2° on B). The partial threshold depends on sensor placement and the person, so in the live app it should be set from a reference full rep.

## Limitations

- Tuned and tested on the same 4 recordings from one person (no separate test set yet).
- Ground truth is the planned number of reps, not video-counted.
- Both sensors moved together in these recordings (both appear to be on the forearm), so these are forearm angles from a straight-arm neutral, not a true 2-sensor elbow angle (Milestone 6).

Plots: `curl_normal_reps.png`, `curl_fast_reps.png`. Full per-rep tables: `offline_results.txt` (made with `python3 offline_analysis.py recordings/*.csv --max-reps 10`).
