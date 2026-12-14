# IM948 Rehab Monitor

Real-time rehab exercise monitor using two IM948 IMUs on macOS (Python 3.9+).

## Get the files (macOS)

```
git clone https://github.com/vidhiiijainn/IMU_Rehab_Monitor.git ~/Downloads/rehab_monitor
```

(Or on GitHub: **Code → Download ZIP**, unzip, and rename the folder to `rehab_monitor` inside Downloads.) Then follow **Install** and **One-time setup** below.

## Folders

| Folder | What's in it |
| --- | --- |
| `milestone1/` | Milestone 1 connection tests (`imu_connection_test.py`, `dual_imu_test.py`, `imu_probe.py`) |
| `milestone4/` | Offline rep-counting plots, results and `validation.md` |
| `milestone5/` | Screenshots of the live rep panel and replay mode |
| `milestone6/` | Digital twin screenshots, test results, and the unused upper-arm version |
| `recordings/` | Example two-sensor CSV recordings (twin test 1 and test 2) |
| `reports/` | Preliminary update and final paper (PDF, Overleaf source, analysis scripts) |

## Files

| File | What it does |
| --- | --- |
| `imu_reader.py` | IM948 protocol (from the vendor `im948_CMD` demo code) and the `SensorReader` background thread: one thread per sensor, which puts samples on a queue |
| `processing.py` | Milestone 3: gyro bias calibration, causal 2nd-order Butterworth low-pass (adjustable cutoff), tare and angle from neutral. Milestone 4: `RepCounter` (hysteresis rep detection, ROM, tempo, partial/rushed flags) with the tuned thresholds. Milestone 5: `fatigue_trend` (first reps vs last reps of a set) |
| `recorder.py` | Writes samples from both sensors to one CSV per recording |
| `offline_analysis.py` | Milestone 4: counts reps in recorded CSVs with the same code, prints a per-rep table and a validation summary, and can save a plot |
| `app.py` | Live dashboard (PySide6 + pyqtgraph): angle from neutral, angular rate and acceleration for sensor A and B (raw and filtered), processing controls, a Record button, and (Milestone 5) the live rep counter panel |
| `replay.py` | Milestone 5: plays a recorded CSV back through the app as if the sensors were live (`python3 app.py --replay ...`) |
| `requirements.txt` | Python packages to install |
| `Start Rehab Monitor.command` | Double-click launcher for macOS (starts `app.py`) |
| `digital_twin.py` | Milestone 6: `ElbowMotionTracker` (elbow angle from two quaternions, rep events) and `ArmTwin` (the arm drawing) |
| `twin_app.py` | Milestone 6: live digital twin window. Reads both sensors, feeds the tracker, shows the arm, angle, reps and an angle plot |
| `Start Digital Twin.command` | Double-click launcher for macOS (starts `twin_app.py`) |

## Install (once)

```
python3 -m pip install --user --upgrade pip
python3 -m pip install --user -r requirements.txt
```

## One-time setup for the double-click launcher

Files downloaded from the internet aren't allowed to run until you allow them. Type these three lines in Terminal once:

```
cd ~/Downloads/rehab_monitor
chmod +x "Start Rehab Monitor.command"
xattr -c "Start Rehab Monitor.command"
```

(`chmod +x` marks the file as a program; `xattr -c` removes the "downloaded from the internet" flag.) If macOS still says it "cannot be opened", right-click the file in Finder, choose **Open**, then **Open** again. You only have to do this once.

## Run

**Double-click `Start Rehab Monitor.command`** in Finder. A Terminal window opens (Python needs it; leave it open), then the dashboard.

You don't need to type port names. The app finds the sensors' USB ports by itself, because the IM948 cables use CH340 adapters, and connects to them:

- Plug the sensors in before or after starting the app. It checks every 1.5 s and connects within about 3 s.
- **Sensor A** is the port with the lower number, **Sensor B** the other one. Which is which depends on the USB socket, so if they're swapped, swap the cables.
- If a cable is unplugged, that sensor shows "unplugged, waiting for it..." and reconnects by itself when you plug it back in.
- Keep the sensors still for 2 seconds after they connect (gyro calibration).

To close it, close the dashboard window; the Terminal window can then be closed too.

From Terminal, the same thing is `python3 app.py`. To choose ports yourself instead: `python3 app.py --manual` (then pick them and press **Connect**), or `python3 app.py --ports /dev/cu.usbserial-1130 /dev/cu.usbserial-1140 --connect`.

Type a label (e.g. `elbow_curl_set1`), press **Record**, do the exercise, and press **Stop**.
The file is saved as `recordings/<date>_<time>_<label>.csv`.

## Signal processing controls (Milestone 3)

- **Gyro calibration** runs automatically for 2 s after Connect, so keep the sensors still. Press **Calibrate gyro** to repeat it. If a sensor moved, the status line says so and the old bias is kept.
- **Tare** sets the current position as 0°. Put the limb in its neutral position (e.g. arm straight for curls), then press it.
- **Low-pass cutoff** slider: 0.5 to 20 Hz. A lower cutoff is smoother but lags more (about 45 ms at 5 Hz, 120 ms at 2 Hz).
- **Show raw**: faded thin lines show the raw signal, bold lines the filtered one.

The angle from neutral is the angle between the gravity direction now and at tare, computed from the sensor's fused quaternion. It doesn't drift with yaw, but it can't see rotation about the vertical axis.

## CSV format

Lines starting with `#` describe the recording: ports, cutoff, gyro bias and tare at start, and later events such as `# t=12.300 tare A`. The data columns are always the raw sensor values, so recordings can be re-processed later. Then there is one row per sample:

`t_s, sensor, device_ms, ax_m_s2, ay_m_s2, az_m_s2, gx_dps, gy_dps, gz_dps, qw, qx, qy, qz, angX_deg, angY_deg, angZ_deg`

- `t_s`: seconds since Record was pressed (shared clock for A and B)
- `device_ms`: the sensor's own clock (best for timing within one sensor)

```python
import pandas as pd
df = pd.read_csv("recordings/....csv", comment="#")
a = df[df.sensor == "A"]
```

## Sensor settings used

Set by the app at connect time (vendor command 0x12): 100 Hz reports, 6-axis fusion (magnetometer off, so magnetic fields indoors don't disturb it), and the vendor demo's default filter settings. The sensor sends nothing until it gets the wake (0x03) and start-reporting (0x19) commands, which the app sends automatically.

## Offline rep analysis (Milestone 4)

`offline_analysis.py` runs a recorded CSV through the same processing as the live app, sample by sample: angle from neutral (using the tare saved in the file) -> 5 Hz low-pass -> `RepCounter`.

```
cd ~/Downloads/rehab_monitor
python3 -m pip install --user matplotlib
python3 offline_analysis.py recordings/*.csv
python3 offline_analysis.py recordings/*curl_normal*.csv --plot curl_normal_reps.png
```

How a rep is counted: a rep starts when the filtered angle rises above **40°** and ends when it falls back below **30°**. Using two thresholds (hysteresis) stops noise near one threshold from counting a rep twice. For each rep it reports the top angle, the ROM (top minus the bottom before it), the time up, the time down and the average speed.

| Flag | Rule | Why this value |
| --- | --- | --- |
| partial | top angle below 80° | partial reps topped out at 47–76°, full reps at 82–103° |
| rushed | average speed above 115°/s (degrees up + down ÷ rep time) | fast reps 127–144°/s, all others 48–108°/s |

Speed is used for "rushed" instead of rep time alone, because partial reps are also short in time without being rushed. Any start threshold from 30° to 46° and finish threshold from 24° to 38° gave the same counts on our 4 recordings, so 40°/30° is in the middle of a safe range. Results are in `milestone4/validation.md`.

## Live rep monitor (Milestone 5)

The panel on the right of the dashboard counts reps while you exercise, using the same `RepCounter` and thresholds as the offline analysis (start above 40°, finish below 30°), on the filtered angle of **sensor A** (forearm). "Count reps on" switches it to sensor B.

How to use it for a set:

1. Hold the arm straight (neutral) and press **Tare**.
2. Press **New set (reset count)**.
3. Do the set. Optionally type a label and press **Record** first.

What it shows:

- **Big number**: reps so far. Under it: "lifting... top so far 63°" during a rep, or "at rest" between reps.
- **Banner** for the last rep: green "Good rep", amber "PARTIAL rep, lift higher" (top below 80°), red "RUSHED rep, slow down" (average speed above 115°/s). It stays until the next rep.
- **Last rep**: top angle, ROM, time up / down, rep time, speed. **This set**: reps, how many were partial or rushed, mean ROM and rep time.
- **ROM per rep** bars (blue good, amber partial, red rushed), and the **fatigue trend** from 6 reps on: mean ROM and lifting time of the first 3 reps vs the last 3. It says "Possible fatigue" if the ROM fell by more than 15% or lifting got more than 30% slower. These two limits are first guesses: none of our recordings has a tired set yet.
- Dashed lines on the angle plot mark the 40° and 30° thresholds.

If you record, each finished rep is also written into the CSV as a `#` line, e.g. `# t=5.205 rep A 2: top 81.5 deg, ROM 74.5 deg, ... ok`, and pressing New set writes `# t=... new set`.

### Testing without the sensors (replay)

```
cd ~/Downloads/rehab_monitor
python3 app.py --replay recordings/curl_normal.csv
python3 app.py --replay recordings/curl_fast.csv --speed 2
```

The recording plays back at its real speed (or `--speed` times faster) through the whole dashboard, using the tare saved in the file. Replaying the 4 Milestone 4 recordings gave exactly the same reps, angles and flags as `offline_analysis.py` (normal 10 with rep 1 partial, slow 10, fast 11 all rushed, partial 10 all partial).

## Elbow digital twin, two sensors (Milestone 6)

The twin is also a panel inside the main Rehab Monitor (`python3 app.py`), between the plots and the rep counter. Press **Calibrate twin (arm straight)** with the arm straight. The panel then shows the arm, the elbow angle and its own rep count. Untick **Digital twin** at the top to hide it. The standalone window below (`twin_app.py`) still works too. Run only one of the two at a time, because both need the same USB ports.

Sensor A goes on the upper arm and sensor B on the forearm. Each sensor's fused quaternion gives its orientation, and the elbow angle is the rotation of the forearm relative to the upper arm, `q_rel = conj(q_upper) ⊗ q_forearm`, measured from a calibrated pose with the arm straight (0°). Because it is relative, it does not matter if the whole body turns or leans.

```
cd ~/Downloads/rehab_monitor
python3 twin_app.py
```

Or double-click `Start Digital Twin.command` (it needs the same one-time `chmod +x` and `xattr -c` steps as the other launcher).

1. Plug in both sensors. The app finds the two ports by itself (A = lower port number). To choose them yourself: `python3 twin_app.py --ports PORT_A PORT_B`.
2. Straighten the arm, hold still, press **Calibrate (arm straight)**.
3. Do curls. A rep counts when the elbow bends past the flexion target (default 120°) and then straightens below the extension target (default 20°). Both targets can be changed in the window.

To record, type a label and press **● Record**, then **■ Stop**. Every raw sample from both sensors is saved to `recordings/<date>_<time>_<label>.csv`, the same format as the main monitor. The calibration and every flexion and extension event are saved as `#` lines. Press Calibrate before Record, so the file starts with the calibration and `--replay` can reuse it. If a sensor's cable comes loose, the app shows which sensor was lost and reconnects it when the port comes back.

An earlier try that also moved the upper arm (from sensor A's tilt) and had separate elbow and upper-arm calibration is kept in `milestone6/upper_arm_version/`. It is not used.

Swapping A and B does not change the angle (the rotation from A to B has the same size as from B to A), so it does not matter which cable is in which USB socket.

Without sensors: `python3 twin_app.py --demo` (simulated curls, 0 to 140° every 4 s), or `python3 twin_app.py --replay recordings/X.csv` for a recording that has both sensors.

Limitation: the angle is the total relative rotation, so twisting the forearm (turning the palm) also adds to it. Keep the palm facing the same way during the curl.

