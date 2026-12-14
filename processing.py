"""
processing.py  -  Milestones 3, 4, 5: signal processing, rep counting, fatigue
==============================================================================

Each step is its own small class or function, so it can be explained
(and tested) on its own. All of them are CAUSAL: they only use the current
and past samples, so they work live, sample by sample.

1. GyroBiasCalibrator  - gyro bias removal
   A gyroscope at rest does not read exactly 0 deg/s; the small constant
   offset is the "bias". We hold the sensor still for ~2 s, average the
   gyro readings, and subtract that average from every later reading.
   If the sensor moved during those 2 s (readings spread too much), the
   calibration is rejected and must be repeated.

2. LowPassFilter  - 2nd-order Butterworth low-pass, causal
   Human limb movement is slow (well under 5 Hz); sensor noise and
   vibration are faster. A low-pass filter keeps the slow part and
   removes the fast part. Butterworth = as flat as possible in the
   pass-band (no ripple). It is implemented as one "biquad" (2 poles),
   with coefficients from the bilinear transform with pre-warping:
       K = tan(pi * fc / fs)
       b0 = K^2 / (1 + sqrt(2) K + K^2),  b1 = 2 b0,  b2 = b0
       a1 = 2 (K^2 - 1) / (1 + sqrt(2) K + K^2)
       a2 = (1 - sqrt(2) K + K^2) / (1 + sqrt(2) K + K^2)
   Trade-off: a lower cutoff gives a smoother signal but more delay
   (at 5 Hz the delay is roughly 45 ms; at 2 Hz roughly 110 ms).
   The cutoff can be changed live (slider) without resetting the filter.

3. NeutralTare + tilt_from_neutral  - limb angle relative to neutral
   The IM948's quaternion q rotates sensor axes into the world frame
   (checked on our own recordings: R(q)^T * [0,0,g] matches the measured
   accelerometer to within ~0.1 m/s^2). So the direction of gravity seen
   by the sensor is the third row of R(q):
       g_s = [2(xz - wy), 2(yz + wx), 1 - 2(x^2 + y^2)]
   "Tare" stores g_s while the limb is in its neutral position. The limb
   angle is then the angle between the current g_s and the stored one.
   Why gravity and not yaw: with the magnetometer off, yaw slowly drifts,
   but the gravity direction does not, so this angle does not drift.
   Limitation: rotation about the vertical axis is invisible to it. That
   is fine for elbow curls and knee extensions, which move against gravity.

4. RepCounter  - rep detection with hysteresis (Milestone 4)
   A rep starts when the filtered angle rises above UPPER and is finished
   when it falls back below LOWER. Two thresholds instead of one
   (hysteresis) stop sensor noise near a single threshold from counting
   one rep twice. A rep is also ignored if it comes less than
   MIN_REP_GAP_S after the previous one. For each rep we report its ROM
   (peak minus the lowest angle before it), its top angle, and its tempo
   (time up, time down, total). Flags:
     partial = the top angle stayed below PARTIAL_PEAK_DEG
     rushed  = average angular speed (degrees up + degrees down, divided
               by the rep time) above RUSHED_DPS. Speed, not just time,
               because a partial rep is also short in time without
               being rushed.
   The default values were tuned offline on 4 recorded sets of 10 elbow
   curls (normal, slow, fast, partial): see offline_analysis.py.

5. fatigue_trend  - first reps of the set vs last reps (Milestone 5)
   Compares the mean ROM and mean lifting time of the first and last
   third of the set (up to 3 reps each). A shrinking ROM or a slower
   lift is a sign of fatigue. The warning limits are first guesses.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

Vec3 = Tuple[float, float, float]
Quat = Tuple[float, float, float, float]


# ---------------------------------------------------------------- 1 --
class GyroBiasCalibrator:
    """Average the gyro over `duration_s` while the sensor is still."""

    MAX_STD_DPS = 1.5        # spread above this = the sensor was moving

    def __init__(self, duration_s: float = 2.0, fs: float = 100.0) -> None:
        self.n_needed = int(duration_s * fs)
        self.samples: List[Vec3] = []
        self.running = False
        self.bias: Vec3 = (0.0, 0.0, 0.0)
        self.message = "not calibrated"

    def start(self) -> None:
        self.samples = []
        self.running = True
        self.message = "calibrating: hold still..."

    @property
    def progress(self) -> float:
        return len(self.samples) / self.n_needed if self.running else 1.0

    def feed(self, gyro: Vec3) -> Optional[bool]:
        """Add one raw gyro sample. Returns None while collecting, then
        True (bias accepted) or False (sensor moved, bias unchanged)."""
        if not self.running:
            return None
        self.samples.append(gyro)
        if len(self.samples) < self.n_needed:
            return None
        self.running = False
        n = len(self.samples)
        mean = tuple(sum(s[i] for s in self.samples) / n for i in range(3))
        std = [math.sqrt(sum((s[i] - mean[i]) ** 2 for s in self.samples) / n) for i in range(3)]
        if max(std) > self.MAX_STD_DPS:
            self.message = f"moved during calibration (spread {max(std):.1f} dps), try again"
            return False
        self.bias = mean                                  # type: ignore[assignment]
        self.message = "bias {:+.2f} {:+.2f} {:+.2f} dps".format(*mean)
        return True

    def correct(self, gyro: Vec3) -> Vec3:
        return (gyro[0] - self.bias[0], gyro[1] - self.bias[1], gyro[2] - self.bias[2])


# ---------------------------------------------------------------- 2 --
class LowPassFilter:
    """2nd-order causal Butterworth low-pass for `n` channels at once
    (Direct Form II transposed: two state values per channel)."""

    def __init__(self, cutoff_hz: float, fs: float = 100.0, n: int = 1) -> None:
        self.fs = fs
        self.n = n
        self.z1: Optional[List[float]] = None   # filter state, per channel
        self.z2: Optional[List[float]] = None
        self.last_y: Optional[List[float]] = None
        self.set_cutoff(cutoff_hz)

    def set_cutoff(self, cutoff_hz: float) -> None:
        # Keep below Nyquist (fs/2) or the bilinear transform breaks down
        self.cutoff = min(max(cutoff_hz, 0.05), 0.45 * self.fs)
        k = math.tan(math.pi * self.cutoff / self.fs)
        norm = 1.0 / (1.0 + math.sqrt(2.0) * k + k * k)
        self.b0 = k * k * norm
        self.b1 = 2.0 * self.b0
        self.b2 = self.b0
        self.a1 = 2.0 * (k * k - 1.0) * norm
        self.a2 = (1.0 - math.sqrt(2.0) * k + k * k) * norm
        # The old internal state does not fit the new coefficients and would
        # cause a big spike. Restart "settled" at the current output instead,
        # so the filtered line continues smoothly from where it was.
        if getattr(self, "last_y", None) is not None:
            self._settle(self.last_y)

    def _settle(self, x: Sequence[float]) -> None:
        """Set the state as if the input had been constant at x forever."""
        self.z2 = [v * (self.b2 - self.a2) for v in x]
        self.z1 = [v * (self.b1 - self.a1) + z2 for v, z2 in zip(x, self.z2)]

    def reset(self) -> None:
        self.z1 = self.z2 = None
        self.last_y = None

    def __call__(self, x: Sequence[float]) -> List[float]:
        if self.z1 is None or self.z2 is None:
            # Start "already settled" at the first value, so the output
            # does not ramp up from 0 (no start-up transient).
            self._settle(x)
        y = []
        for i, v in enumerate(x):
            out = self.b0 * v + self.z1[i]
            self.z1[i] = self.b1 * v - self.a1 * out + self.z2[i]
            self.z2[i] = self.b2 * v - self.a2 * out
            y.append(out)
        self.last_y = y
        return y


# ---------------------------------------------------------------- 3 --
def gravity_in_sensor(q: Quat) -> Vec3:
    """Unit 'up' direction expressed in sensor axes, from the quaternion
    (third row of the rotation matrix R(q), q = w, x, y, z)."""
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z) or 1.0
    w, x, y, z = w / n, x / n, y / n, z / n
    return (2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y))


def angle_between(u: Vec3, v: Vec3) -> float:
    """Angle between two vectors [deg], numerically safe."""
    dot = u[0] * v[0] + u[1] * v[1] + u[2] * v[2]
    cross = (u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0])
    return math.degrees(math.atan2(math.sqrt(sum(c * c for c in cross)), dot))


class NeutralTare:
    """Stores the gravity direction at the neutral limb position."""

    def __init__(self) -> None:
        self.reference: Optional[Vec3] = None

    def set(self, q: Quat) -> None:
        self.reference = gravity_in_sensor(q)

    def angle(self, q: Quat) -> float:
        """Angle from neutral [deg], 0..180. NaN until tared."""
        if self.reference is None:
            return float("nan")
        return angle_between(gravity_in_sensor(q), self.reference)


# ----------------------------------------------------- all together --
@dataclass
class Processed:
    device_ms: int
    angle_raw: float          # deg from neutral, unfiltered
    angle: float              # deg from neutral, low-pass filtered
    gyro_raw: Vec3            # bias-corrected, unfiltered [deg/s]
    gyro: Vec3                # bias-corrected, filtered
    accel_raw: Vec3           # [m/s^2]
    accel: Vec3               # filtered


class SensorProcessor:
    """Runs all Milestone 3 steps on one sensor's samples, in order:
    bias correction -> tare angle -> low-pass filter."""

    def __init__(self, fs: float = 100.0, cutoff_hz: float = 5.0) -> None:
        self.calibrator = GyroBiasCalibrator(fs=fs)
        self.tare = NeutralTare()
        self.lp_gyro = LowPassFilter(cutoff_hz, fs, 3)
        self.lp_accel = LowPassFilter(cutoff_hz, fs, 3)
        self.lp_angle = LowPassFilter(cutoff_hz, fs, 1)
        self.last_quat: Optional[Quat] = None
        self.tare_requested = False

    def set_cutoff(self, hz: float) -> None:
        for f in (self.lp_gyro, self.lp_accel, self.lp_angle):
            f.set_cutoff(hz)

    def request_tare(self) -> None:
        """Tare on the next sample (thread-safe enough: just sets a flag)."""
        self.tare_requested = True

    def process(self, device_ms: int, accel: Vec3, gyro: Vec3, quat: Quat) -> Processed:
        self.calibrator.feed(gyro)                 # no-op unless calibrating
        if self.tare_requested:
            self.tare.set(quat)
            self.lp_angle.reset()                  # restart the angle filter at 0
            self.tare_requested = False
        self.last_quat = quat
        g = self.calibrator.correct(gyro)
        a_raw = self.tare.angle(quat)
        a_filt = self.lp_angle([a_raw])[0] if not math.isnan(a_raw) else float("nan")
        return Processed(device_ms, a_raw, a_filt, g, tuple(self.lp_gyro(g)),
                         accel, tuple(self.lp_accel(accel)))


# ---------------------------------------------------------------- 4 --
# Tuned in Milestone 4 on 4 recorded sets of elbow curls (100 Hz, 5 Hz
# low-pass, sensor A); run offline_analysis.py to reproduce. What we saw:
#   lowest top angle of any rep: 47 deg; highest bottom between reps: 23 deg
#     -> UPPER/LOWER sit between them; any UPPER 30-46 and LOWER 24-38
#        gave the same counts, so 40/30 is in the middle of a safe range.
#   top angle: partial reps 47-76 deg, full reps 82-103 deg -> 80
#   average speed: fast reps 127-144 deg/s, all others 48-108 -> 115
#   fastest rep-to-rep time 1.5 s -> MIN_REP_GAP_S 0.8 is only a safety net
REP_UPPER_DEG = 40.0        # angle must rise above this to start a rep
REP_LOWER_DEG = 30.0        # ... and fall below this to finish it
START_MARGIN_DEG = 5.0      # rep starts when the angle leaves bottom + this
MIN_REP_GAP_S = 0.8         # ignore a new rep sooner than this after the last
PARTIAL_PEAK_DEG = 80.0     # top angle below this = partial rep
RUSHED_DPS = 115.0          # average speed above this [deg/s] = rushed


@dataclass
class Rep:
    number: int
    t_start: float            # time of the lowest angle before the rep [s]
    t_peak: float             # time of the highest angle [s]
    t_end: float              # time the angle fell back below LOWER [s]
    start_deg: float          # lowest angle before the rep
    peak_deg: float           # highest angle in the rep
    end_deg: float            # angle when the rep was finished (~ LOWER)
    partial: bool
    rushed: bool

    @property
    def rom_deg(self) -> float:
        """Range of motion: from the bottom of the rep to its top."""
        return self.peak_deg - self.start_deg

    @property
    def up_s(self) -> float:
        return self.t_peak - self.t_start

    @property
    def down_s(self) -> float:
        return self.t_end - self.t_peak

    @property
    def duration_s(self) -> float:
        return self.t_end - self.t_start

    @property
    def speed_dps(self) -> float:
        """Average angular speed [deg/s]: degrees travelled up and back
        down, divided by the rep time."""
        travelled = (self.peak_deg - self.start_deg) + (self.peak_deg - self.end_deg)
        return travelled / max(self.duration_s, 1e-3)


class RepCounter:
    """Causal rep counter: feed it one (time, filtered angle) pair at a time.

    Two states:
      "down" - the limb is near neutral. We remember the lowest angle (and
               its time) as the start of the next rep. When the angle goes
               above `upper`, the rep has begun -> state "up".
      "up"   - we track the highest angle. When the angle falls below
               `lower`, the rep is complete -> report it, back to "down".
    """

    def __init__(self, upper: float = REP_UPPER_DEG, lower: float = REP_LOWER_DEG,
                 min_gap_s: float = MIN_REP_GAP_S,
                 partial_peak: float = PARTIAL_PEAK_DEG,
                 rushed_dps: float = RUSHED_DPS) -> None:
        assert upper > lower, "upper threshold must be above the lower one"
        self.upper, self.lower = upper, lower
        self.min_gap_s = min_gap_s
        self.partial_peak = partial_peak
        self.rushed_dps = rushed_dps
        self.reset()

    def reset(self) -> None:
        self.state = "down"
        self.reps: List[Rep] = []
        self.min_deg, self.t_min = float("inf"), 0.0     # bottom before the rep
        self.max_deg, self.t_max = -float("inf"), 0.0    # top of the rep
        self.last_peak_t = -float("inf")

    @property
    def count(self) -> int:
        return len(self.reps)

    def update(self, t: float, angle: float) -> Optional[Rep]:
        """Returns the finished Rep on the sample that completes it, else None."""
        if math.isnan(angle):
            return None
        if self.state == "down":
            if angle < self.min_deg:
                self.min_deg = angle
            # The rep "starts" when the limb leaves the bottom: the last
            # moment the angle was within START_MARGIN_DEG of the lowest
            # angle. (Using the exact minimum would count resting time at
            # the bottom as part of the rep.)
            if angle <= self.min_deg + START_MARGIN_DEG:
                self.t_min = t
            if angle > self.upper and t - self.last_peak_t >= self.min_gap_s:
                self.state = "up"
                self.max_deg, self.t_max = angle, t
            return None

        # state == "up"
        if angle > self.max_deg:
            self.max_deg, self.t_max = angle, t
        if angle >= self.lower:
            return None
        rep = Rep(number=self.count + 1, t_start=self.t_min, t_peak=self.t_max,
                  t_end=t, start_deg=self.min_deg, peak_deg=self.max_deg,
                  end_deg=angle, partial=self.max_deg < self.partial_peak,
                  rushed=False)
        rep.rushed = rep.speed_dps > self.rushed_dps
        self.reps.append(rep)
        self.last_peak_t = self.t_max
        self.state = "down"
        self.min_deg, self.t_min = angle, t      # start looking for the next bottom
        return rep


# ---------------------------------------------------------------- 5 --
# Fatigue trend (Milestone 5). When a muscle tires, the patient usually
# (a) can't lift as far, so the ROM shrinks, and (b) lifts more slowly.
# We compare the average of the FIRST few reps of the set with the LAST
# few. Kept deliberately simple, and NOT tuned yet: we have no recording
# of a tired set, so these two limits are first guesses to check later.
FATIGUE_MIN_REPS = 6          # need at least this many reps to compare
FATIGUE_ROM_DROP_PCT = 15.0   # ROM fell by more than this %  -> warn
FATIGUE_SLOWER_PCT = 30.0     # lifting took this % longer  -> warn


@dataclass
class FatigueTrend:
    k: int                    # reps averaged at each end of the set
    rom_first: float          # mean ROM of the first k reps [deg]
    rom_last: float           # mean ROM of the last k reps [deg]
    up_first: float           # mean lifting time of the first k reps [s]
    up_last: float            # mean lifting time of the last k reps [s]

    @property
    def rom_change_pct(self) -> float:
        return 100.0 * (self.rom_last - self.rom_first) / max(self.rom_first, 1e-6)

    @property
    def up_change_pct(self) -> float:
        return 100.0 * (self.up_last - self.up_first) / max(self.up_first, 1e-6)

    @property
    def warning(self) -> Optional[str]:
        """A short message if the set looks fatigued, else None."""
        out = []
        if self.rom_change_pct < -FATIGUE_ROM_DROP_PCT:
            out.append(f"ROM down {-self.rom_change_pct:.0f}%")
        if self.up_change_pct > FATIGUE_SLOWER_PCT:
            out.append(f"lifting {self.up_change_pct:.0f}% slower")
        return ", ".join(out) or None


def fatigue_trend(reps: Sequence[Rep]) -> Optional[FatigueTrend]:
    """First third of the set vs last third (at most 3 reps each).
    None until there are FATIGUE_MIN_REPS reps."""
    if len(reps) < FATIGUE_MIN_REPS:
        return None
    k = min(3, len(reps) // 3)
    mean = lambda xs: sum(xs) / len(xs)
    first, last = reps[:k], reps[-k:]
    return FatigueTrend(k, mean([r.rom_deg for r in first]), mean([r.rom_deg for r in last]),
                        mean([r.up_s for r in first]), mean([r.up_s for r in last]))
