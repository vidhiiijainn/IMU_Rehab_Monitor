"""Two-IMU elbow motion tracking and a simple live arm digital twin.

Sensor A is mounted on the upper arm and Sensor B on the forearm. The angle
is the change in relative orientation from a calibrated, fully extended pose.
This is intended as a prototype visualization and cueing aid; sensor mounting
and clinical range-of-motion validation are still required.
"""

from __future__ import annotations

import math
from collections import deque
from statistics import median
from typing import Optional, Sequence, Tuple

from pyqtgraph.Qt import QtCore, QtGui, QtWidgets

Quat = Tuple[float, float, float, float]


def _normalize(q: Sequence[float]) -> Quat:
    norm = math.sqrt(sum(v * v for v in q))
    if norm < 1e-9:
        raise ValueError("Cannot use a zero-length orientation quaternion")
    return tuple(v / norm for v in q)  # type: ignore[return-value]


def _conjugate(q: Quat) -> Quat:
    return (q[0], -q[1], -q[2], -q[3])


def gravity_in_sensor(q: Sequence[float]) -> Tuple[float, float, float]:
    """Direction of "up" (world z) seen in the sensor's own axes.

    q rotates sensor -> world, so this is R(q)^T * (0, 0, 1), i.e. the
    third row of the rotation matrix. It only depends on tilt, never on
    heading, so the slow heading (yaw) drift of a 6-axis IMU cannot affect it.
    Same method as processing.py's angle from neutral (checked on hardware
    in Milestone 3: 91.1 deg for a 90 deg tilt)."""
    w, x, y, z = _normalize(q)
    return (2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y))


def _multiply(a: Quat, b: Quat) -> Quat:
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    )


class ElbowMotionTracker:
    """Estimate elbow flexion from the relative orientations of two IMUs."""

    def __init__(self, flexion_target: float = 120.0,
                 extension_target: float = 20.0) -> None:
        self.reference: Optional[Quat] = None
        self.upper_gravity_ref: Optional[Tuple[float, float, float]] = None   # arm hanging down
        self.upper_level_axis: Optional[Tuple[float, float, float]] = None   # from the "arm level" point
        self._recent_upper: deque = deque(maxlen=5)
        self.flexion_target = flexion_target
        self.extension_target = extension_target
        self.reset_repetition_state()

    @staticmethod
    def relative_orientation(upper_arm: Sequence[float],
                             forearm: Sequence[float]) -> Quat:
        # IMU quaternions rotate sensor axes into the world frame. The
        # conjugate of A multiplied by B gives B's orientation relative to A.
        return _normalize(_multiply(_conjugate(_normalize(upper_arm)),
                                    _normalize(forearm)))

    def calibrate(self, upper_arm: Sequence[float], forearm: Sequence[float]) -> None:
        """Step 1: arm hanging straight down at the side, elbow straight.
        Sets elbow = 0 deg and upper arm = 0 deg (and forgets a level point)."""
        self.calibrate_elbow(upper_arm, forearm)
        self.calibrate_upper_down(upper_arm)

    def calibrate_elbow(self, upper_arm: Sequence[float], forearm: Sequence[float]) -> None:
        """Elbow only: the current elbow pose becomes 0 deg (straight).
        Works with the arm in any position; resets the rep count."""
        self.reference = self.relative_orientation(upper_arm, forearm)
        self.reset_repetition_state()

    def calibrate_upper_down(self, upper_arm: Sequence[float]) -> None:
        """Upper arm only: hanging straight down = 0 deg."""
        self.upper_gravity_ref = gravity_in_sensor(upper_arm)
        self.upper_level_axis = None
        self._recent_upper = deque(maxlen=5)

    def calibrate_upper_level(self, upper_arm: Sequence[float]) -> bool:
        """Optional second point: upper arm raised forward to level = 90 deg.

        With two points the motion plane is known, so the angle gets a sign
        (forward +, backward -) and sideways movement no longer counts fully.
        Returns False if the arm was not raised far enough (< 30 deg) from
        the 'down' point to define the plane."""
        if self.upper_gravity_ref is None:
            return False
        e1 = self.upper_gravity_ref
        g = gravity_in_sensor(upper_arm)
        along = sum(a * b for a, b in zip(g, e1))
        v = tuple(gi - along * ei for gi, ei in zip(g, e1))
        size = math.sqrt(sum(x * x for x in v))
        if size < 0.5:                                # sin(30 deg)
            return False
        self.upper_level_axis = tuple(x / size for x in v)   # type: ignore[assignment]
        self._recent_upper = deque(maxlen=5)
        return True

    def upper_arm_angle(self, upper_arm: Sequence[float]) -> Optional[float]:
        """How far the upper arm is raised from hanging down [deg], from
        sensor A's tilt (gravity direction), median of the last 5 samples.

        One point (down only): the angle between "up" seen by sensor A now
        and when hanging. Size only: forward, back or sideways are all +.
        Two points (down + level): the gravity vector is projected onto the
        plane through the two calibration poses, angle = atan2, so forward
        is +, backward is -, and 90 = level."""
        if self.reference is None:
            return None
        g_now = gravity_in_sensor(upper_arm)
        if self.upper_gravity_ref is None:          # e.g. replay of a file: first sample = hanging
            self.upper_gravity_ref = g_now
        e1 = self.upper_gravity_ref
        along = sum(a * b for a, b in zip(g_now, e1))
        if self.upper_level_axis is None:
            value = math.degrees(math.acos(max(-1.0, min(1.0, along))))
        else:
            across = sum(a * b for a, b in zip(g_now, self.upper_level_axis))
            value = math.degrees(math.atan2(across, along))
        self._recent_upper.append(value)
        return float(median(self._recent_upper))

    def reset_repetition_state(self) -> None:
        self.reps = 0
        self.next_target = "flexion"
        self._recent_angles = deque(maxlen=5)
        self._candidate_frames = 0

    def angle(self, upper_arm: Sequence[float], forearm: Sequence[float]) -> Optional[float]:
        """Return relative rotation magnitude from the calibrated pose [deg]."""
        if self.reference is None:
            return None
        current = self.relative_orientation(upper_arm, forearm)
        delta = _normalize(_multiply(_conjugate(self.reference), current))
        # q and -q encode the same rotation; abs(w) yields the shortest angle.
        w = min(1.0, max(0.0, abs(delta[0])))
        return math.degrees(2.0 * math.acos(w))

    def update(self, upper_arm: Sequence[float],
               forearm: Sequence[float]) -> Tuple[Optional[float], Optional[str]]:
        """Filter a paired sample and report a flexion/extension threshold event."""
        raw_angle = self.angle(upper_arm, forearm)
        if raw_angle is None:
            return None, None
        self._recent_angles.append(raw_angle)
        smooth_angle = float(median(self._recent_angles))

        reached = (smooth_angle >= self.flexion_target if self.next_target == "flexion"
                   else smooth_angle <= self.extension_target)
        self._candidate_frames = self._candidate_frames + 1 if reached else 0
        if self._candidate_frames < 2:
            return smooth_angle, None

        event = self.next_target
        if event == "flexion":
            self.next_target = "extension"
        else:
            self.next_target = "flexion"
            self.reps += 1
        self._candidate_frames = 0
        return smooth_angle, event


class ArmTwin(QtWidgets.QWidget):
    """A side-view figure whose right arm follows the estimated elbow angle.

    The person faces right. The upper arm hangs straight down from the
    shoulder (sensor A) and the forearm (sensor B) swings forward and up
    as the elbow bends: 0 deg = arm straight, 90 deg = forearm level.
    Everything is drawn on a fixed 360 x 300 "virtual canvas" that is scaled
    evenly to the widget, so the figure keeps its shape at any window size.
    """

    CANVAS_W, CANVAS_H = 360.0, 300.0

    # Colours
    SKIN = QtGui.QColor("#e8b48f")
    SKIN_SHADE = QtGui.QColor("#d39a74")
    OUTLINE = QtGui.QColor("#7a5236")
    SHIRT = QtGui.QColor("#4f7cac")
    SLEEVE = QtGui.QColor("#6f9bcb")
    SHIRT_DARK = QtGui.QColor("#3d6490")
    PANTS = QtGui.QColor("#3b4252")
    HAIR = QtGui.QColor("#3a2c25")
    IMU = QtGui.QColor("#2b3440")
    STRAP = QtGui.QColor("#1c1f24")

    # Body geometry on the virtual canvas
    SHOULDER = (178.0, 112.0)
    UPPER_ARM_LEN = 80.0
    FOREARM_LEN = 70.0

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.angle_deg: Optional[float] = None
        self.next_target = "flexion"
        self.reps = 0
        self.upper_arm_deg: Optional[float] = None   # None = upper arm hangs straight down
        self.setMinimumSize(220, 175)
        self.setMaximumHeight(190)

    def set_motion(self, angle_deg: Optional[float], next_target: str, reps: int,
                   upper_arm_deg: Optional[float] = None) -> None:
        """angle_deg = elbow angle; upper_arm_deg = how far the upper arm is
        raised forward from hanging down (None keeps it hanging)."""
        self.angle_deg = angle_deg
        self.upper_arm_deg = upper_arm_deg
        self.next_target = next_target
        self.reps = reps
        self.update()

    # ------------------------------------------------------------ helpers --
    @staticmethod
    def _limb_path(p0: QtCore.QPointF, p1: QtCore.QPointF, r0: float, r1: float,
                   front_bulge: float = 0.0, back_bulge: float = 0.0,
                   peak: float = 0.5) -> QtGui.QPainterPath:
        """A rounded, tapered limb from p0 (radius r0) to p1 (radius r1).

        The "front" side gets a muscle bulge of front_bulge (e.g. the
        biceps), the back side back_bulge; `peak` (0..1) is where along the
        limb the bulge is largest."""
        dx, dy = p1.x() - p0.x(), p1.y() - p0.y()
        length = math.hypot(dx, dy) or 1.0
        ux, uy = dx / length, dy / length          # along the limb
        fx, fy = uy, -ux                           # "front" normal
        exponent = math.log(0.5) / math.log(peak) if 0.0 < peak < 1.0 else 1.0
        front, back = [], []
        steps = 24
        for i in range(steps + 1):
            t = i / steps
            bump = math.sin(math.pi * t ** exponent)
            r = r0 + (r1 - r0) * t
            cx, cy = p0.x() + dx * t, p0.y() + dy * t
            rf = r + front_bulge * bump
            rb = r + back_bulge * bump
            front.append(QtCore.QPointF(cx + fx * rf, cy + fy * rf))
            back.append(QtCore.QPointF(cx - fx * rb, cy - fy * rb))
        body = QtGui.QPolygonF(front + back[::-1])
        path = QtGui.QPainterPath()
        path.addPolygon(body)
        path.closeSubpath()
        caps = QtGui.QPainterPath()
        caps.addEllipse(p0, r0, r0)
        caps.addEllipse(p1, r1, r1)
        return path.united(caps).simplified()

    def _draw_imu(self, painter: QtGui.QPainter, center: QtCore.QPointF,
                  direction_deg: float, limb_width: float, label: str) -> None:
        """A small IMU box with a strap around the limb."""
        painter.save()
        painter.translate(center)
        painter.rotate(direction_deg)
        strap = QtCore.QRectF(-limb_width / 2 - 1, -4, limb_width + 2, 8)
        painter.setPen(QtCore.Qt.PenStyle.NoPen)
        painter.setBrush(self.STRAP)
        painter.drawRoundedRect(strap, 2, 2)
        box = QtCore.QRectF(-9, -11, 18, 22)
        painter.setPen(QtGui.QPen(QtGui.QColor("#0f1317"), 1.2))
        painter.setBrush(self.IMU)
        painter.drawRoundedRect(box, 3, 3)
        painter.rotate(-direction_deg)                 # keep the letter upright
        painter.setPen(QtGui.QColor("#9fe3ff"))
        painter.setFont(QtGui.QFont("Arial", 9, QtGui.QFont.Weight.Bold))
        painter.drawText(QtCore.QRectF(-8, -8, 16, 16),
                         QtCore.Qt.AlignmentFlag.AlignCenter, label)
        painter.restore()

    # -------------------------------------------------------------- paint --
    def paintEvent(self, event) -> None:  # noqa: N802 - Qt event name
        painter = QtGui.QPainter(self)
        painter.setRenderHint(QtGui.QPainter.RenderHint.Antialiasing)
        width, height = self.width(), self.height()

        # Soft background gradient
        bg = QtGui.QLinearGradient(0, 0, 0, height)
        bg.setColorAt(0.0, QtGui.QColor("#f7f9fc"))
        bg.setColorAt(1.0, QtGui.QColor("#e6ecf3"))
        painter.fillRect(self.rect(), QtGui.QBrush(bg))

        # Scale the virtual canvas evenly into the space above the text strip
        text_h = 40.0
        scale = min(width / self.CANVAS_W, (height - text_h) / self.CANVAS_H)
        painter.save()
        painter.translate((width - self.CANVAS_W * scale) / 2.0, 4.0)
        painter.scale(scale, scale)
        P = QtCore.QPointF
        outline_pen = QtGui.QPen(self.OUTLINE, 1.6)
        outline_pen.setJoinStyle(QtCore.Qt.PenJoinStyle.RoundJoin)

        # ---- Legs / pants (cut off by the bottom of the picture)
        painter.setPen(QtGui.QPen(QtGui.QColor("#262b36"), 1.6))
        painter.setBrush(self.PANTS)
        painter.drawRoundedRect(QtCore.QRectF(138, 250, 78, 60), 10, 10)

        # ---- Torso (side view, chest to the right)
        torso = QtGui.QPainterPath()
        torso.moveTo(150, 100)
        torso.cubicTo(164, 90, 196, 90, 208, 102)       # top of shoulders
        torso.cubicTo(224, 118, 228, 160, 220, 198)     # chest
        torso.cubicTo(216, 225, 218, 245, 216, 262)     # belly to waist
        torso.lineTo(138, 262)
        torso.cubicTo(132, 220, 130, 160, 136, 125)     # back
        torso.cubicTo(139, 110, 144, 104, 150, 100)
        torso.closeSubpath()
        shirt = QtGui.QLinearGradient(132, 0, 228, 0)
        shirt.setColorAt(0.0, self.SHIRT_DARK)
        shirt.setColorAt(1.0, self.SHIRT)
        painter.setPen(QtGui.QPen(QtGui.QColor("#2f4e72"), 1.6))
        painter.setBrush(QtGui.QBrush(shirt))
        painter.drawPath(torso)
        painter.setPen(QtGui.QPen(QtGui.QColor("#2f4e72"), 1.2))
        painter.drawLine(P(139, 255), P(216, 255))      # shirt hem

        # ---- Neck
        neck = QtGui.QPainterPath()
        neck.moveTo(168, 70)
        neck.lineTo(190, 70)
        neck.cubicTo(190, 85, 192, 92, 194, 100)
        neck.lineTo(164, 100)
        neck.cubicTo(166, 90, 168, 82, 168, 70)
        neck.closeSubpath()
        painter.setPen(outline_pen)
        painter.setBrush(self.SKIN_SHADE)
        painter.drawPath(neck)

        # ---- Head in profile, facing right
        head = QtGui.QPainterPath()
        head.moveTo(160, 46)
        head.cubicTo(160, 18, 186, 10, 202, 24)         # crown to forehead
        head.cubicTo(208, 30, 208, 38, 207, 42)         # brow
        head.lineTo(214, 54)                            # nose
        head.lineTo(207, 57)
        head.cubicTo(208, 62, 207, 66, 205, 68)         # lips
        head.cubicTo(204, 74, 200, 80, 190, 80)         # chin / jaw
        head.cubicTo(178, 80, 166, 74, 162, 64)
        head.cubicTo(160, 58, 160, 52, 160, 46)
        head.closeSubpath()
        painter.setBrush(self.SKIN)
        painter.drawPath(head)

        hair = QtGui.QPainterPath()
        hair.moveTo(158, 58)
        hair.cubicTo(152, 30, 168, 10, 190, 12)
        hair.cubicTo(202, 13, 210, 22, 206, 32)
        hair.cubicTo(196, 26, 184, 26, 178, 32)
        hair.cubicTo(172, 38, 172, 50, 166, 60)
        hair.closeSubpath()
        painter.setPen(QtCore.Qt.PenStyle.NoPen)
        painter.setBrush(self.HAIR)
        painter.drawPath(hair)

        painter.setPen(outline_pen)                     # ear
        painter.setBrush(self.SKIN_SHADE)
        painter.drawEllipse(QtCore.QRectF(171, 42, 9, 14))
        painter.setPen(QtCore.Qt.PenStyle.NoPen)        # eye
        painter.setBrush(QtGui.QColor("#2a2a2a"))
        painter.drawEllipse(P(197, 44), 2.2, 2.2)
        painter.setPen(QtGui.QPen(self.HAIR, 2.2, QtCore.Qt.PenStyle.SolidLine,
                                  QtCore.Qt.PenCapStyle.RoundCap))
        painter.drawLine(P(193, 38), P(203, 38))        # eyebrow
        painter.setPen(QtGui.QPen(QtGui.QColor("#a05a4a"), 1.5,
                                  QtCore.Qt.PenStyle.SolidLine, QtCore.Qt.PenCapStyle.RoundCap))
        painter.drawLine(P(201, 64), P(206, 63))        # mouth

        # ---- Arm geometry. Directions are measured from straight down,
        # positive = forward (towards the face). The upper arm is raised by
        # upper_deg; the forearm adds the elbow angle on top of that.
        angle_deg = max(0.0, min(170.0, self.angle_deg or 0.0))
        upper_deg = max(-60.0, min(180.0, self.upper_arm_deg or 0.0))
        phi = math.radians(upper_deg)
        theta = math.radians(upper_deg + angle_deg)
        shoulder = P(*self.SHOULDER)
        ax, ay = math.sin(phi), math.cos(phi)           # upper-arm direction
        elbow = P(shoulder.x() + ax * self.UPPER_ARM_LEN, shoulder.y() + ay * self.UPPER_ARM_LEN)
        upper_dir_deg = -upper_deg                      # painter rotation for sensor A
        ux, uy = math.sin(theta), math.cos(theta)       # forearm direction
        wrist = P(elbow.x() + ux * self.FOREARM_LEN, elbow.y() + uy * self.FOREARM_LEN)
        forearm_dir_deg = math.degrees(math.atan2(uy, ux)) - 90.0

        flex = min(angle_deg, 120.0) / 120.0            # 0..1, biceps grows as it bends
        upper = self._limb_path(shoulder, elbow, 12.0, 9.0,
                                front_bulge=1.5 + 4.0 * flex, back_bulge=2.0, peak=0.45)
        forearm = self._limb_path(elbow, wrist, 9.0, 6.0,
                                  front_bulge=2.5, back_bulge=1.5, peak=0.3)

        skin_grad = QtGui.QLinearGradient(shoulder.x() - 16, 0, shoulder.x() + 22, 0)
        skin_grad.setColorAt(0.0, self.SKIN_SHADE)
        skin_grad.setColorAt(1.0, self.SKIN)

        painter.setPen(outline_pen)
        painter.setBrush(QtGui.QBrush(skin_grad))
        painter.drawPath(upper)

        # Hand: a closed fist at the end of the forearm, plus a thumb
        painter.save()
        painter.translate(wrist)
        painter.rotate(forearm_dir_deg)
        painter.setPen(outline_pen)
        painter.setBrush(self.SKIN)
        painter.drawRoundedRect(QtCore.QRectF(-8.5, 2, 17, 18), 6, 6)
        painter.setBrush(self.SKIN_SHADE)
        painter.drawRoundedRect(QtCore.QRectF(4.5, 4, 7, 11), 3.5, 3.5)   # thumb (front side)
        painter.setPen(QtGui.QPen(self.OUTLINE, 0.9))
        for y in (8.5, 12.5, 16.5):                                 # knuckle lines
            painter.drawLine(P(-7, y), P(-2, y))
        painter.restore()

        painter.setPen(outline_pen)
        painter.setBrush(self.SKIN)
        painter.drawPath(forearm)

        # Short sleeve over the top of the upper arm
        sleeve = self._limb_path(shoulder, P(shoulder.x() + ax * 28, shoulder.y() + ay * 28),
                                 15.0, 13.0, front_bulge=1.5, back_bulge=1.0)
        painter.setPen(QtGui.QPen(QtGui.QColor("#2f4e72"), 1.6))
        painter.setBrush(self.SLEEVE)
        painter.drawPath(sleeve)
        painter.setPen(QtGui.QPen(QtGui.QColor("#2f4e72"), 1.2))

        # Elbow-angle arc (helps the audience read the angle)
        if self.angle_deg is not None and angle_deg > 5.0:
            arc_r = 40.0
            painter.setPen(QtGui.QPen(QtGui.QColor("#e67e22"), 2.2,
                                      QtCore.Qt.PenStyle.DashLine, QtCore.Qt.PenCapStyle.RoundCap))
            painter.setBrush(QtCore.Qt.BrushStyle.NoBrush)
            rect = QtCore.QRectF(elbow.x() - arc_r, elbow.y() - arc_r, 2 * arc_r, 2 * arc_r)
            # Qt angles: 0 = right, positive = counter-clockwise; "down" = -90
            painter.drawArc(rect, int((-90 + upper_deg) * 16), int(angle_deg * 16))

        # IMU A on the upper arm, IMU B on the forearm
        self._draw_imu(painter, P(shoulder.x() + ax * 54, shoulder.y() + ay * 54),
                       upper_dir_deg, 21.0, "A")
        self._draw_imu(painter, P(elbow.x() + ux * self.FOREARM_LEN * 0.55,
                                  elbow.y() + uy * self.FOREARM_LEN * 0.55),
                       forearm_dir_deg, 16.0, "B")

        # Angle number next to the arc
        if self.angle_deg is not None and angle_deg > 5.0:
            mid = math.radians(upper_deg + angle_deg / 2.0)
            label = P(elbow.x() + math.sin(mid) * 68 - 20, elbow.y() + math.cos(mid) * 68 - 8)
            painter.setPen(QtGui.QColor("#b35400"))
            painter.setFont(QtGui.QFont("Arial", 11, QtGui.QFont.Weight.Bold))
            painter.drawText(QtCore.QRectF(label.x(), label.y(), 40, 16),
                             QtCore.Qt.AlignmentFlag.AlignCenter, f"{angle_deg:.0f}°")
        painter.restore()

        # ---- Text in widget pixels
        painter.setPen(QtGui.QColor("#243247"))
        painter.setFont(QtGui.QFont("Arial", 10, QtGui.QFont.Weight.DemiBold))
        painter.drawText(QtCore.QRectF(8, 7, width - 16, 20),
                         QtCore.Qt.AlignmentFlag.AlignLeft, "DIGITAL TWIN")
        angle_text = "Elbow angle: --" if self.angle_deg is None else f"Elbow angle: {self.angle_deg:.0f}°"
        if self.upper_arm_deg is not None:
            angle_text += f"   |   Upper arm raised: {self.upper_arm_deg:.0f}°"
        painter.setFont(QtGui.QFont("Arial", 9))
        painter.drawText(QtCore.QRectF(8, height - 34, width - 16, 16),
                         QtCore.Qt.AlignmentFlag.AlignLeft, angle_text)
        painter.drawText(QtCore.QRectF(8, height - 18, width - 16, 15),
                         QtCore.Qt.AlignmentFlag.AlignLeft, f"Completed reps: {self.reps}")
        painter.end()
