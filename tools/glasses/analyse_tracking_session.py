"""What a guided tracking session on the glasses showed (tools/glasses/tracking_check_session.sh).

    tools/replay/.venv/bin/python tools/glasses/analyse_tracking_session.py <session.log>

The log is `adb logcat -v threadtime` from the glasses app's tracking check: once-a-second `TrackingCheck`
stats lines (render fps, distinct poses, pose, view matrix, smoothed accelerometer), `TrackingInput` key and
touch events, and the session script's `TrackingCheckCue` markers ("CUE <id> | <text>"), which split it into
one segment per cue. For each cue it prints the distinct-pose rate; for the head-motion cues, which way is up
in Inmo's world frame; for the gesture cues, the key and touch events that reached the app.

Which way is up: the view matrix is world-to-eye, with the eye looking down -z and its y axis up, so its rows
are the eye's right, up and back directions in world coordinates. While the head turns left and right (yaw)
it rotates about the world's up axis, so that axis is the rotation axis between yaw samples, and the eye's up
direction stays put while its forward direction sweeps. Nodding swings the eye's up direction instead. The
sign comes from the hold-still cue: with the head level, the eye's up is the world's up. The accelerometer,
which reads +g upwards at rest, gives an independent estimate; its axes are getPose()'s body axes (x right,
y forward, z up), a quarter turn about x from the eye's. getPose() itself is the view's pose in that Z-up
convention, world and body alike (RX90), which the report checks.
"""

import re
import sys
from dataclasses import dataclass, field

import numpy as np

BEFORE_FIRST_CUE = "(before first cue)"
MOTION_CUES = ("hold_still", "yaw", "nod", "walk")
# The session script's own markers, and the log before its first one: not gestures.
SCRIPT_MARKERS = (BEFORE_FIRST_CUE, "between", "refocus", "END")
MIN_YAW_STEP_DEG = 5.0  # smaller rotations between samples give a noisy axis
AXIS_NAMES = ("X", "Y", "Z")

LINE = re.compile(r"^\d\d-\d\d \d\d:\d\d:\d\d\.\d+\s+\d+\s+\d+\s+[VDIWEF]\s+(\S+?)\s*: (.*)$")
FIELD = re.compile(r"(\w+)=(\[[^\]]*\]|\S+)")
KEY = re.compile(r"key code=(\S+) name=(\S+) scan=(\S+) action=(\S+) repeat=(\S+) device=(.*)$")
MOTION = re.compile(r"(touch|motion) action=(\S+) pointers=(\d+) x=\S+ y=\S+ source=\S+ device=(.*)$")


@dataclass
class Stats:
    fps: float
    distinct: int
    rate: float
    polls: float | None
    pose: list[float]
    view: list[float]
    accel: list[float] | None


@dataclass
class InputEvent:
    kind: str  # "key", "touch" or "motion"
    device: str
    action: str
    name: str = ""
    code: str = ""
    scan: str = ""
    repeat: int = 0
    pointers: int = 0


@dataclass
class Segment:
    cue: str
    text: str = ""
    stats: list[Stats] = field(default_factory=list)
    inputs: list[InputEvent] = field(default_factory=list)

    def mean_rate(self) -> float | None:
        return float(np.mean([s.rate for s in self.stats])) if self.stats else None


@dataclass
class Session:
    segments: list[Segment]

    def segment(self, cue: str) -> Segment | None:
        """The last segment for `cue`: a repeated cue replaces an earlier attempt."""
        found = [s for s in self.segments if s.cue == cue]
        return found[-1] if found else None


@dataclass
class UpEstimate:
    up: np.ndarray | None
    nearest_axis: str | None
    off_axis_deg: float | None
    yaw_axis: np.ndarray | None
    level_up: np.ndarray | None
    accel_up: np.ndarray | None
    notes: list[str]


def _floats(text: str) -> list[float]:
    return [float(v) for v in text.strip("[]").split(",") if v]


def _parse_stats(message: str) -> Stats:
    fields = dict(FIELD.findall(message))
    return Stats(
        fps=float(fields["fps"]),
        distinct=int(fields["distinct"]),
        rate=float(fields["rate"]),
        polls=float(fields["polls"]) if "polls" in fields else None,
        pose=_floats(fields["pose"]),
        view=_floats(fields["view"]),
        accel=_floats(fields["accel"]) if "accel" in fields else None,
    )


def _parse_input(message: str) -> InputEvent | None:
    if m := KEY.match(message):
        code, name, scan, action, repeat, device = m.groups()
        return InputEvent("key", device.strip(), action, name=name, code=code, scan=scan, repeat=int(repeat))
    if m := MOTION.match(message):
        kind, action, pointers, device = m.groups()
        return InputEvent(kind, device.strip(), action, pointers=int(pointers))
    return None


def parse_log(lines) -> Session:
    segments = [Segment(BEFORE_FIRST_CUE)]
    for raw in lines:
        m = LINE.match(raw.rstrip("\n"))
        if not m:
            continue
        tag, message = m.groups()
        if tag == "TrackingCheckCue" and message.startswith("CUE "):
            cue, _, text = message[4:].partition(" | ")
            segments.append(Segment(cue.strip(), text.strip()))
        elif tag == "TrackingCheck" and message.startswith("stats "):
            segments[-1].stats.append(_parse_stats(message))
        elif tag == "TrackingInput" and (event := _parse_input(message)):
            segments[-1].inputs.append(event)
    if not segments[0].stats and not segments[0].inputs:
        segments.pop(0)
    return Session(segments)


def _rotation(view) -> np.ndarray:
    """The world-to-eye rotation of a column-major view matrix."""
    return np.asarray(view, float).reshape(4, 4).T[:3, :3]


def eye_axes(view) -> dict[str, np.ndarray]:
    """The eye's right, up and forward directions, and its position, in world coordinates."""
    m = np.asarray(view, float).reshape(4, 4).T
    r_v, t = m[:3, :3], m[:3, 3]
    return {"right": r_v[0], "up": r_v[1], "forward": -r_v[2], "position": -r_v.T @ t}


def _unit(v) -> np.ndarray:
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def _angle_deg(a, b) -> float:
    return float(np.degrees(np.arccos(np.clip(np.dot(_unit(a), _unit(b)), -1.0, 1.0))))


def _rotation_axis(r: np.ndarray) -> tuple[np.ndarray, float]:
    """Unit axis and angle (degrees) of a rotation matrix."""
    axis = np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]])
    norm = np.linalg.norm(axis)
    # atan2 stays accurate for small angles, where arccos of the trace loses precision.
    angle = np.degrees(np.arctan2(norm / 2, (np.trace(r) - 1) / 2))
    return (axis / norm if norm > 0 else axis), float(angle)


def yaw_axis(stats: list[Stats], reference=None) -> np.ndarray | None:
    """The world axis the head turned about, from successive samples, signed to agree with `reference`."""
    total = np.zeros(3)
    for a, b in zip(stats, stats[1:]):
        # Eye-to-world is the transpose; the turn between samples, in world coordinates, is R_b^T R_a.
        relative = _rotation(b.view).T @ _rotation(a.view)
        axis, angle = _rotation_axis(relative)
        if angle < MIN_YAW_STEP_DEG:
            continue
        if reference is None:
            reference = axis
        total += angle * (axis if np.dot(axis, reference) >= 0 else -axis)
    return _unit(total) if np.linalg.norm(total) > 0 else None


def axis_spreads(stats: list[Stats]) -> dict[str, float]:
    """For the eye's right, up and forward directions: the largest angle (degrees) from their mean."""
    spreads = {}
    for name in ("right", "up", "forward"):
        vectors = [eye_axes(s.view)[name] for s in stats]
        mean = np.mean(vectors, axis=0)
        spreads[name] = max(_angle_deg(v, mean) for v in vectors) if np.linalg.norm(mean) > 1e-6 else 180.0
    return spreads


def position_spread(stats: list[Stats]) -> np.ndarray:
    """How far the eye moved along each world axis (max - min, metres)."""
    positions = np.array([eye_axes(s.view)["position"] for s in stats])
    return positions.max(axis=0) - positions.min(axis=0)


def _quaternion_matrix(x, y, z, w) -> np.ndarray:
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


# A quarter turn about +x: y up becomes z up. getPose() on the glasses is the view's pose turned by this,
# world and body alike (world z up; body x right, y forward, z up).
RX90 = np.array([[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]])


def pose_vs_view(stats: list[Stats], z_up: bool = False) -> tuple[float, float]:
    """How far getPose() strays from the view matrix, read as the eye's position and eye-to-world rotation:
    the largest distance (metres) and rotation (degrees). With `z_up`, the view's pose is first turned into
    the Z-up convention (RX90). The two are sampled at slightly different moments."""
    turn = RX90 if z_up else np.eye(3)
    distance = angle = 0.0
    for s in stats:
        position = turn @ eye_axes(s.view)["position"]
        r_cw = turn @ _rotation(s.view).T @ turn.T
        distance = max(distance, float(np.linalg.norm(np.asarray(s.pose[:3]) - position)))
        angle = max(angle, _rotation_axis(_quaternion_matrix(*s.pose[3:]).T @ r_cw)[1])
    return distance, angle


def _nearest_axis(v: np.ndarray) -> tuple[str, float]:
    i = int(np.argmax(np.abs(v)))
    axis = np.zeros(3)
    axis[i] = np.sign(v[i])
    return ("+" if v[i] > 0 else "-") + AXIS_NAMES[i], _angle_deg(v, axis)


def estimate_up(session: Session) -> UpEstimate:
    notes = []
    level_up = accel_up = None
    still = session.segment("hold_still")
    if still and still.stats:
        level_up = _unit(np.mean([eye_axes(s.view)["up"] for s in still.stats], axis=0))
        with_accel = [s for s in still.stats if s.accel]
        if with_accel:
            # The IMU's axes are getPose()'s body axes: eye = RX90^T · device, world = R_v^T · eye.
            accel_up = _unit(np.mean([_rotation(s.view).T @ RX90.T @ _unit(s.accel) for s in with_accel], axis=0))
    else:
        notes.append("no hold_still segment: the up axis's sign is unknown")

    yaw = session.segment("yaw")
    axis = yaw_axis(yaw.stats, reference=level_up) if yaw and len(yaw.stats) > 1 else None
    if axis is None:
        notes.append("no yaw segment with turns of 5° or more between samples")

    up = axis if axis is not None else level_up
    nearest = off = None
    if up is not None:
        nearest, off = _nearest_axis(up)
    if axis is not None and level_up is not None and _angle_deg(axis, level_up) > 15:
        notes.append(f"the yaw axis is {_angle_deg(axis, level_up):.0f}° from the level head's up: was the head level?")
    return UpEstimate(up, nearest, off, axis, level_up, accel_up, notes)


def summarise_inputs(inputs: list[InputEvent]) -> list[str]:
    """One line per key (then per touch device): what arrived and how often."""
    keys: dict[tuple, dict] = {}
    motions: dict[tuple, dict] = {}
    for e in inputs:
        if e.kind == "key":
            group = keys.setdefault((e.name, e.code, e.scan, e.device), {"actions": {}, "repeat": 0})
            action = {"0": "down", "1": "up"}.get(e.action, f"action={e.action}")
            group["repeat"] = max(group["repeat"], e.repeat)
        else:
            group = motions.setdefault((e.kind, e.device), {"actions": {}, "pointers": 0})
            action = e.action
            group["pointers"] = max(group["pointers"], e.pointers)
        group["actions"][action] = group["actions"].get(action, 0) + 1

    def counts(actions):
        return " ".join(f"{a}×{n}" for a, n in actions.items())

    lines = []
    for (name, code, scan, device), g in keys.items():
        repeat = f" (repeat up to {g['repeat']})" if g["repeat"] else ""
        lines.append(f"key {name} code={code} scan={scan} device={device}: {counts(g['actions'])}{repeat}")
    for (kind, device), g in motions.items():
        lines.append(f"{kind} device={device} max pointers={g['pointers']}: {counts(g['actions'])}")
    return lines


def _vec(v) -> str:
    return "n/a" if v is None else "(" + ", ".join(f"{x:+.3f}" for x in v) + ")"


def _num(v, spec=".1f") -> str:
    return "n/a" if v is None else format(v, spec)


def report(session: Session) -> str:
    out = ["Distinct-pose rate per cue (from the once-a-second stats)", ""]
    out.append(f"{'cue':34} {'samples':>7} {'rate mean':>9} {'rate min':>8} {'polls':>7} {'fps':>5}")
    for s in session.segments:
        rates = [x.rate for x in s.stats]
        polls = [x.polls for x in s.stats if x.polls is not None]
        out.append(
            f"{s.cue:34} {len(s.stats):>7} {_num(s.mean_rate()):>9} {_num(min(rates) if rates else None):>8} "
            f"{_num(float(np.mean(polls)) if polls else None):>7} {_num(float(np.mean([x.fps for x in s.stats])) if s.stats else None):>5}"
        )

    out += ["", "Which way is up in Inmo's world frame", ""]
    estimate = estimate_up(session)
    out.append(f"eye's up while holding level: {_vec(estimate.level_up)}")
    out.append(f"rotation axis while turning (yaw): {_vec(estimate.yaw_axis)}")
    out.append(f"accelerometer's up (IMU axes x right, y forward, z up): {_vec(estimate.accel_up)}")
    if estimate.up is not None:
        out.append(f"INMO_UP ≈ {estimate.nearest_axis} ({estimate.off_axis_deg:.1f}° off), vector {_vec(estimate.up)}")
        if estimate.accel_up is not None:
            out.append(f"accelerometer agrees within {_angle_deg(estimate.accel_up, estimate.up):.1f}°")
    for cue in ("yaw", "nod"):
        seg = session.segment(cue)
        if seg and seg.stats:
            spreads = axis_spreads(seg.stats)
            out.append(f"{cue}: largest swing of the eye's right {spreads['right']:.1f}°, up {spreads['up']:.1f}°, forward {spreads['forward']:.1f}°")
    walk = session.segment("walk")
    if walk and walk.stats:
        spread = position_spread(walk.stats)
        out.append("walk: eye moved " + ", ".join(f"{n} {d:.2f} m" for n, d in zip(AXIS_NAMES, spread)))
    out += [f"note: {n}" for n in estimate.notes]
    moving = [x for cue in MOTION_CUES if (seg := session.segment(cue)) for x in seg.stats]
    if moving:
        distance, angle = pose_vs_view(moving)
        out.append(f"getPose() vs the view matrix over the motion cues: up to {distance:.3f} m and {angle:.1f}° apart")
        distance, angle = pose_vs_view(moving, z_up=True)
        out.append(f"  ... with the view turned to Z-up (+90° about x): up to {distance:.3f} m and {angle:.1f}° apart")

    out += ["", "Key and touch events per cue", ""]
    for s in session.segments:
        if s.cue in MOTION_CUES or s.cue in SCRIPT_MARKERS:
            continue
        out.append(f"{s.cue}{' (' + s.text + ')' if s.text else ''}")
        lines = summarise_inputs(s.inputs)
        out += [f"  {line}" for line in lines] if lines else ["  (nothing reached the app)"]
    return "\n".join(out)


def main(argv: list[str]) -> int:
    if len(argv) != 2:
        print(f"usage: {argv[0]} <session.log>", file=sys.stderr)
        return 2
    with open(argv[1], encoding="utf-8", errors="replace") as f:
        print(report(parse_log(f)))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
