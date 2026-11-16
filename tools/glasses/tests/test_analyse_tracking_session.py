"""The guided tracking session's analysis, on synthetic logcat made from known head motions."""

import math

import numpy as np
import pytest

import analyse_tracking_session as ats

GRAVITY = 9.81


def rotation(axis, degrees):
    """Rodrigues: the rotation of `degrees` about the unit `axis`."""
    a = np.asarray(axis, float) / np.linalg.norm(axis)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    t = math.radians(degrees)
    return np.eye(3) + math.sin(t) * k + (1 - math.cos(t)) * k @ k


def level_head(up, forward):
    """Eye-to-world rotation of a level head: eye x right, y up, looking down -z."""
    up = np.asarray(up, float)
    forward = np.asarray(forward, float)
    right = np.cross(forward, up)
    return np.column_stack([right, up, -forward])


def view_matrix(r_cw, eye):
    """Column-major world-to-eye matrix, as Inmo's getViewMatrix returns it."""
    r_v = r_cw.T
    t = -r_v @ np.asarray(eye, float)
    m = np.eye(4)
    m[:3, :3] = r_v
    m[:3, 3] = t
    return m.T.reshape(16)


def quaternion(r):
    """x, y, z, w of a rotation matrix (w last, as getPose returns it); fine away from 180°."""
    w = math.sqrt(max(0.0, 1 + r[0, 0] + r[1, 1] + r[2, 2])) / 2
    return [(r[2, 1] - r[1, 2]) / (4 * w), (r[0, 2] - r[2, 0]) / (4 * w), (r[1, 0] - r[0, 1]) / (4 * w), w]


def fmt(values):
    return "[" + ",".join(f"{v:.5f}" for v in values) + "]"


class LogWriter:
    """Writes logcat -v threadtime lines one second apart."""

    def __init__(self):
        self.lines = []
        self.second = 0

    def _line(self, tag, message, level="I"):
        self.second += 1
        minute, second = divmod(self.second, 60)
        self.lines.append(f"11-15 07:{minute:02d}:{second:02d}.000  1234  1250 {level} {tag}: {message}")

    def cue(self, cue_id, text="say it"):
        self._line("TrackingCheckCue", f"CUE {cue_id} | {text}")

    def stats(self, r_cw, eye, up, rate=140.0, fps=60.0, distinct=1000, pose=None):
        pose = [*eye, *quaternion(r_cw)] if pose is None else pose
        # The glasses' IMU axes are getPose()'s body axes (x right, y forward, z up): a quarter turn from the eye's.
        accel = ats.RX90 @ r_cw.T @ (GRAVITY * np.asarray(up, float))
        self._line(
            "TrackingCheck",
            f"stats fps={fps:.1f} distinct={distinct} rate={rate:.1f} polls=300.0 "
            f"pose={fmt(pose)} view={fmt(view_matrix(r_cw, eye))} accel={fmt(accel)}",
        )

    def key(self, name, code, scan, action, device):
        self._line("TrackingInput", f"key code={code} name={name} scan={scan} action={action} repeat=0 device={device}")

    def touch(self, action, device, pointers=1):
        self._line("TrackingInput", f"touch action={action} pointers={pointers} x=320.0 y=200.0 source=0x1002 device={device}")


def guided_session(up, forward):
    """Hold still, yaw, nod and walk in a world whose up is `up`, then two gestures."""
    up = np.asarray(up, float)
    log = LogWriter()
    head = level_head(up, forward)
    eye = np.array([0.1, 0.2, 0.3])
    log.lines.append("--------- beginning of main")
    log.stats(head, eye, up, rate=150.0)  # before the first cue

    log.cue("hold_still")
    for rate in (140.0, 142.0, 138.0):
        log.stats(head, eye, up, rate=rate)
    log.cue("between", "between cues")
    log.touch("ACTION_DOWN", "goodix_ts_right")

    log.cue("yaw")
    for degrees in (0, 30, 60, 30, 0, -30, -60, -30, 0):
        log.stats(rotation(up, degrees) @ head, eye, up, rate=130.0)

    log.cue("nod")
    right = head[:, 0]
    for degrees in (0, 20, 35, 20, 0, -20, -35, -20, 0):
        log.stats(rotation(right, degrees) @ head, eye, up, rate=120.0)

    log.cue("walk")
    side = np.cross(up, right)
    for step in range(6):
        log.stats(head, eye + 0.4 * step * right + 0.2 * step * side, up, rate=110.0)

    log.cue("right_tap", "one-finger tap on the right temple")
    log.touch("ACTION_DOWN", "goodix_ts_right")
    log.key("KEYCODE_F1", 131, 702, 0, "goodix_ts_right")
    log.key("KEYCODE_F1", 131, 702, 1, "goodix_ts_right")
    log.touch("ACTION_UP", "goodix_ts_right")

    log.cue("left_two_finger_long_press")
    log.touch("ACTION_DOWN", "goodix_ts_left")
    log.touch("ACTION_POINTER_DOWN(1)", "goodix_ts_left", pointers=2)
    log.cue("END")
    return log.lines


def test_segments_follow_the_cues():
    session = ats.parse_log(guided_session(up=[0, 1, 0], forward=[0, 0, -1]))

    assert [s.cue for s in session.segments] == [
        ats.BEFORE_FIRST_CUE, "hold_still", "between", "yaw", "nod", "walk", "right_tap", "left_two_finger_long_press", "END",
    ]
    assert session.segment("right_tap").text == "one-finger tap on the right temple"
    assert len(session.segment("yaw").stats) == 9
    assert session.segment("hold_still").mean_rate() == pytest.approx(140.0)
    assert session.segment("walk").mean_rate() == pytest.approx(110.0)


def test_stats_lines_are_parsed():
    session = ats.parse_log(guided_session(up=[0, 1, 0], forward=[0, 0, -1]))
    stats = session.segment("hold_still").stats[0]

    assert stats.fps == pytest.approx(60.0)
    assert stats.distinct == 1000
    assert stats.polls == pytest.approx(300.0)
    assert stats.pose[:3] == pytest.approx([0.1, 0.2, 0.3])
    assert len(stats.view) == 16
    assert stats.accel == pytest.approx([0.0, 0.0, GRAVITY], abs=1e-4)  # level head: +g on the IMU's z


@pytest.mark.parametrize(
    "up, forward",
    [([0, 1, 0], [0, 0, -1]), ([0, 0, 1], [0, 1, 0]), ([0, 0, 1], [0.6, 0.8, 0])],
)
def test_up_axis_is_what_stays_fixed_under_yaw(up, forward):
    session = ats.parse_log(guided_session(up=up, forward=forward))
    estimate = ats.estimate_up(session)

    assert estimate.yaw_axis == pytest.approx(up, abs=1e-3)
    assert estimate.level_up == pytest.approx(up, abs=1e-3)
    assert estimate.accel_up == pytest.approx(up, abs=1e-3)
    assert estimate.nearest_axis == {(0, 1, 0): "+Y", (0, 0, 1): "+Z"}[tuple(up)]
    # Under yaw the head's up stays put and its forward sweeps; under nod its up swings.
    yaw = ats.axis_spreads(session.segment("yaw").stats)
    nod = ats.axis_spreads(session.segment("nod").stats)
    assert yaw["up"] < 1.0 and yaw["forward"] > 50.0
    assert nod["up"] > 30.0 and nod["right"] < 1.0


def test_walking_keeps_the_height():
    session = ats.parse_log(guided_session(up=[0, 0, 1], forward=[0, 1, 0]))
    spread = ats.position_spread(session.segment("walk").stats)

    assert spread[2] == pytest.approx(0.0, abs=1e-4)
    assert spread[0] > 1.0


def test_input_events_are_grouped_per_gesture():
    session = ats.parse_log(guided_session(up=[0, 1, 0], forward=[0, 0, -1]))
    tap = ats.summarise_inputs(session.segment("right_tap").inputs)
    two_finger = ats.summarise_inputs(session.segment("left_two_finger_long_press").inputs)

    assert tap == [
        "key KEYCODE_F1 code=131 scan=702 device=goodix_ts_right: down×1 up×1",
        "touch device=goodix_ts_right max pointers=1: ACTION_DOWN×1 ACTION_UP×1",
    ]
    assert two_finger == ["touch device=goodix_ts_left max pointers=2: ACTION_DOWN×1 ACTION_POINTER_DOWN(1)×1"]


def test_report_names_the_up_axis_and_every_cue():
    report = ats.report(ats.parse_log(guided_session(up=[0, 0, 1], forward=[0, 1, 0])))

    assert "INMO_UP ≈ +Z" in report
    for cue in ("hold_still", "yaw", "nod", "walk", "right_tap", "left_two_finger_long_press"):
        assert cue in report
    # The session script's own markers aren't gestures.
    gestures = report.split("Key and touch events per cue")[1]
    assert "between" not in gestures and "END" not in gestures


def test_missing_motion_cues_are_reported_not_raised():
    log = LogWriter()
    log.cue("right_tap")
    log.key("KEYCODE_ENTER", 66, 28, 0, "goodix_ts_right")

    report = ats.report(ats.parse_log(log.lines))

    assert "no yaw segment" in report


def test_pose_agrees_with_the_view_matrix():
    session = ats.parse_log(guided_session(up=[0, 0, 1], forward=[0, 1, 0]))
    position, rotation = ats.pose_vs_view(session.segment("walk").stats + session.segment("nod").stats)

    assert position == pytest.approx(0.0, abs=1e-4)
    assert rotation == pytest.approx(0.0, abs=0.1)


def test_pose_in_another_frame_is_flagged():
    log = LogWriter()
    log.cue("walk")
    head = level_head([0, 1, 0], [0, 0, -1])
    for step in range(3):
        eye = np.array([0.0, 0.0, -0.5 * step])
        # Position with y and z swapped, and the eye-to-world rotation turned 90° about x.
        swapped = [eye[0], eye[2], eye[1], *quaternion(rotation([1, 0, 0], 90) @ head)]
        log.stats(head, eye, [0, 1, 0], pose=swapped)

    position, rotation_deg = ats.pose_vs_view(ats.parse_log(log.lines).segment("walk").stats)

    assert position == pytest.approx(math.hypot(1.0, 1.0), abs=1e-3)
    assert rotation_deg == pytest.approx(90.0, abs=0.1)


def test_pose_in_inmos_z_up_convention_is_recognised():
    # What the glasses do: getPose() is the view's pose turned +90° about x, world and body alike.
    rx90 = rotation([1, 0, 0], 90)
    log = LogWriter()
    log.cue("walk")
    head = level_head([0, 1, 0], [0, 0, -1])
    for step in range(4):
        r_cw = rotation([0, 1, 0], 20 * step) @ head
        eye = np.array([0.3 * step, 0.0, -0.2 * step])
        log.stats(r_cw, eye, [0, 1, 0], pose=[*(rx90 @ eye), *quaternion(rx90 @ r_cw @ rx90.T)])
    stats = ats.parse_log(log.lines).segment("walk").stats

    as_is = ats.pose_vs_view(stats)
    z_up = ats.pose_vs_view(stats, z_up=True)

    assert as_is[0] > 0.1
    assert z_up[0] == pytest.approx(0.0, abs=1e-4)
    assert z_up[1] == pytest.approx(0.0, abs=0.05)
