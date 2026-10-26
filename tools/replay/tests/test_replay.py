import io
import itertools
import socket
import struct
import threading
import time

import pytest

import replay
from replay import connect_with_retry, find_adb, loop_duration_us, main, schedule, shift_timestamps
from streamwire import CameraIntrinsics, CameraPose, CodecConfig, Config, Frame, SessionInfo, encode, read_messages

UNTIMED = [
    Config(640, 480, 0),
    CameraIntrinsics(500.0, 500.0, 320.0, 240.0),  # exact in float32
    SessionInfo((0.0, 0.0, 1.0), "test"),
    CodecConfig(b"\x00\x00\x00\x01\x67"),
]


def frame(pts_us, keyframe=False):
    return Frame(keyframe, pts_us, b"x")


def pose(t_us):
    return CameraPose(t_us, (1.0, 2.0, 3.0), (1.0, 0.0, 0.0, 0.0))


def test_schedule_halves_offsets_at_double_speed():
    result = schedule([frame(0), frame(1_000_000)], speed=2.0)

    assert [offset for offset, _ in result] == [0.0, 0.5]


def test_schedule_offsets_start_at_the_first_timed_message():
    result = schedule([frame(5_000_000), pose(5_500_000)], speed=1.0)

    assert [offset for offset, _ in result] == [0.0, 0.5]


def test_untimed_messages_first():
    messages = [*UNTIMED, frame(0, True), pose(10_000), frame(33_333)]

    result = schedule(messages, speed=1.0)

    assert [msg for _, msg in result] == messages
    assert [offset for offset, _ in result[: len(UNTIMED)]] == [0.0] * len(UNTIMED)
    assert [offset for offset, _ in result[len(UNTIMED) :]] == pytest.approx([0.0, 0.01, 0.033333])


def test_shift_moves_only_timestamps():
    messages = [*UNTIMED, frame(100, True), pose(250)]

    shifted = shift_timestamps(messages, 1_000)

    assert shifted[: len(UNTIMED)] == UNTIMED
    assert shifted[-2] == Frame(True, 1_100, b"x")
    assert shifted[-1] == CameraPose(1_250, (1.0, 2.0, 3.0), (1.0, 0.0, 0.0, 0.0))
    assert messages[-2] == frame(100, True)  # the input is untouched


def test_loop_duration_adds_one_frame_interval():
    assert loop_duration_us([frame(0), frame(33_333), frame(66_666)]) == 99_999


def test_loop_duration_counts_poses_but_takes_the_interval_from_frames():
    messages = [pose(-1_000), frame(0), pose(20_000), frame(40_000), pose(41_000)]

    assert loop_duration_us(messages) == 41_000 - (-1_000) + 40_000


def test_loop_repeats_timed_messages_back_to_back():
    messages = [*UNTIMED, frame(0, True), pose(10_000), frame(33_333)]
    duration = loop_duration_us(messages)

    entries = list(itertools.islice(replay.timeline(messages, speed=1.0, loop=True), len(messages) + 3))

    # The first pass is the plain schedule; the second sends only the timed messages, shifted.
    assert entries[: len(messages)] == schedule(messages, 1.0)
    second = entries[len(messages) :]
    assert [msg for _, msg in second] == shift_timestamps([frame(0, True), pose(10_000), frame(33_333)], duration)
    assert [offset for offset, _ in second] == pytest.approx([duration / 1e6, (duration + 10_000) / 1e6, (duration + 33_333) / 1e6])


def test_loop_offsets_scale_with_speed():
    messages = [frame(0), frame(100_000)]
    duration = loop_duration_us(messages)  # 200_000

    entries = list(itertools.islice(replay.timeline(messages, speed=2.0, loop=True), 4))

    assert [offset for offset, _ in entries] == pytest.approx([0.0, 0.05, duration / 2e6, (duration + 100_000) / 2e6])


def test_without_loop_the_timeline_is_the_schedule():
    messages = [*UNTIMED, frame(0, True), frame(33_333)]

    assert list(replay.timeline(messages, speed=1.0, loop=False)) == schedule(messages, 1.0)


class FakePhone:
    """A local TCP server standing in for the phone app behind adb forward."""

    def __init__(self, handler):
        self._server = socket.socket()
        self._server.bind(("127.0.0.1", 0))
        self._server.listen(8)
        self.port = self._server.getsockname()[1]
        self._handler = handler
        self._thread = threading.Thread(target=self._run, daemon=True)

    def __enter__(self):
        self._thread.start()
        return self

    def __exit__(self, *exc):
        self._server.close()
        self._thread.join(timeout=5)

    def _run(self):
        try:
            self._handler(self._server)
        except OSError:
            pass  # the test closed the server


def test_connect_with_retry_waits_for_listening_phone():
    held = threading.Event()
    release = threading.Event()

    def handler(server):
        for _ in range(2):  # adb closes the connection while the phone isn't listening
            conn, _ = server.accept()
            conn.close()
        conn, _ = server.accept()
        held.set()
        release.wait(5)
        conn.close()

    log = []
    with FakePhone(handler) as phone:
        sock = connect_with_retry(phone.port, log.append, attempt_delay_s=0.01)
        try:
            assert held.wait(5)
            sock.setblocking(False)
            with pytest.raises(BlockingIOError):  # open and quiet, not closed
                sock.recv(1, socket.MSG_PEEK)
        finally:
            sock.close()
            release.set()

    assert len(log) == 1
    assert str(phone.port) in log[0]


def test_connect_with_retry_waits_while_nothing_listens():
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        port = probe.getsockname()[1]
    log = []
    outcome = {}

    def attempt():
        outcome["sock"] = connect_with_retry(port, log.append, attempt_delay_s=0.01)

    thread = threading.Thread(target=attempt, daemon=True)
    thread.start()
    time.sleep(0.2)
    assert thread.is_alive()  # still retrying, the port is closed
    assert len(log) == 1

    server = socket.socket()
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind(("127.0.0.1", port))
    server.listen(1)
    try:
        thread.join(timeout=5)
        assert not thread.is_alive()
        outcome["sock"].close()
    finally:
        server.close()
    assert len(log) == 1


def write_recording(path, messages):
    path.write_bytes(b"".join(encode(m) for m in messages))


def test_main_sends_every_message_to_the_phone(tmp_path, capsys):
    messages = [*UNTIMED, frame(0, True), pose(10_000), frame(33_333)]
    recording = tmp_path / "rec.stream"
    write_recording(recording, messages)
    received = bytearray()

    def handler(server):
        conn, _ = server.accept()
        with conn:
            while chunk := conn.recv(4096):
                received.extend(chunk)

    with FakePhone(handler) as phone:
        status = main([str(recording), "--port", str(phone.port), "--speed", "100", "--no-adb-forward"])
    assert status == 0
    assert list(read_messages(io.BytesIO(bytes(received)))) == messages
    assert "Sent 2 frames in " in capsys.readouterr().out


def test_main_reports_a_phone_that_closes_the_connection(tmp_path, capsys):
    recording = tmp_path / "rec.stream"
    write_recording(recording, [*UNTIMED, frame(0, True), frame(800_000)])

    def handler(server):
        conn, _ = server.accept()
        time.sleep(0.5)  # after the 0.3 s check that the phone is really listening
        conn.setsockopt(socket.SOL_SOCKET, socket.SO_LINGER, struct.pack("ii", 1, 0))  # close with a reset
        conn.close()

    with FakePhone(handler) as phone:
        status = main([str(recording), "--port", str(phone.port), "--no-adb-forward"])

    assert status == 1
    assert "The phone closed the connection." in capsys.readouterr().out


def test_main_rejects_a_missing_file(tmp_path, capsys):
    assert main([str(tmp_path / "nope.stream"), "--no-adb-forward"]) == 1
    assert "nope.stream" in capsys.readouterr().out


def test_find_adb_prefers_env_then_path_then_sdk(tmp_path, monkeypatch):
    def fake_adb(directory):
        directory.mkdir(parents=True, exist_ok=True)
        adb = directory / "adb"
        adb.write_text("#!/bin/sh\n")
        adb.chmod(0o755)
        return str(adb)

    home = tmp_path / "home"
    monkeypatch.setenv("HOME", str(home))
    monkeypatch.delenv("ADB", raising=False)
    monkeypatch.delenv("ANDROID_HOME", raising=False)
    monkeypatch.setenv("PATH", str(tmp_path / "empty"))
    assert find_adb() is None

    default_sdk = fake_adb(home / "Library/Android/sdk/platform-tools")
    assert find_adb() == default_sdk

    android_home = fake_adb(tmp_path / "sdk/platform-tools")
    monkeypatch.setenv("ANDROID_HOME", str(tmp_path / "sdk"))
    assert find_adb() == android_home

    on_path = fake_adb(tmp_path / "bin")
    monkeypatch.setenv("PATH", str(tmp_path / "bin"))
    assert find_adb() == on_path

    from_env = fake_adb(tmp_path / "env")
    monkeypatch.setenv("ADB", from_env)
    assert find_adb() == from_env
