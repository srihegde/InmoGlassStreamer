"""Plays a .stream recording to the phone app in real time, the way the glasses would.

    python replay.py <file.stream> [--port 8765] [--speed 1.0] [--loop] [--no-adb-forward]

Start the phone app first. This runs `adb forward tcp:PORT tcp:PORT`, waits until the app is
listening, then sends each message at its recorded time. --loop repeats the frames and poses
with timestamps that keep counting up; the setup messages are sent once.
"""

import argparse
import itertools
import os
import shutil
import socket
import statistics
import subprocess
import sys
import time
from dataclasses import replace
from pathlib import Path
from typing import Callable, Iterator

from streamwire import CameraPose, Frame, encode, read_messages

DEFAULT_PORT = 8765
# How long a new connection must stay open before we trust that the app, not adb, accepted it.
_SETTLE_S = 0.3


def _timestamp_us(msg) -> int | None:
    """The message's time on the stream clock, or None for a message that isn't timed."""
    if isinstance(msg, Frame):
        return msg.pts_us
    if isinstance(msg, CameraPose):
        return msg.t_us
    return None


def schedule(messages: list, speed: float) -> list[tuple[float, object]]:
    """Pairs each message with the second to send it at, counted from the start of the replay.

    The first timed message goes out at 0.0 and the others by their timestamps, divided by [speed].
    Messages without a timestamp go out at 0.0.
    """
    stamps = [_timestamp_us(m) for m in messages]
    start = next((t for t in stamps if t is not None), 0)
    return [(0.0 if t is None else (t - start) / 1e6 / speed, m) for m, t in zip(messages, stamps)]


def shift_timestamps(messages: list, offset_us: int) -> list:
    """Returns the messages with [offset_us] added to every Frame.pts_us and CameraPose.t_us."""
    shifted = []
    for msg in messages:
        if isinstance(msg, Frame):
            msg = replace(msg, pts_us=msg.pts_us + offset_us)
        elif isinstance(msg, CameraPose):
            msg = replace(msg, t_us=msg.t_us + offset_us)
        shifted.append(msg)
    return shifted


def loop_duration_us(messages: list) -> int:
    """How far to shift each pass of a loop: the timed span plus one frame interval, so the first
    frame of the next pass follows the last one by a normal gap."""
    times = [t for t in map(_timestamp_us, messages) if t is not None]
    frame_times = [m.pts_us for m in messages if isinstance(m, Frame)]
    if len(frame_times) < 2:
        raise ValueError("Looping needs a recording with at least two frames")
    interval = statistics.median(b - a for a, b in zip(frame_times, frame_times[1:]))
    return round(times[-1] - times[0] + interval)


def timeline(messages: list, speed: float, loop: bool) -> Iterator[tuple[float, object]]:
    """Returns (send offset in seconds, message) in send order, forever when [loop] is set.

    Raises ValueError up front, not partway through, when [loop] is set and the messages can't loop.
    """
    first_pass = schedule(messages, speed)
    if not loop:
        return iter(first_pass)
    duration_us = loop_duration_us(messages)
    timed = [(offset, msg) for offset, msg in first_pass if _timestamp_us(msg) is not None]
    return itertools.chain(first_pass, _repeat_timed(timed, duration_us, speed))


def _repeat_timed(timed: list[tuple[float, object]], duration_us: int, speed: float) -> Iterator[tuple[float, object]]:
    for k in itertools.count(1):
        shift_us = k * duration_us
        shifted = shift_timestamps([msg for _, msg in timed], shift_us)
        for (offset, _), msg in zip(timed, shifted):
            yield offset + shift_us / 1e6 / speed, msg


def find_adb() -> str | None:
    """The adb executable from $ADB, the PATH, $ANDROID_HOME or the default Android Studio SDK."""
    candidates = [os.environ.get("ADB"), shutil.which("adb")]
    android_home = os.environ.get("ANDROID_HOME")
    if android_home:
        candidates.append(os.path.join(android_home, "platform-tools", "adb"))
    candidates.append(os.path.expanduser("~/Library/Android/sdk/platform-tools/adb"))
    return next((c for c in candidates if c and os.path.isfile(c) and os.access(c, os.X_OK)), None)


def connect_with_retry(port: int, log: Callable[[str], None], attempt_delay_s: float = 1.0) -> socket.socket:
    """Connects to the phone app through 127.0.0.1:[port], retrying until it is really listening.

    adb accepts the connection even when the phone isn't listening, then closes it. So after each
    connect this waits a moment and checks the socket is still open. [log] gets one message, on
    the first failed attempt.
    """
    warned = False
    while True:
        sock = None
        try:
            sock = socket.create_connection(("127.0.0.1", port))
            time.sleep(_SETTLE_S)
            if _is_open(sock):
                return sock
        except OSError:
            pass  # nothing listening on the port yet
        if sock is not None:
            sock.close()
        if not warned:
            log(f"Waiting for the phone app to listen on port {port}…")
            warned = True
        time.sleep(attempt_delay_s)


def _is_open(sock: socket.socket) -> bool:
    """False when the peer has closed the connection. Peeks one byte without consuming it."""
    sock.setblocking(False)
    try:
        return sock.recv(1, socket.MSG_PEEK) != b""
    except BlockingIOError:
        return True  # open, with nothing to read
    except ConnectionResetError:
        return False
    finally:
        sock.setblocking(True)


def _log(message: str) -> None:
    print(message, flush=True)


def _adb_forward(port: int) -> bool:
    adb = find_adb()
    if adb is None:
        _log("Can't find adb. Set $ADB, add it to the PATH, or pass --no-adb-forward.")
        return False
    result = subprocess.run([adb, "forward", f"tcp:{port}", f"tcp:{port}"], capture_output=True, text=True)
    if result.returncode != 0:
        _log(f"adb forward failed: {result.stderr.strip() or result.stdout.strip()}")
        return False
    return True


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("recording", type=Path, help="a .stream file made by convert_tum.py")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT)
    parser.add_argument("--speed", type=float, default=1.0, help="playback speed; 2.0 is twice as fast")
    parser.add_argument("--loop", action="store_true", help="repeat the frames and poses until Ctrl-C")
    parser.add_argument("--no-adb-forward", action="store_true", help="skip `adb forward`; the port is already reachable")
    args = parser.parse_args(argv)
    if args.speed <= 0:
        parser.error("--speed must be above 0")

    try:
        with open(args.recording, "rb") as f:
            messages = list(read_messages(f))
        if not messages:
            raise ValueError("the file has no messages")
        entries = timeline(messages, args.speed, args.loop)
    except (OSError, ValueError) as e:
        _log(f"Can't replay {args.recording}: {e}")
        return 1

    if not args.no_adb_forward and not _adb_forward(args.port):
        return 1

    sock = None
    frames = 0
    start = time.monotonic()
    try:
        sock = connect_with_retry(args.port, _log)
        _log(f"Connected. Replaying {args.recording.name} at {args.speed:g}x{', looping' if args.loop else ''}.")
        start = time.monotonic()
        for offset, msg in entries:
            delay = start + offset - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            sock.sendall(encode(msg))
            if isinstance(msg, Frame):
                frames += 1
    except (BrokenPipeError, ConnectionResetError):
        _log("The phone closed the connection.")
        return 1
    except KeyboardInterrupt:
        if sock is None:
            _log("Stopped before the phone app was reachable.")
            return 1
    finally:
        if sock is not None:
            sock.close()
    _log(f"Sent {frames} frames in {time.monotonic() - start:.1f} s")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
