"""N119: after a feedhold from motion and a queue flush, the next move starts at speed instead of from rest.

When the deceleration of a hold ends, mp_exec_aline() (plan_exec.c) runs its new-block setup once more on the held
block while the hold is still PENDING and copies the block's planned exit speed into mr.exit_velocity. '%' empties
the queue, and the next move queued from idle takes its entry speed from there (plan_line.c _exit_of_previous()).
Seen on a v8 board with 450.08: 118 of 120 jog starts after a stop read vel 300 within 48 ms of standing still.

The test jogs as a host does (0.75 mm pieces at 300 mm/min, jerk 20), stops with '!', flushes with '%', waits
until the board is idle and starts a new jog. From rest the first piece needs 0.4 s to reach 224 mm/min and is
below 60 mm/min for the first 150 ms; with the bug the first reading is already 224 to 300. The speed is the
firmware's own segment velocity and the margin is fourfold, so serial sampling is enough here.
"""
import time

import pytest

pytestmark = [pytest.mark.motion, pytest.mark.persists, pytest.mark.dialect("d449"),
              pytest.mark.bug("N119", on=["d449"])]

PIECE, FEED = 0.75, 300
MOVE = "0.75 mm X pieces at 300 mm/min"
EARLY = 0.15                    # s after the first piece is written
RAMPING = 120.0                 # mm/min: a start from rest is below this for the first EARLY seconds


def _vel(tg):
    return tg.send_json({"vel": None}, check=True).body["vel"]


def _write_pieces(tg, count, sign=1):
    line = f"G1 X{sign * PIECE:g} F{FEED}"
    tg.guard.check_gcode(line, MOVE)
    started = time.monotonic()
    tg.transport.write((line + "\n").encode() * count)          # one write: they arrive together
    for _ in range(count):
        assert tg.wait_for(lambda e: e.kind == "response", 2.0).data["f"][1] == 0
    return started


def _start(tg, sign):
    """Start a jog of two pieces; (seconds after the write, mm/min) samples until it is over."""
    started = _write_pieces(tg, 2, sign)
    samples = []
    while time.monotonic() - started < 1.2:
        samples.append((round(time.monotonic() - started, 3), _vel(tg)))
    tg.wait_idle(timeout=5)
    return samples


def _stop_from_motion(tg):
    """Jog, stop with '!' at full speed, flush with '%'; returns the speed read just before the stop."""
    _write_pieces(tg, 6)
    end = time.monotonic() + 3
    speed = _vel(tg)
    while speed < 0.9 * FEED:
        assert time.monotonic() < end, f"never reached {FEED} mm/min (last {speed})"
        speed = _vel(tg)
    tg.send_raw(b"!")
    end = time.monotonic() + 5
    while tg.get("hold") != 6:                                  # FEEDHOLD_HOLD
        assert time.monotonic() < end, "the hold was not reached"
    tg.send_raw(b"%")
    tg.wait_idle(timeout=5)
    assert tg.get("hold") == 0
    return speed


def _early(samples):
    early = [v for t, v in samples if t <= EARLY]
    assert early, f"no speed sample in the first {EARLY} s: {samples[:4]}"
    return max(early)


@pytest.mark.parametrize("sign", [1, -1], ids=["same-direction", "reverse"])
def test_move_after_stop_and_flush_starts_from_rest(tg, keep, record, sign):
    keep("xvm", "xfr", "xjm")
    tg.set("xvm", FEED)
    tg.set("xfr", FEED)
    tg.set("xjm", 20)
    tg.send_gcode("G21 G91", check=True)
    home = tg.get("posx")
    try:
        reference = _start(tg, 1)                               # from rest, nothing stopped before it
        stopped_at = _stop_from_motion(tg)
        time.sleep(1.0)                                         # the machine has been standing for a while
        after = _start(tg, sign)
        record("stopped_at_mm_min", stopped_at)
        record("reference_start", reference[:12])
        record("start_after_stop", after[:12])
        assert _early(reference) < RAMPING, f"the reference start does not ramp: {reference[:8]}"
        assert _early(after) < RAMPING, (f"{_early(after):.0f} mm/min within {EARLY} s of a start from rest "
                                         f"(a start that ramps: {_early(reference):.0f}): {after[:8]}")
    finally:
        tg.wait_idle(timeout=10)
        tg.send_gcode(f"G90 G1 X{home:.4f} F{FEED}", check=True, allow="return to the starting position")
        tg.wait_idle(timeout=30)
