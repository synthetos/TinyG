"""Relative jogs jogdx, jogdy, jogdz (issue #289): jog, stop and recover on a real board.

One jog moves one axis at traverse speed, in mm and machine coordinates, and is at rest within 350 ms: a longer
request is cut off and the reply holds the accepted distance and a message. It accelerates at the homing jerk; the
normal jerk and the G-code modes stay as they were. The profile below
makes the longest jog 0.27 mm. X stays within 2 mm of where it starts.
"""
import time

import pytest

pytestmark = [pytest.mark.motion, pytest.mark.persists, pytest.mark.dialect("d449"), pytest.mark.timeout(60)]

LONGEST = 0.272         # mm at xjh 50


@pytest.fixture
def x(tg, keep):
    keep("xvm", "xjm", "xjh", "sl")
    for token, value in dict(xvm=1200, xjm=20, xjh=50, sl=0).items():
        tg.set(token, value, allow="slow, soft X for relative jogs")
    tg.send_gcode("G21 G90 G64 G28.3 X0", check=True, allow="X zero where it stands")
    yield tg
    tg.send_raw(b"~")
    tg.wait_idle()
    assert tg.get("xjm") == 20, "the jog left another jerk behind"
    tg.send_gcode("G21 G90 G64 G0 X0", allow="back")
    tg.wait_idle()


def jog(tg, distance, axis="x"):
    reply = tg.send_json({f"jogd{axis}": distance}, allow="relative jog")
    return reply.status, reply.body.get(f"jogd{axis}")


def test_message_only_when_cut_off(x):
    body = x.send_json({"jogdx": 50}, allow="relative jog").body
    assert body["msg"] == "jog clipped" and body["jogdx"] == pytest.approx(LONGEST, abs=0.002)
    x.wait_idle()
    assert "msg" not in x.send_json({"jogdx": 0.1}, allow="relative jog").body


def rest(tg):
    tg.wait_idle()
    return tg.get("mpox")


def test_jogs_add_up_in_any_mode_and_leave_the_modes(x):
    for modes in ("G21 G90 G64", "G21 G91 G61.1", "G20 G91 G80", "G21 G90 G80"):
        x.send_gcode(modes, check=True)
        before = [x.get(t) for t in ("unit", "dist", "path", "momo", "coor", "frmo")]
        start = rest(x)
        assert jog(x, 0.1) == (0, pytest.approx(0.1))
        x.wait_idle()
        assert jog(x, 0.1) == (0, pytest.approx(0.1))
        x.wait_idle()
        assert jog(x, -0.05) == (0, pytest.approx(-0.05))
        x.wait_idle()
        assert [x.get(t) for t in ("unit", "dist", "path", "momo", "coor", "frmo")] == before
        assert rest(x) - start == pytest.approx(0.15, abs=0.003)


@pytest.mark.parametrize("path", ["G64", "G61.1"])
def test_long_request_is_cut_off_and_at_rest_in_time(x, path, record):
    x.send_gcode(path, check=True)
    sent = time.monotonic()
    status, accepted = jog(x, 50)
    assert status == 0 and accepted == pytest.approx(LONGEST, abs=0.002)
    while x.get("cycs") != 0:
        assert time.monotonic() - sent < 1
    took = time.monotonic() - sent
    record("command to idle, seconds, polled over serial", took)
    assert took < 0.4                                   # 350 ms and one poll
    assert rest(x) == pytest.approx(accepted, abs=0.002)


def test_refused_while_moving_and_while_a_job_runs(x):
    refused = x.dialect.status("COMMAND_NOT_ACCEPTED")
    assert jog(x, 0.27)[0] == 0
    assert jog(x, 0.1)[0] == refused
    assert rest(x) == pytest.approx(0.27, abs=0.002)
    assert x.send_json({"rt": {"job": 1}}).status == 0
    try:
        assert jog(x, 0.1)[0] == refused
    finally:
        x.send_json({"rt": {"job": 0}})
    assert rest(x) == pytest.approx(0.27, abs=0.002)


def test_feedhold_then_resume_finishes_the_jog(x):
    assert jog(x, 0.27)[0] == 0
    time.sleep(0.08)
    x.send_raw(b"!")
    time.sleep(0.6)
    assert x.get("hold") == x.dialect.hold("HOLD")
    held = x.get("mpox")
    assert 0 <= held < 0.27
    assert jog(x, 0.1)[0] == x.dialect.status("COMMAND_NOT_ACCEPTED")
    x.send_raw(b"~")
    assert rest(x) == pytest.approx(0.27, abs=0.002)


def test_feedhold_then_flush_drops_the_rest_and_the_next_jog_starts_there(x):
    assert jog(x, 0.27)[0] == 0
    time.sleep(0.08)
    x.send_raw(b"!")
    time.sleep(0.6)
    x.send_raw(b"%")
    time.sleep(0.3)
    stopped = rest(x)
    assert 0 <= stopped < 0.27
    assert jog(x, 0.1) == (0, pytest.approx(0.1))
    assert rest(x) == pytest.approx(stopped + 0.1, abs=0.002)


def test_alarm_stops_the_jog_and_clear_allows_the_next(x):
    assert jog(x, 0.27)[0] == 0
    x.send_json({"alarm": None})
    time.sleep(0.6)
    assert jog(x, 0.1)[0] != 0
    x.clear_alarm()
    start = rest(x)
    assert jog(x, 0.1) == (0, pytest.approx(0.1))
    assert rest(x) == pytest.approx(start + 0.1, abs=0.002)


def test_gcode_job_runs_as_usual_after_a_stopped_jog(x):
    assert jog(x, 0.27)[0] == 0
    time.sleep(0.08)
    x.send_raw(b"!")
    time.sleep(0.6)
    x.send_raw(b"%")
    time.sleep(0.3)
    rest(x)
    assert x.get("xjm") == 20
    x.send_gcode("G21 G90 G1 X1 F120", check=True, allow="within 1 mm")
    assert jog(x, 0.1)[0] == x.dialect.status("COMMAND_NOT_ACCEPTED")     # not while it moves
    x.send_gcode("G1 X0.5", check=True, allow="and back")
    x.send_gcode("G91 G1 X0.25", check=True, allow="relative")
    assert rest(x) == pytest.approx(0.75, abs=0.002)


def test_stack_left_after_jogs(x, record):
    before = x.get("fstk")
    for _ in range(5):
        assert jog(x, 0.1)[0] == 0
        x.wait_idle()
        assert jog(x, -0.1)[0] == 0
        x.wait_idle()
    after = x.get("fstk")
    record("fstk before and after ten relative jogs", (before, after))
    assert after >= 1024
