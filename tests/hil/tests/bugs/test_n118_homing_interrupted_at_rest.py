"""N118: an interrupted G28.2 reports 240 and ends at rest, at the position where the axis stopped.

cycle_homing.c: a feedhold or a switch edge that is not the homing switch stops the search with the hold active.
_homing_axis_latch() then finds the homing switch inactive and fails through _homing_abort() ->
_homing_error_exit() -> _homing_finalize_exit(), which flushed only the planner: the model kept the search target and
the coordinate restore queued behind the hold never ran. The board stayed at stat 5, hold 0, qr 31 with the search end
as its position until a reset (GitHub #326, seen in Run testing for Stop, Pause and a stray switch).

Two ways in, on a small X envelope with software switches (TEST_HOOKS=1, --ice): '!' mid-search, and an edge on the
X max switch in limit mode (xsx=2: one homing switch per axis; during homing any enabled switch edge only
stops the move, switch.c, before the normal limit handling). After the 240,
with no '~' or '%': stat 3 (program stop), qr full, hold off, vel 0, X not homed, and a reported X that agrees with
the runtime position where X stopped (mr.position), not the end of the search. Runtime agreement only: the step
counters are rewritten from the runtime, so this is not an independent step count.
"""
import time

import pytest

pytestmark = [pytest.mark.ice, pytest.mark.motion, pytest.mark.resets_board,
              pytest.mark.dialect("d449"), pytest.mark.profile("switches-no"),
              pytest.mark.bug("N118", on=[])]

SETTINGS = {"xsn": 1, "xsx": 2, "xtn": -2, "xtm": 2, "xsv": 120, "xlv": 60, "xlb": 1, "xzb": 0.2}
SEARCH_END = -5.0           # search travel: the envelope (xtm - xtn = 4) plus the latch backoff (xlb 1)


def _stopped(tg, timeout=3.0):
    """Wait for the board to settle with no further input than GETs; return the last sample."""
    end = time.monotonic() + timeout
    s = {}
    while time.monotonic() < end:
        s = {t: tg.get(t) for t in ("stat", "qr", "hold", "vel", "mpox")}
        if (s["stat"] == tg.dialect.stat("PROGRAM_STOP") and s["qr"] == tg.planner_buffers
                and s["hold"] == tg.dialect.hold("OFF") and s["vel"] == 0):
            return True, s
        time.sleep(0.1)
    return False, s


@pytest.mark.parametrize("interrupt", ["feedhold", "stray_switch"])
def test_interrupted_homing_ends_at_rest(tg, keep, switches, ice, record, interrupt):
    if "test_hook" not in ice.symbols.sym:
        pytest.skip("requires TEST_HOOKS=1; halted pin writes do not exercise port edges")
    keep(*SETTINGS)
    for token, value in SETTINGS.items():
        tg.set(token, value, allow="small X homing envelope for the interrupted-homing test")
    settled = False
    try:
        switches.unmount_all()
        switches.open("x", "min")
        switches.open("x", "max")
        time.sleep(0.1)
        tg.send_gcode("G21 G90", check=True)
        tg.send_gcode("G28.3 X0", check=True, allow="seed bare-board X machine position")
        tg.wait_idle()
        mark = len(tg.transport.history)
        tg.send_gcode("G28.2 X0", allow="X homing search, interrupted after about 1 mm")
        end = time.monotonic() + 3                     # prove the search is moving before interrupting it
        while tg.get("vel") <= 0:
            assert time.monotonic() < end, "the homing search did not start"
            time.sleep(0.05)
        time.sleep(0.3)                                # 120 mm/min: about 1 mm into the 5 mm search
        if interrupt == "feedhold":
            tg.send_raw(b"!")
        else:
            switches.pulse("x", "max", ms=20)          # an enabled limit switch, not the homing switch
        failed = tg.dialect.status("HOMING_CYCLE_FAILED")
        end = time.monotonic() + 5
        errors = []
        while time.monotonic() < end and not errors:
            errors = [e for e in tg.transport.history[mark:]
                      if (e.kind == "exception" and e.data["er"].get("st") == failed) or
                         (e.kind == "response" and (e.data.get("f") or [0, 0])[1] == failed)]
            time.sleep(0.05)
        record("homing_error_lines", [e.raw for e in errors])
        assert errors, "no homing error (240) after the interruption"
        settled, s = _stopped(tg)
        with ice.halted():
            snap = ice.peek_many(["cm.cycle_state", "cm.hold_state", "cm.homed[0]",
                                  "mr.position[0]"])
        record("after_240", {"get": s, "ice": snap})
        assert settled, f"board not at rest after 240 without '~' or '%': {s}"
        assert snap["cm.homed[0]"] == 0, "an interrupted homing marked X homed"
        assert snap["cm.cycle_state"] == 0 and snap["cm.hold_state"] == 0
        assert s["mpox"] == pytest.approx(snap["mr.position[0]"], abs=0.001), "reported X differs from the runtime"
        assert s["mpox"] > SEARCH_END + 0.5, f"reported X {s['mpox']} is the search end, not where X stopped"
        assert -2.5 < s["mpox"] < -0.2, f"X stopped at {s['mpox']}, expected about 1 mm into the search"
    finally:
        switches.unmount_all()
        switches.open("x", "min")
        switches.open("x", "max")
        if not settled:
            tg.reset()          # 450.07 stays stuck until a reset
