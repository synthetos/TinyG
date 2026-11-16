"""N112: refuse unresolvable absolute motor positions before a DDA PANIC.

At 1280 steps/mm, X500000 produces absolute binary32 step targets spaced
64 steps apart. A subsequent 20 mm feed can demand 256 steps in 243 DDA
ticks. The numeric range guard must refuse the rebase without an alarm or
state change; soft limits are deliberately off. Stock runs the follow-up
move to retain evidence of the original failure, then recovers with ^X.
"""
import time

import pytest

pytestmark = [
    pytest.mark.motion, pytest.mark.persists, pytest.mark.resets_board,
    pytest.mark.dialect("d449"), pytest.mark.timeout(45),
    pytest.mark.bug("N112", on=["d449"]),
]


def test_n112_large_rebase_is_refused_without_panic(tg, keep, record):
    motors = [m for m in (1, 2, 3, 4) if tg.get(f"{m}ma") == 0]
    if not motors:
        pytest.skip("no motor mapped to X")
    keep("sl", "xvm", "xfr", "xjm",
         *(f"{m}{suffix}" for m in motors for suffix in ("sa", "mi", "tr")))
    tg.send_gcode("G21 G90 G94 G92.1 G49 G54", check=True)
    tg.send_gcode("G28.3 X0", check=True, allow="N112 initial position")
    for m in motors:
        for suffix, value in (("sa", 1.8), ("mi", 8), ("tr", 1.25)):
            tg.set(f"{m}{suffix}", value, allow="N112 1280 steps/mm")
    for token, value in (("sl", 0), ("xvm", 20000), ("xfr", 20000), ("xjm", 5000)):
        tg.set(token, value, allow="N112 reproducer limits")
    mark = len(tg.transport.history)
    result = {}
    try:
        reply = tg.send_gcode("G28.3 X500000", allow="N112 numeric range regression")
        result["rebase_status"] = reply.status
        result["position_after_rebase"] = tg.get("mpox")
        if reply.status == 0:
            tg.send_gcode("G1 X500020 F2100", allow="N112 stock panic reproduction")
            deadline = time.monotonic() + 10
            while time.monotonic() < deadline:
                stat = tg.stat()
                result["stat"] = stat
                if stat in tg.dialect.stats("PANIC", "SHUTDOWN"):
                    break
                if stat in tg.dialect.idle_stats and tg.get("qr") == 32:
                    break
                time.sleep(0.05)
        else:
            result["stat"] = tg.stat()
        result["exceptions"] = [
            event.raw for event in tg.transport.history[mark:] if event.kind == "exception"
        ]
        record("n112", result)
        assert result["rebase_status"] == tg.dialect.status("INPUT_VALUE_RANGE_ERROR"), result
        assert result["position_after_rebase"] == pytest.approx(0, abs=0.001), result
        assert result["stat"] not in tg.dialect.stats("PANIC", "SHUTDOWN", "ALARM"), result
    finally:
        # PANIC requires reset, and reset also prevents huge logical coordinates
        # from reaching the setting-restoration fixture on unfixed firmware.
        tg.reset()
        tg.send_gcode("G21 G90 G28.3 X0", check=True, allow="N112 restore logical origin")
