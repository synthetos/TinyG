"""N116: a deferred G10 save starts while a line-mode host streams after a failed G38.2 (GitHub #323).

Found by the fuzz soak (b2 seed 483524074, 2026-12-05, replicated after a reset): a G10 L20 P1 queued behind moves,
then a G38.2 that never tripped. After the probe alarm every later line was refused with 204 as expected, until the
board went silent for about 60 ms: the deferred G10 save writing two offset values to EEPROM, about 30 ms each with
serial interrupts masked (cm_coords.c, tests/host/test_n83_g10_waits_for_quiet.py). The lines that arrived in that
window came back as status 13 "input lost", fewer replies than lines (433 lines, 430 replies), and the line-mode
footer then claimed 12 free slots of 10.

cm_deferred_write_callback() waits for G10_QUIET_MS without a received byte. The probe callback returns EAGAIN ahead
of it for the whole probe, and the host, out of slots, had sent nothing since before the probe started, so when the
probe failed the wire looked seconds quiet. The callback saved as soon as the first alarm replies had gone out - and
those replies are what the host answers with its next lines.

Bench: Z-min is the only probe input with nothing connected, so the probe always misses (as E072).
"""
import pytest

from tinyg_hil import sender

pytestmark = [pytest.mark.dialect("d449"), pytest.mark.motion, pytest.mark.persists, pytest.mark.streaming]

SHUTTLES = 20
FILLER = 150


def use_zmin_probe(tg, keep):
    """Make Z-min the only probe input (find_probe_switch() errors on two)."""
    for token in ("xsn", "xsx", "ysn", "ysx", "zsx", "asn", "asx"):
        if tg.get(token) == 4:
            keep(token)
            tg.set(token, 0)
    keep("zsn")
    tg.set("zsn", 4)


def program():
    # The short moves fill the planner, so the G38.2 and the lines behind it wait in the line buffers while the host,
    # out of slots, goes silent: the board last sees input before the probe starts, as in the soak.
    return ([
        "G91 G1 X3 F600",                   # a move in progress...
        "G10 L20 P1 X-1 Z0.46",             # ...so the G54 save is deferred until the machine is at rest
        "G1 X-3 F600",
    ] + ["G1 X0.2 F600", "G1 X-0.2 F600"] * SHUTTLES
      + ["G38.2 Z-1 F60"]                   # free air for 1 s: alarms "Probe did not trip"
      + ["G1 X1 F300"] * FILLER             # refused while alarmed, each with its own 204
      + ["M2"])                             # clears the alarm (and restores G90)


@pytest.mark.bug("N116", on=["d449"])
def test_lines_after_failed_probe_each_get_one_reply(tg, keep, record):
    use_zmin_probe(tg, keep)
    keep("g54x", "g54z")
    for token, value in {"ej": 1, "qv": 1, "rxm": 1, "ex": 1}.items():
        keep(token)
        if tg.get(token) != value:
            tg.set(token, value)
    try:
        try:
            res = sender.stream(tg, program(), "line", timeout=30)
        except Exception as exc:                # a stall or the timeout: the partial result says what was lost
            res = getattr(exc, "result", None)
            if res is None:
                raise
        lost = tg.dialect.status("BUFFER_FULL")
        counts = {}
        for _, status, _ in res.errors:
            counts[status] = counts.get(status, 0) + 1
        record("n116", {"lines": res.lines, "acked": res.acked, "error_statuses": counts,
                        "exceptions": res.exceptions[:3], "max_free": max((f for f, _ in res.footers), default=None),
                        "completion": res.completion})
        assert counts.get(lost, 0) == 0, f"{counts[lost]} lines came back as input lost (13)"
        assert res.acked == res.lines, f"{res.lines - res.acked} lines got no reply"
        assert max(f for f, _ in res.footers) <= 10, "line-mode footer reported more free slots than exist"
    finally:
        tg.drain(quiet=0.5)
        tg.clear_alarm()
        tg.send_gcode("G90", check=True)
        tg.send_gcode("G91 G1 Z1 F600", check=True, allow="back up from the probe")
        tg.send_gcode("G90", check=True)
        tg.wait_idle(timeout=10)
