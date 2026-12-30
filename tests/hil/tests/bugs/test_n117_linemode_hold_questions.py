"""N117: in line mode, questions asked during a feedhold with G-code waiting must keep being answered.

xio.c _readline_linemode(): a control line that arrives in more than one piece is completed in step 2,
then step 3 starts a new filling buffer above it before it is returned. Once answered, the control line
is freed from the middle of the used list and becomes a fragment (_free_processed_buffer), reclaimed only
at used_base - which the G-code waiting behind the full planner holds. Each such question costs one of
the 12 line slots until one is left; a G-code line (a host's bootloader check, ESC 'S' LF) then takes it
and no further input is read until '%'. Seen in Run testing after a USB reconnect during a pause.

Line mode, hold with three lines waiting, then 48 questions split across two writes, then ESC S LF, then
12 more questions: every question must be answered, and f[2] must not fall while the hold lasts.
"""
import json
import time

import pytest

from tinyg_hil.protocol import Footer

MOVE = "up to 3.1 mm of 0.1 mm +X moves at F30, flushed, then back"
LINE = "G1 X0.1 F30"         # 0.2 s each


def _query(tg, *tokens, timeout=2.0):
    """GET in one line, skipping responses to lines that were written without waiting."""
    tg.transport.write(json.dumps({t: None for t in tokens}, separators=(",", ":")).encode() + b"\n")
    ev = tg.wait_for(lambda e: e.kind == "response" and isinstance(e.body, dict)
                     and all(t in e.body for t in tokens), timeout)
    return ev.body


def _split_question(tg, i, timeout=2.0):
    """A GET written in two pieces, so the board completes it on a later read. Returns f[2] or None."""
    mark = len(tg.transport.history)
    tg.transport.write(b'{"stat":null,')
    time.sleep(0.03)
    tg.transport.write(b'"hold":null}\n')
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        for e in tg.transport.history[mark:]:
            if e.kind == "response" and isinstance(e.body, dict) and "stat" in e.body and "hold" in e.body:
                footer = Footer.from_event(e)
                return footer.count if footer else -1
        time.sleep(0.01)
    return None


@pytest.mark.motion
@pytest.mark.persists
@pytest.mark.dialect("d449")
@pytest.mark.bug("N117", on=["d449"])
def test_questions_answered_in_hold_with_gcode_waiting(tg, keep, record):
    keep("rxm")
    tg.set("rxm", 1)
    start = tg.get("mpox")
    tg.send_gcode("G91", check=True)
    for _ in range(28):
        tg.send_gcode(LINE, check=True, allow=MOVE)
    tg.transport.write((LINE + "\n").encode() * 3)     # these wait for planner buffers in the line pool
    try:
        time.sleep(0.1)
        tg.send_raw(b"!")
        end = time.monotonic() + 3
        while _query(tg, "hold", "vel") != {"hold": tg.dialect.hold("HOLD"), "vel": 0}:
            assert time.monotonic() < end, "feedhold did not reach HOLD"
        held_at = tg.get("mpox")

        credits, unanswered = [], []
        for i in range(48):
            f2 = _split_question(tg, i)
            credits.append(f2)
            if f2 is None:
                unanswered.append(i)
                break
        if not unanswered:
            tg.guard.check_gcode("S", allow="bootloader check line; flushed before it can run")
            tg.transport.write(b"\x1bS\n")                 # a host's AVR109 check: classified as G-code
            time.sleep(0.1)
            for i in range(48, 60):
                f2 = _split_question(tg, i)
                credits.append(f2)
                if f2 is None:
                    unanswered.append(i)
                    break
        record("f2_per_question", credits)
        record("unanswered", unanswered)
        assert not unanswered, f"question {unanswered[0]} got no answer; f[2] before it: {credits[-6:-1]}"
        known = [c for c in credits[:48] if c is not None and c >= 0]
        if known:
            assert min(known) == max(known), f"free line slots fell during the hold: {known}"
        after = _query(tg, "hold", "vel", "mpox")
        assert after["hold"] == tg.dialect.hold("HOLD") and after["vel"] == 0
        assert abs(after["mpox"] - held_at) < 0.0005, "position moved while held"
    finally:
        tg.send_raw(b"%")
        end = time.monotonic() + 15
        while _query(tg, "qr")["qr"] != tg.planner_buffers and time.monotonic() < end:
            time.sleep(0.1)
        tg.drain(quiet=0.3)
        back = start - tg.get("mpox")
        if abs(back) > 0.0005:
            tg.send_gcode(f"G91 G1 X{back:.4f} F600", allow=MOVE)
            tg.wait_idle()
