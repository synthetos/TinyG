"""N115: a line holding a NUL byte is dropped with no reply, or runs cut short at the NUL (GitHub #322).

xio_gets_usart() stores 0x00 like any other byte and ends the line only at CR or LF. In line mode _post_buffer()
(xio.c) then treats a line whose first byte is NUL as blank and frees it without a reply; in character mode
_dispatch_kernel() sees an empty string and, in JSON mode, answers nothing. A NUL later in the line ends the string
there, so the front of the line runs on its own. A host counting replies stalls for good; a UTF-16 G-code file (common
from Windows editors) starts nearly every line with a NUL. Found by the fuzz soak replaying a file attached to a g2
issue (Katelin_Test_3Digit, UTF-16 LE): 1 reply in 600 s, 6 of 6 runs on two boards.

Expected (follow LinuxCNC: input that cannot be read is refused, not dropped): one error reply per line that holds a NUL
among other content, and none of it runs. A line of only NULs and white space is a blank line, as a bare CR or LF is,
so UTF-16 text (NUL between CR and LF) gets one reply per line. Character-mode footers still count every byte.
"""
import time

import pytest

pytestmark = [pytest.mark.dialect("d449"), pytest.mark.persists]


def _replies(tg, n, timeout=2.0):
    """The next n line responses (tid-less {"r":...}), then anything else that arrives within 0.3 s."""
    out, end = [], time.monotonic() + timeout
    while len(out) < n:
        ev = tg.transport.next_event(max(0.0, end - time.monotonic()))
        if ev is None:
            break
        if ev.kind == "response":
            out.append(ev)
    extra = [ev for ev in tg.transport.drain(quiet=0.3) if ev.kind == "response"]
    return out, extra


@pytest.fixture(params=[1, 0], ids=["line-mode", "char-mode"])
def rxm(request, tg, keep):
    """The receive mode under test (parametrized here, or per test with indirect=True)."""
    keep("rxm", "ej")
    tg.set("ej", 1)
    tg.set("rxm", request.param, allow="test both receive modes")
    tg.get("fb")                                # E079: the first line after a receive-mode switch may be garbled
    tg.drain()
    tg.send_gcode("G90", check=True)
    return request.param


CASES = {
    # wire bytes, the status of each reply (one per entry), the bytes those replies' footers count in character mode
    "leading-nul": (b"\x00G91\n", ["MALFORMED"], 5),
    "nul-in-line": (b"G90\x00G91\n", ["MALFORMED"], 9),
    "utf16-line": (b"\x00G\x009\x001\x00\r\x00\n", ["MALFORMED"], 8),   # NUL LF after it: blank, counted next
}


@pytest.mark.bug("N115", on=["d449"])
@pytest.mark.parametrize("case", list(CASES))
def test_nul_line_gets_one_reply_and_does_not_run(tg, record, rxm, case):
    wire, expect, counted = CASES[case]
    codes = {"MALFORMED": tg.dialect.status("INVALID_OR_MALFORMED_COMMAND"), "OK": 0}
    tg.transport.write(wire)
    got, extra = _replies(tg, len(expect))
    record("n115", {"rxm": rxm, "wire": wire.hex(), "replies": [e.raw for e in got + extra]})
    assert len(got) == len(expect) and not extra, f"{len(got) + len(extra)} replies for {len(expect)} lines"
    assert [e.data["f"][1] for e in got] == [codes[s] for s in expect]
    if rxm == 0:                                # character-mode footers count the bytes taken (E164)
        assert sum(e.data["f"][2] for e in got) == counted, "footer byte count drifted"
    assert tg.get("dist") == 0, "part of a NUL line ran (G91)"
    assert tg.send_gcode("G90").status == 0, "the next line was not answered normally"


@pytest.mark.parametrize("rxm", [pytest.param(1, id="line-mode"),       # already blank on edge-next: a guard only
                                 pytest.param(0, id="char-mode", marks=pytest.mark.bug("N115", on=["d449"]))],
                         indirect=True)
def test_nul_only_line_is_blank(tg, record, rxm):
    """No reply for a line of only NULs, as for a bare CR or LF; in character mode its bytes ride on the next reply."""
    wire = b"\x00\x00\n" + b"G90\n"
    tg.transport.write(wire)
    got, extra = _replies(tg, 1)
    record("n115", {"rxm": rxm, "wire": wire.hex(), "replies": [e.raw for e in got + extra]})
    assert len(got) == 1 and not extra, f"{len(got) + len(extra)} replies for 1 line"
    assert got[0].data["f"][1] == 0
    if rxm == 0:
        assert got[0].data["f"][2] == len(wire), "footer byte count drifted"
