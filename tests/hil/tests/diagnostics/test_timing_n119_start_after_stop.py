"""Timing gate N119: does the move after a stop start from rest, on the real step pulses?

tests/bugs/test_n119_start_after_stop.py judges the firmware's own speed reading. This one records the X (M1)
step pulses with the Saleae: a jog from rest (the reference), a jog stopped at full speed with '!' and flushed
with '%', one second of standing still, then a new jog. Each jog is a burst of pulses; the first 0.05 mm of the
burst after the stop is compared with the first 0.05 mm of the reference burst.

From rest at jerk 20 the first 0.05 mm takes about 150 ms (mean 20 mm/min); entered at the stopped block's
planned speed of 300 mm/min it takes 10 ms. No ICE halts and no polling during a start. The capture (.sal) and
its raw edges are kept in the run directory beside run.json.
"""
import time

import pytest

from tinyg_hil import benches, saleae

pytestmark = [pytest.mark.diagnostic, pytest.mark.motion, pytest.mark.persists, pytest.mark.timing,
              pytest.mark.dialect("d449"), pytest.mark.timeout(180)]

PIECE, FEED, JERK = 0.75, 300, 20
MOVE = "0.75 mm X pieces at 300 mm/min"
WINDOW = 0.05                   # mm at the start of a burst
GAP = 0.25                      # s without a pulse: the machine stood still
SLOWEST = 120.0                 # mm/min: mean speed over WINDOW that a start from rest stays under


def _bench(tg):
    bench = benches.load().get(tg.transport.port) or {}
    if not bench.get("saleae"):
        pytest.skip(f"no Saleae recorded for {tg.transport.port}")
    chan = {v: int(k) for k, v in bench["saleae_channels"].items()}
    if "M1 step" not in chan:
        pytest.skip("M1 step is not on the analyzer")
    return bench, chan["M1 step"]


def _pieces(tg, count, sign=1):
    line = f"G1 X{sign * PIECE:g} F{FEED}"
    tg.guard.check_gcode(line, MOVE)
    tg.transport.write((line + "\n").encode() * count)          # one write: they arrive together
    for _ in range(count):
        assert tg.wait_for(lambda e: e.kind == "response", 2.0).data["f"][1] == 0


def _bursts(rises):
    bursts = [[rises[0]]] if rises else []
    for before, t in zip(rises, rises[1:]):
        if t - before > GAP:
            bursts.append([])
        bursts[-1].append(t)
    return bursts


def _start_speed(burst, spm):
    """Mean speed (mm/min) over the first WINDOW mm of a burst."""
    n = max(4, round(WINDOW * spm))
    assert len(burst) > n, f"burst of {len(burst)} pulses is shorter than {WINDOW} mm"
    return n / spm / (burst[n] - burst[0]) * 60


@pytest.mark.parametrize("sign", [1, -1], ids=["same-direction", "reverse"])
def test_step_train_after_stop_starts_from_rest(tg, keep, record, request, sign):
    bench, step = _bench(tg)
    recorder = request.config._tinyg_recorder
    assert recorder, "run records required: the capture is the evidence"
    assert tg.get("1ma") == 0, "X must be motor 1"
    spm = 360.0 / tg.get("1sa") * tg.get("1mi") / tg.get("1tr")
    keep("xvm", "xfr", "xjm")
    tg.set("xvm", FEED)
    tg.set("xfr", FEED)
    tg.set("xjm", JERK)
    tg.send_gcode("G21 G91", check=True)
    tg.wait_idle()
    home = tg.get("posx")
    name = f"n119-start-after-stop-{'same' if sign > 0 else 'reverse'}"
    try:
        with saleae.Capture(bench["saleae"], channels=[step], seconds=None, save_as=recorder.dir / name) as cap:
            time.sleep(0.5)
            _pieces(tg, 2)                                      # reference: from rest, nothing stopped before it
            tg.wait_idle(timeout=10)
            time.sleep(0.6)
            _pieces(tg, 6)                                      # the jog that is stopped
            end = time.monotonic() + 3
            while tg.send_json({"vel": None}, check=True).body["vel"] < 0.9 * FEED:
                assert time.monotonic() < end, f"never reached {FEED} mm/min"
            tg.send_raw(b"!")
            end = time.monotonic() + 5
            while tg.get("hold") != 6:                          # FEEDHOLD_HOLD
                assert time.monotonic() < end, "the hold was not reached"
            tg.send_raw(b"%")
            tg.wait_idle(timeout=5)
            assert tg.get("hold") == 0
            time.sleep(1.0)                                     # the machine has been standing for a while
            _pieces(tg, 2, sign)                                # the start under test
            tg.wait_idle(timeout=10)
            time.sleep(0.5)
        rises = saleae.rising(cap.edges()[step])
    finally:
        tg.wait_idle(timeout=10)
        tg.send_gcode(f"G90 G1 X{home:.4f} F{FEED}", check=True, allow="return to the starting position")
        tg.wait_idle(timeout=30)
    bursts = _bursts(rises)
    assert len(bursts) == 3, f"{len(bursts)} bursts of pulses, expected 3: {[len(b) for b in bursts]}"
    reference, stopped, after = bursts
    jog = round(2 * PIECE * spm)
    result = {"capture": name + ".sal", "edges": name + "-edges.json", "sample_rate": cap.rate, "step_channel": step,
              "steps_per_mm": spm, "pulses": [len(b) for b in bursts], "window_mm": WINDOW,
              "reference_start_mm_min": _start_speed(reference, spm), "start_after_stop_mm_min": _start_speed(after, spm),
              "reference_first_gap_ms": (reference[1] - reference[0]) * 1e3,
              "after_stop_first_gap_ms": (after[1] - after[0]) * 1e3,
              "standing_before_start_s": after[0] - stopped[-1]}
    record("n119_step_train", result)
    assert abs(len(reference) - jog) <= 1 and abs(len(after) - jog) <= 1, f"a 1.5 mm jog is {jog} pulses: {result}"
    assert result["reference_start_mm_min"] < SLOWEST, f"the reference start does not ramp: {result}"
    assert result["start_after_stop_mm_min"] < SLOWEST, \
        (f"the first {WINDOW} mm after the stop ran at {result['start_after_stop_mm_min']:.0f} mm/min from standstill "
         f"(a start that ramps: {result['reference_start_mm_min']:.0f}): {result}")
