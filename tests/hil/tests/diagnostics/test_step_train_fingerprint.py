"""Step-train fingerprint: one fixed program, every step line on the Saleae, for comparing two firmware builds.

A release that only moves code must produce the same pulses. The program starts with a dwell, so every block is
planned before the first step and the motion does not depend on when the lines arrived; it then runs lines on
X, Y and Z at several feeds, a diagonal, short segments, two arcs, a dwell and a rapid, and returns to the
start. Each step channel's rising edges are recorded relative to the first pulse of the run.

The test itself checks only that the machine returned and that every channel's pulse count is even (it came
back). The comparison is offline: python -m tinyg_hil.fingerprint RUN_A RUN_B prints, per channel, the pulse
counts and the largest difference in pulse time. Run each build twice: the difference between two runs of one
build is the noise floor.
"""
import json
import time

import pytest

from tinyg_hil import benches, saleae

pytestmark = [pytest.mark.diagnostic, pytest.mark.motion, pytest.mark.timing, pytest.mark.dialect("d449"),
              pytest.mark.timeout(240)]

PROGRAM = """G4 P0.6
G1 X6 F600
G1 X10 Y3 F900
G1 Y6 F300
G1 X9.8 Y6.1
G1 X9.6 Y6.25
G1 X9.4 Y6.3
G1 X9.2 Y6.25
G1 X9 Y6.1
G2 X6 Y3 I-3 J0 F500
G3 X3 Y6 I0 J3
G1 Z1.5 F200
G4 P0.3
G1 X1 Y1 Z0.5 F700
G0 X0 Y0 Z0
""".splitlines()
MOVE = "fingerprint program within X 0..10, Y 0..7, Z 0..1.5"


def test_step_train_fingerprint(tg, record, request):
    bench = benches.bench(tg.transport.port)
    if not bench.get("saleae"):
        pytest.skip(f"no Saleae recorded for {tg.transport.port}")
    recorder = request.config._tinyg_recorder
    assert recorder, "run records required: the capture is the evidence"
    steps = {int(number): name for number, name in bench["saleae_channels"].items() if name.endswith(" step")}
    tg.send_gcode("G21 G90 G94 G17", check=True)
    tg.wait_idle()
    home = {axis: tg.get("pos" + axis) for axis in "xyz"}
    tg.send_gcode("G92 X0 Y0 Z0", check=True)
    try:
        with saleae.Capture(bench["saleae"], channels=sorted(steps), seconds=None,
                            save_as=recorder.dir / "fingerprint") as cap:
            time.sleep(0.3)
            for line in PROGRAM:
                tg.guard.check_gcode(line, allow=MOVE)
            tg.transport.write(("\n".join(PROGRAM) + "\n").encode())      # one write: planned during the dwell
            for _ in PROGRAM:
                assert tg.wait_for(lambda e: e.kind == "response", 10.0).data["f"][1] == 0
            tg.wait_idle(timeout=120)
            time.sleep(0.3)
        edges = cap.edges()
        end = {axis: tg.get("pos" + axis) for axis in "xyz"}
    finally:
        tg.wait_idle(timeout=60)
        tg.send_gcode("G92.1", check=True)
        tg.send_gcode("G90 G0 X{x:.4f} Y{y:.4f} Z{z:.4f}".format(**home), check=True, allow="return to the start")
        tg.wait_idle(timeout=60)
    rises = {steps[ch]: saleae.rising(edges[ch]) for ch in steps}
    first = min(r[0] for r in rises.values() if r)
    out = {name: [round(t - first, 7) for t in r] for name, r in rises.items()}
    (recorder.dir / "fingerprint-rises.json").write_text(json.dumps(out))
    summary = {"capture": "fingerprint.sal", "rises": "fingerprint-rises.json", "sample_rate": cap.rate,
               "pulses": {name: len(r) for name, r in out.items()},
               "last_pulse_s": max(r[-1] for r in out.values() if r), "end_position": end}
    record("fingerprint", summary)
    assert all(abs(end[axis]) < 0.001 for axis in "xyz"), f"did not return to the start: {summary}"
    odd = {name: n for name, n in summary["pulses"].items() if n % 2}
    assert not odd, f"a motor that went out and came back has an odd pulse count: {odd}"
