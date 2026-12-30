"""Software switches through the Atmel-ICE (pass --ice): the firmware must see the simulated inputs."""
import re
import time

import pytest

pytestmark = pytest.mark.ice


def _input(tg, n):
    """Firmware input state via text mode ($inN), which is valid even where the JSON form is not (E081)."""
    for line in tg.send_text(f"$in{n}"):
        m = re.match(rf"Input {n} state:\s*(-?\d+)", line)
        if m:
            return int(m.group(1))
    raise AssertionError(f"no 'Input {n} state' line")


@pytest.mark.matrix("switch-types")
@pytest.mark.settings(xsn=1)                # X min enabled as a homing switch, whatever the bench has
def test_close_and_open_x_min_is_seen_by_firmware(tg, switches):
    before = _input(tg, 1)
    switches.close("x", "min")
    time.sleep(0.1)                         # past the switch lockout
    during = _input(tg, 1)
    switches.open("x", "min")
    time.sleep(0.1)
    after = _input(tg, 1)
    assert (before, during, after) == (0, 1, 0)


@pytest.mark.profile("switches-no")
@pytest.mark.settings(xsx=1)                # X max homing-only: a limit there would alarm the move it watches
def test_mounted_switch_follows_position(tg, switches, record):
    switches.mount("x", "max", at=0.5)
    tg.send_gcode("G91 G1 X1 F120", check=True, allow="1 mm X move across a software switch")
    tg.wait_idle()
    if switches.frames:                                 # firmware mount (test-hooks build)
        status = switches.mount_status("x", "max")
        record("mount_status", status)
        assert status["trips"] == 1 and status["closed"]
        trip_at = status["trip_at"]
    else:
        t0 = switches.samples[0][0] if switches.samples else 0
        record("follower_samples", [(round(t - t0, 3), round(p, 4)) for t, _, p in switches.samples[::5]])
        tripped = [t for t in switches.trips if t[1:4] == ("x", "max", True)]
        assert tripped, "mounted switch never closed"
        trip_at = tripped[0][4]
    assert trip_at == pytest.approx(0.5, abs=0.1)
    tg.send_gcode("G91 G1 X-1 F600", allow="move back")
    tg.wait_idle()
