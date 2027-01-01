"""Relative jogs (jogdx, jogdy, jogdz; issue #289): at rest within 350 ms, G-code state and jerk unchanged.

The real setters, canonical machine, planner, exec and segment prep run on the host (trajectory_replay). A line
"@ axis distance homing_jerk velocity steps_per_mm" sets up the axis (its normal jerk is a quarter), calls the setter and runs the move to rest. The
time is the sum of the prepared segments; parsing and the loader are not in it, so the bound is the 335 ms the
firmware plans with, not 350. This is not a timing measurement on the AVR.
"""
from pathlib import Path
import math
import subprocess
import tempfile
import unittest

import trajectory_replay as tr
from source_extract import function

ROOT = Path(__file__).resolve().parents[2]
NOT_ACCEPTED = 106
SOFT_LIMIT = 220
PLANNED = 0.335                                        # RELATIVE_JOG_MINUTES, in seconds

HANDLER = r'''
        if (*c == '#') {                               /* set one state for the next jog */
            int v = atoi(c + 2);
            switch (c[1]) {
                case 'j': rt.job = v; break;
                case 'h': cm.hold_state = v; if (v) { cm.cycle_state = CYCLE_MACHINING; } break;
                case 'd': cm.a[AXIS_X].axis_mode = v ? AXIS_DISABLED : AXIS_STANDARD; break;
                case 's': cm.soft_limit_enable = true; cm.homed[AXIS_X] = true;
                          cm.a[AXIS_X].travel_min = 0; cm.a[AXIS_X].travel_max = v; break;
            }
            alarm(0);
            continue;
        }
        if (*c == '@') {
            int axis; float distance, jerk, velocity, steps;
            if (sscanf(c + 1, "%d %f %f %f %f", &axis, &distance, &jerk, &velocity, &steps) != 5) abort();
            finish();
            cm.a[axis].jerk_homing = jerk;
            cm_set_axis_jerk(axis, jerk / 4);
            float recip_jerk = cm.a[axis].recip_jerk;
            cm.a[axis].velocity_max = velocity;
            for (int m = 0; m < MOTORS; m++) {
                if (st_cfg.mot[m].motor_map == axis) {
                    st_cfg.mot[m].steps_per_unit = steps; st_cfg.mot[m].units_per_step = 1 / steps;
                }
            }
            st_refresh_move_time();
            GCodeState_t before, after;
            memcpy(&before, &cm.gm, sizeof(before));
            float from = cm.gmx.position[axis];
            nvObj_t nv;
            memset(&nv, 0, sizeof(nv));
            nv.value_flt = distance;
            stat_t (*const jog[])(nvObj_t *) = { cm_run_jogdx, cm_run_jogdy, cm_run_jogdz };
            stat_t status = jog[axis](&nv);
            memcpy(&after, &cm.gm, sizeof(after));
            bool modes = before.motion_mode == after.motion_mode && before.path_control == after.path_control &&
                before.distance_mode == after.distance_mode && before.units_mode == after.units_mode &&
                before.feed_rate_mode == after.feed_rate_mode && before.feed_rate == after.feed_rate &&
                before.coord_system == after.coord_system && before.select_plane == after.select_plane &&
                before.absolute_override == after.absolute_override &&
                cm.a[axis].jerk_max == jerk / 4 && cm.a[axis].recip_jerk == recip_jerk;
            printf("JOG %u %.9g %.9g %d %d %d %u\n", status, (double)nv.value_flt,
                   (double)(cm.gmx.position[axis] - from), modes, mp_startup_is_pending(),
                   PLANNER_BUFFER_POOL_SIZE - mb.buffers_available, cm.machine_state);
            if (status == STAT_OK) { finish(); printf("REST %.9g\n", (double)(mr.position[axis] - from)); }
            alarm(0);
            continue;
        }
'''


def patch(driver):
    old = "        if (*c == '{') {\n"
    assert driver.count(old) == 1, "driver input loop not found"
    return driver.replace(old, HANDLER + old)


class RelativeJog(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls._tmp = tempfile.TemporaryDirectory()
        cls.exe = tr.build(ROOT, Path(cls._tmp.name), patch)

    @classmethod
    def tearDownClass(cls):
        cls._tmp.cleanup()

    def jogs(self, *lines):
        p = subprocess.run([str(self.exe), "28"], input="\n".join(lines) + "\n", capture_output=True, text=True,
                           timeout=120)
        self.assertEqual(p.returncode, 0, p.stderr[-2000:])
        out, collect = [], False
        for line in p.stdout.splitlines():
            f = line.split()
            if f[0] == "JOG":
                out.append(dict(status=int(f[1]), accepted=float(f[2]), moved=float(f[3]), modes=f[4] == "1",
                                startup=f[5] == "1", blocks=int(f[6]), state=int(f[7]), time=0.0, dts=[], v=[]))
                collect = int(f[1]) == 0
            elif f[0] == "SEG" and collect:
                out[-1]["time"] += float(f[1]) * 60
                out[-1]["v"].append(float(f[6]))
            elif f[0] == "REST":
                out[-1]["rest"], collect = float(f[1]), False
        return out

    def test_at_rest_in_time_for_every_setting(self):
        asked, got = [], []
        for steps in (80, 1280):                       # one run each: new steps/mm would move the step targets
            cases = [(distance, jerk, velocity, steps) for jerk in (1, 5, 20, 50, 100, 500, 2000, 5000, 20000)
                     for velocity in (10, 100, 600, 1500, 5000, 16000)
                     for distance in (0.001, 0.01, 0.1, -1, 10, -1000)]
            got += self.jogs("G21 G90", *(f"@ {n % 3} {d} {j} {v} {s}" for n, (d, j, v, s) in enumerate(cases)))
            asked += cases
        self.assertEqual(len(got), len(asked))
        longest = 0
        for case, j in zip(asked, got):
            with self.subTest(case=case):
                self.assertEqual(j["status"], 0)
                self.assertTrue(j["modes"])
                self.assertLessEqual(abs(j["accepted"]), abs(case[0]) * 1.000001)
                self.assertGreater(j["accepted"] * case[0], 0)
                self.assertAlmostEqual(j["rest"], j["accepted"], delta=2e-3)
                self.assertLessEqual(j["time"], PLANNED + 0.003)
                longest = max(longest, j["time"])
        print(f"relative jog: longest {longest * 1000:.1f} ms in {len(asked)} cases")

    def test_shortened_distance(self):
        for jerk, velocity, expected in ((20, 16000, 0.109), (100, 16000, 0.544), (500, 1500, 2.72)):
            j = self.jogs("G21 G90", f"@ 0 1000 {jerk} {velocity} 80")[0]
            self.assertAlmostEqual(j["accepted"], expected, delta=0.01)
            self.assertGreater(j["time"], 0.32)            # the limit is used, not only respected

    def test_two_halves_start_at_once_and_join_in_exact_stop_mode(self):
        for mode in ("G61", "G61.1", "G64"):
            with self.subTest(mode=mode):
                j = self.jogs("G21 G90 " + mode, "@ 0 0.5 100 16000 80")[0]
                self.assertEqual((j["status"], j["blocks"], j["startup"], j["modes"]), (0, 2, False, True))
                middle = j["v"][len(j["v"]) // 4:-(len(j["v"]) // 4)]
                self.assertGreater(min(middle), 0.3 * max(j["v"]))   # no stop where the halves meet

    def test_modes_and_units_do_not_apply(self):
        for modes in ("G20 G91", "G21 G90 G55", "G91 G93", "G20 G90 G80", "G21 G91 G18"):
            with self.subTest(modes=modes):
                j = self.jogs(modes, "@ 1 0.1 100 1500 80", "@ 1 -0.1 100 1500 80")
                self.assertEqual([x["status"] for x in j], [0, 0])
                self.assertTrue(all(x["modes"] for x in j))
                self.assertAlmostEqual(j[0]["rest"], 0.1, places=5)
                self.assertAlmostEqual(j[1]["rest"], -0.1, places=5)

    def test_refused_without_moving(self):
        for state in ("#j1", "#h6", "#d1"):
            with self.subTest(state=state):
                j = self.jogs("G21 G90", state, "@ 0 0.1 100 1500 80")[0]
                self.assertEqual((j["status"], j["moved"], j["blocks"], j["modes"]), (NOT_ACCEPTED, 0, 0, True))

    def test_soft_limit_is_tested_on_the_whole_move(self):
        # from 0.7 mm, 0.3 of the 0.4 mm fits below 1 mm: the first half alone would pass
        ok = self.jogs("G21 G90", "#s1", "@ 0 0.5 500 1500 80")
        self.assertEqual(ok[0]["status"], 0)
        over = self.jogs("G21 G90", "#s1", "@ 0 0.7 500 1500 80", "@ 0 0.4 500 1500 80")[1]
        self.assertEqual((over["status"], over["moved"], over["blocks"], over["modes"]), (SOFT_LIMIT, 0, 0, True))

    def test_limit_switch_does_not_brake_above_the_homing_jerk(self):
        source = (ROOT / "firmware/tinyg/plan_exec.c").read_text()
        code = r'''
#include <math.h>
#include <stdio.h>
#include <stdint.h>
#define AXES 6
#define EPSILON 0.00001f
#define JERK_MULTIPLIER 1000000.0f
#define max(a, b) ((a) > (b) ? (a) : (b))
typedef struct { float unit[AXES], jerk; } mpBuf_t;
struct { struct { float jerk_max, jerk_homing; } a[AXES]; } cm;
''' + function(source, r"static float _fast_stop_ratio\([^;{}]*\)(?=\s*\{)") + r'''
int main(void) {
    cm.a[0].jerk_max = 20; cm.a[0].jerk_homing = 100;
    mpBuf_t g0 = { { 1 }, 20e6f }, jog = { { -1 }, 100e6f };
    printf("%g %g", _fast_stop_ratio(&g0), _fast_stop_ratio(&jog));
}
'''
        with tempfile.TemporaryDirectory() as tmp:
            c, exe = Path(tmp) / "ratio.c", Path(tmp) / "ratio"
            c.write_text(code)
            subprocess.run(["cc", "-std=gnu99", str(c), "-lm", "-o", str(exe)], check=True)
            self.assertEqual(subprocess.check_output([str(exe)], text=True), "5 1")


if __name__ == "__main__":
    unittest.main()
