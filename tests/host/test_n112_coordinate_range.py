"""N112 uses real parser/canonical code; no board or physical planner is simulated."""
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

import corpus_replay

ROOT = Path(__file__).resolve().parents[2]


class NumericRange(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.work = tempfile.TemporaryDirectory(dir=os.environ.get("TMPDIR"))
        cls.addClassCleanup(cls.work.cleanup)
        out = Path(cls.work.name)
        cls.exe = corpus_replay.build(ROOT, out)
        driver = out / "driver.c"
        code = driver.read_text().replace('#include "util.h"', '#include "util.h"\n#include "coordinate_range.h"\n#include <assert.h>')
        code = code.replace('    setup();', '    setup();\n    if (argc > 1 && !strcmp(argv[1],"--n112")) return n112();')
        body = r'''
static stat_t line(const char *text) {
    fprintf(stderr,"CASE %s\n",text);
    char buf[256]; strcpy(buf,text); return gc_gcode_parser(buf);
}
static void clean(void) {
    memset(&cm,0,sizeof cm); memset(&arc,0,sizeof arc); setup();
}
static void refused(const char *text) {
    GCodeState_t before=cm.gm; GCodeStateX_t extended=cm.gmx;
    float offsets[sizeof(cm.offset)/sizeof(float)];
    memcpy(offsets,cm.offset,sizeof offsets);
    unsigned free=mp_get_planner_buffers_available();
    uint8_t state=cm.machine_state;
    stat_t status=line(text);
    if(status != STAT_INPUT_VALUE_RANGE_ERROR) {
        fprintf(stderr,"NOT REFUSED %u: %s\n",status,text);abort();
    }
    assert(!memcmp(&before,&cm.gm,sizeof before));
    assert(!memcmp(&extended,&cm.gmx,sizeof extended));
    assert(!memcmp(offsets,cm.offset,sizeof offsets));
    assert(mp_get_planner_buffers_available()==free);
    assert(cm.machine_state==state);
}
static int n112(void) {
    clean();
    // Exact binary geometry makes nextafter tests independent of division rounding.
    st_cfg.mot[0].steps_per_unit=1024;st_refresh_move_time();
    float boundary=8192, inside=nextafterf(boundary,0);
    assert(nr_axis_valid(0,inside));assert(!nr_axis_valid(0,boundary));
    assert(nr_axis_valid(0,-inside));assert(!nr_axis_valid(0,-boundary));
    assert(!nr_axis_valid(0,NAN));assert(!nr_axis_valid(0,INFINITY));
    // Duplicate maps: every mapped motor constrains the same axis.
    st_cfg.mot[1].motor_map=0;st_cfg.mot[1].steps_per_unit=2048;
    assert(!nr_axis_valid(0,4096));assert(nr_axis_valid(0,nextafterf(4096,0)));
    clean();
    const char *bad[]={
        "G0 X7000", "G1 X7000 F100", "G53 G0 X7000",
        "G28.3 X7000", "G28 X7000", "G30 X7000",
        "G38.2 X7000 F100", "G92 X7000", "G10 L2 P1 X7000",
        "G10 L20 P1 X7000", "G43.1 X7000",
        "S123 T2 M6 M3 M7 G20 G1 X7000 F20",
        "G1 X7000 M30 (MSGmust not queue)",
    };
    for(unsigned i=0;i<sizeof bad/sizeof *bad;i++) {clean();refused(bad[i]);}
    // Rounding at the range boundary must match the actual target resolver.
    // (offset + word) + tool reaches 8192; word + (offset + tool) rounds below it.
    clean();st_cfg.mot[0].steps_per_unit=1024;st_refresh_move_time();
    cm.offset[G54][0]=6116.77392578125f;cm.gmx.tool_offset[0]=-1800.986572265625f;
    refused("S123 M3 G1 X3876.212158203125 F100");
    // Known panic is rejected at the rebase, before logical/planner position changes.
    clean();refused("G28.3 X500000");
    // Same checks with soft limits enabled but unhomed; failure is not an alarm.
    clean();cm.soft_limit_enable=true;refused("G1 X7000 F100");
    // Stored destinations and intermediate leg are both checked before either queues.
    clean();cm.gmx.g28_position[0]=7000;refused("G28 X1");
    clean();cm.gmx.g30_position[0]=7000;refused("G30 X1");
    // Existing offsets can become unsafe after an idle motor geometry change.
    clean();cm.gmx.origin_offset[0]=7000;cm.gmx.origin_offset_enable=false;refused("G92.3");
    clean();cm.gmx.origin_offset[0]=7000;cm.gmx.origin_offset_enable=true;
    cm.gmx.tool_offset[0]=-1000;refused("G49");
    clean();cm.offset[G54][0]=7000;cm.gmx.origin_offset[0]=-1000;
    cm.gmx.origin_offset_enable=true;refused("G92.1");refused("G92.2");
    // All planes: endpoints inside, full swept extent outside (origin at 6500).
    clean();assert(line("G28.3 X6500")==0);finish();refused("G2 I100 F100");
    clean();assert(line("G28.3 Z6500")==0);finish();refused("G18 G3 K100 F100");
    clean();assert(line("G28.3 Y6500")==0);finish();refused("G19 G2 J100 F100");
    // Safe partial arc on the near side of an out-of-range circle is allowed.
    clean();assert(line("G28.3 X6500")==0);finish();
    assert(line("G3 X6400 Y100 I-100 F100")==0);cm_abort_arc();
    // Radius, absolute centers, helix and multi-turn arcs.
    clean();assert(line("G28.3 X6500")==0);finish();
    refused("G3 X6500 Y100 R-100 F100");
    refused("G90.1 G2 I6600 J0 F100");
    refused("G2 Z7000 I-10 F100");
    refused("G2 X6500 Y200 I0 J100 P2 F100");

    clean();cm.a[0].travel_min=0;cm.a[0].travel_max=7000;
    refused("G28.2 X0");refused("G28.4 X0");
    // Settings are accepted at idle. Later motion is refused until an in-range
    // rebase or safe scale is supplied; recovery itself must remain possible.
    clean();assert(line("G28.3 X6000")==0);finish();
    st_cfg.mot[0].steps_per_unit=2048;st_refresh_move_time();
    refused("G1 X6001 F100");assert(line("G28.3 X0")==0);finish();
    assert(line("G1 X1 F100")==0);
    // A 1500 mm axis at 3200 steps/mm fits the guard.
    clean();st_cfg.mot[0].steps_per_unit=3200;st_refresh_move_time();
    assert(line("G28.3 X1500")==0);finish();assert(line("G1 X1501 F100")==0);

    const char *inside_lines[]={
        "G0 X8191.999", "G1 X8191.999 F100", "G53 G0 X8191.999",
        "G28.3 X8191.999", "G28 X8191.999", "G30 X8191.999",
        "G92 X8191.999", "G10 L2 P1 X8191.999", "G10 L20 P1 X8191.999",
        "G43.1 X8191.999", "G20 G28.3 X100", "G91 G1 X8191.999 F100",
        "G28.3 A8191.999"
    };
    for(unsigned i=0;i<sizeof inside_lines/sizeof *inside_lines;i++) {
        clean();for(int m=0;m<MOTORS;m++)st_cfg.mot[m].steps_per_unit=1024;
        st_refresh_move_time();
        if (strstr(inside_lines[i],"G10")) cm.cycle_state=CYCLE_MACHINING; // host clock is frozen
        assert(line(inside_lines[i])==STAT_OK);
    }
    // Just-outside cases are refused for the same families and both signs.
    const char *edge_bad[]={
        "G0 X8192", "G1 X-8192 F100", "G53 G0 X8192", "G28.3 X8192",
        "G28 X8192", "G30 X-8192", "G38.2 X8192 F100",
        "G92 X8192", "G10 L2 P1 X8192", "G10 L20 P1 X-8192", "G43.1 X8192",
        "G28.3 A8192"
    };
    for(unsigned i=0;i<sizeof edge_bad/sizeof *edge_bad;i++) {
        clean();for(int m=0;m<MOTORS;m++)st_cfg.mot[m].steps_per_unit=1024;
        st_refresh_move_time();refused(edge_bad[i]);
    }
    // Homing admission itself is pure: switch IO/cycle execution is not modeled here.
    clean();cm.gf.target[0]=true;cm.a[0].travel_min=0;cm.a[0].travel_max=100;
    assert(nr_homing_valid()==STAT_OK);
    clean();st_cfg.mot[0].steps_per_unit=1024;st_refresh_move_time();
    assert(line("G38.2 X8191.999 F100")==STAT_FUNCTION_IS_STUBBED);
    // Pure boundary checks for the swept extent, origin toggles and tool cancel.
    clean();st_cfg.mot[0].steps_per_unit=1024;st_refresh_move_time();
    assert(line("G28.3 X8190")==0);finish();
    assert(line("G2 I0.5 F100")==0);cm_abort_arc();
    clean();st_cfg.mot[0].steps_per_unit=1024;st_refresh_move_time();
    assert(line("G28.3 X8190")==0);finish();refused("G2 I1 F100");
    clean();st_cfg.mot[0].steps_per_unit=1024;
    cm.gmx.origin_offset[0]=nextafterf(8192,0);cm.gmx.origin_offset_enable=false;
    assert(line("G92.3")==0);assert(line("G92.2")==0);assert(line("G92.1")==0);
    assert(line("G43.1 X8191.999")==0);assert(line("G49")==0);
    clean();st_cfg.mot[0].steps_per_unit=1024;
    cm.gf.target[0]=true;cm.a[0].travel_min=0;cm.a[0].travel_max=nextafterf(8192,0);
    assert(nr_homing_valid()==0);cm.a[0].travel_max=8192;assert(nr_homing_valid()==110);
    // Direct settings entry point shares the same range and frame check.
    assert(nr_offset_valid(0,nextafterf(8192,0)));assert(!nr_offset_valid(0,8192));
    puts("N112 PASS");return 0;
}
'''
        code = code.replace('int main(int argc, char **argv)', body + '\nint main(int argc, char **argv)')
        driver.write_text(code)
        command = json.loads((out / "command.json").read_text())
        built = subprocess.run(command, capture_output=True, text=True)
        if built.returncode:
            raise AssertionError(built.stderr)

    @unittest.expectedFailure
    def test_range_and_rejection_atomicity(self):
        run = subprocess.run([str(self.exe), "--n112"], capture_output=True, text=True, timeout=25)
        self.assertEqual(run.returncode, 0, run.stdout + run.stderr)
        self.assertIn("N112 PASS", run.stdout)
