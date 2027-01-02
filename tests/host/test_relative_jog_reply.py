"""Replies to a relative jog (issue #289): the accepted distance, and "jog clipped" only if it was shortened.

The real JSON and text parsers, NV list, serializer, response functions and jog setters run on the host, with a
table of four rows. Only the move itself is replaced: it returns a status the test sets.
"""
from pathlib import Path
import json
import platform
import re
import subprocess
import tempfile
import unittest

from source_extract import function

ROOT = Path(__file__).resolve().parents[2]
FIRMWARE = ROOT / "firmware/tinyg"
DEF = r"[^;{}]*\)(?=\s*(?://[^\n]*\s*)?\{)"
MESSAGE = "jog clipped"
SOURCES = ("config", "nv_list", "json_parser", "json_serialize", "text_parser", "util")

PRELUDE = r'''
#include <stdio.h>
#include "tinyg.h"
#include "config.h"
#include "controller.h"
#include "json_parser.h"
#include "text_parser.h"
#include "canonical_machine.h"
#include "planner.h"
#include "report.h"
#include "runtime.h"
#include "stepper.h"
#include "util.h"
#include "xio.h"
#include "help.h"
#define NUL (char)0
controller_t cs; cmSingleton_t cm; stPrepSingleton_t st_pre; rtSingleton_t rt;
xioSingleton_t xio;
stat_t status_code;
uint8_t SREG;
#define cli()
static stat_t move_status;
stat_t cm_relative_traverse(const uint8_t axis, const float distance) { (void)axis; (void)distance; return move_status; }
bool mp_has_runnable_buffer(void) { return false; }
bool mp_runtime_is_idle(void) { return true; }
float st_get_move_time(const float axis_length[]) { (void)axis_length; return 0; }
stat_t cm_is_alarmed(void) { return STAT_OK; }
cmMachineState cm_get_machine_state(void) { return MACHINE_READY; }
uint8_t cm_get_units_mode(const GCodeState_t *g) { (void)g; return MILLIMETERS; }
bool controller_defer_motion_response(const stat_t s, bool j) { (void)s; (void)j; return false; }
char *get_status_message(stat_t s) { (void)s; return "error"; }
stat_t sr_request_status_report(uint8_t t) { (void)t; return STAT_OK; }
stat_t sr_run_text_status_report(void) { return STAT_OK; }
stat_t help_general(nvObj_t *nv) { (void)nv; return STAT_OK; }
uint8_t xio_get_line_buffers_available(void) { return 10; }
stat_t gc_gcode_parser(char *block) { (void)block; return STAT_OK; }
stat_t rt_set_grp(nvObj_t *nv) { (void)nv; return STAT_OK; }
void rt_qt_invalidate(void) {}
stat_t sr_set(nvObj_t *nv) { (void)nv; return STAT_OK; }
stat_t srs_set(nvObj_t *nv) { (void)nv; return STAT_OK; }
stat_t rt_set_hb(nvObj_t *nv) { (void)nv; return STAT_OK; }
stat_t rt_set_qt(nvObj_t *nv) { (void)nv; return STAT_OK; }
stat_t rt_set_fi(nvObj_t *nv) { (void)nv; return STAT_OK; }
stat_t st_set_tr(nvObj_t *nv) { (void)nv; return STAT_OK; }
bool st_motor_is_rotary(const nvObj_t *nv) { (void)nv; return false; }
stat_t write_persistent_value(nvObj_t *nv) { (void)nv; abort(); }
void cm_position_snapshot_begin(void) {}
void cm_position_snapshot_end(void) {}
'''

TABLE = r'''
const cfgItem_t cfgArray[] = {
@ROWS@
};
index_t nv_index_max(void) { return sizeof(cfgArray) / sizeof(*cfgArray); }
bool nv_index_is_single(index_t i) { return i < nv_index_max() - 1; }
bool nv_index_lt_groups(index_t i) { return nv_index_is_single(i); }
bool cfg_get_is_action(fptrCmd get) { (void)get; return false; }
bool config_is_loaded(void) { return true; }
'''

MAIN = r'''
int main(int argc, char **argv) {                  /* jv tv status line */
    (void)argc;
    cm.a[0].jerk_max = 20; cm.a[0].jerk_homing = 100; cm.a[0].velocity_max = 16000;
    cm.a[0].axis_mode = AXIS_STANDARD; st_pre.buffer_state = PREP_BUFFER_OWNED_BY_EXEC;
    js.json_syntax = JSON_SYNTAX_STRICT; xio.rx_mode = RX_MODE_LINE;
    nvObj_t jv; memset(&jv, 0, sizeof(jv)); jv.value_int = atoi(argv[1]); json_set_jv(&jv);
    txt.text_verbosity = atoi(argv[2]); move_status = atoi(argv[3]);
    char line[200]; strcpy(line, argv[4]); cs.saved_buf[0] = 0;
    if (line[0] == '{') { cs.comm_mode = JSON_MODE; json_parser(line); }
    else { cs.comm_mode = TEXT_MODE; text_response(text_parser(line), cs.saved_buf); }
    return 0;
}
'''


class RelativeJogReply(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls._tmp = tempfile.TemporaryDirectory()
        tmp = Path(cls._tmp.name)
        app = (FIRMWARE / "config_app.c").read_text()
        rows = [re.search(r'\{\s*"[^"]*",\s*"%s",[^}]*\}' % t, app).group() for t in ("jogdx", "msg", "tid", "txt", "jog")]
        machine = (FIRMWARE / "cm_config.c").read_text()
        code = PRELUDE + TABLE.replace("@ROWS@", ",\n".join(rows))
        code += function(app, r"\w+ prep_float\(" + DEF) + "\n"
        code += function(machine, r"static stat_t _jog_allowed\(" + DEF) + "\n"
        code += machine[machine.index("#define RELATIVE_JOG_MINUTES"):machine.index("stat_t cm_run_jogdx(")]
        code += function(machine, r"stat_t cm_run_jogdx\(" + DEF) + "\n"
        code += function((FIRMWARE / "controller.c").read_text(), r"stat_t controller_dispatch_txt_container ?\(" + DEF)
        (tmp / "reply.c").write_text(code + MAIN)
        (tmp / "ports.h").write_text("typedef struct { int unused; } USART_t, PORT_t;\n")      # xio.h names them
        for name in SOURCES:
            (tmp / (name + ".c")).write_text((FIRMWARE / (name + ".c")).read_text())
        pgmspace = (ROOT / "tests/host/planner_startup/avr/pgmspace.h").read_text()
        (tmp / "avr").mkdir()                          # table words are host pointers here
        (tmp / "avr/pgmspace.h").write_text(pgmspace.replace("(*(const uint16_t *)(a))", "(*(a))"))
        cls.exe = tmp / "reply"
        built = subprocess.run(
            ["cc", "-std=gnu99", "-O1", "-g", "-funsigned-char", "-fsanitize=address,undefined", "-fstrict-flex-arrays=3",
             "-D_POSIX_C_SOURCE=200809L", "-D_DEFAULT_SOURCE", "-DE2END=0x7ff", "-Dmemcpy_P=memcpy", "-include",
             str(tmp / "ports.h"), "-ffunction-sections", "-fdata-sections", "-w",
             "-Wl,-dead_strip" if platform.system() == "Darwin" else "-Wl,--gc-sections",
             "-I" + str(tmp), "-I" + str(ROOT / "tests/host/planner_startup"),
             "-I" + str(FIRMWARE),
             *(str(tmp / (n + ".c")) for n in ("reply", *SOURCES)),
             "-lm", "-o", str(cls.exe)], capture_output=True, text=True)
        if built.returncode:
            raise RuntimeError(built.stderr[-4000:])

    @classmethod
    def tearDownClass(cls):
        cls._tmp.cleanup()

    def reply(self, line, jv=3, tv=1, status=0):
        p = subprocess.run([str(self.exe), str(jv), str(tv), str(status), line], capture_output=True, text=True)
        self.assertEqual(p.returncode, 0, p.stderr)
        return p.stdout

    def test_json_shows_what_jv_allows(self):
        for jv, clipped, whole in (
                (1, {}, {}), (2, {"msg": MESSAGE}, {}),
                *((v, {"jogdx": 0.544, "msg": MESSAGE}, {"jogdx": 0.1}) for v in (3, 4, 5))):
            with self.subTest(jv=jv):
                self.assertEqual(json.loads(self.reply('{"jogdx":50}', jv)), {"r": clipped, "f": [3, 0, 10]})
                self.assertEqual(json.loads(self.reply('{"jogdx":0.1}', jv)), {"r": whole, "f": [3, 0, 10]})
        self.assertEqual(self.reply('{"jogdx":50}', 0), "")

    def test_json_group_tid_and_text_container(self):
        self.assertEqual(json.loads(self.reply('{"jog":{"dx":-50}}'))["r"], {"jog": {"dx": -0.544, "msg": MESSAGE}})
        self.assertEqual(json.loads(self.reply('{"jogdx":50,"tid":7}')),
                         {"r": {"jogdx": 0.544, "msg": MESSAGE}, "tid": 7, "f": [3, 0, 10]})
        self.assertEqual(self.reply('{"txt":"$jogdx=50"}').count(MESSAGE), 1)

    def test_text_mode_prints_the_distance_and_one_message(self):
        self.assertEqual(self.reply("$jogdx=50").splitlines()[1:], [MESSAGE, "tinyg [mm] ok> "])
        self.assertAlmostEqual(float(self.reply("$jogdx=50").splitlines()[0]), 0.544, delta=0.001)
        self.assertEqual(self.reply("$jogdx=0.1"), "0.100000\ntinyg [mm] ok> \n")

    def test_no_message_when_the_move_fails(self):
        for line in ('{"jogdx":50}', "$jogdx=50"):
            self.assertNotIn(MESSAGE, self.reply(line, status=220))


if __name__ == "__main__":
    unittest.main()
