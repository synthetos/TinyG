"""N118: every homing failure ends at rest: one queue flush before the error is reported and modes restored.

A feedhold, a stray switch edge or a failed latch stops a homing move with the hold active. The failure exits
(_homing_abort, and the direct _homing_error_exit when a switch is still closed after the clear) used to flush only
the planner (mp_flush_planner in _homing_error_exit's finalize): the model kept the search target and the coordinate
restore queued behind the hold never ran, so the board stayed at stat 5 with qr 31 until a reset (GitHub #326).

cm_queue_flush() takes the positions from the runtime, ends the hold and drops the queue. It must run exactly once per
failure, before the error is printed and before _homing_finalize_exit queues the coordinate/mode restore (a flush after
that would drop the restore). The successful zero must not flush.
"""
from pathlib import Path
import subprocess, tempfile, unittest
from source_extract import function

ROOT = Path(__file__).resolve().parents[2]
PRE = r'''
#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#define HOMING_ZERO_BACKOFF_TOLERANCE 0.01f
#define NV_MESSAGE_LEN 64
#define PSTR(s) s
#define sprintf_P sprintf
typedef int stat_t;
enum {STAT_OK, STAT_EAGAIN, SW_INACTIVE, SW_ACTIVE, RUNTIME, MODEL, SR_REQUEST_TIMED, TEXT_RESPONSE, JSON_RESPONSE,
      MOTION_MODE_CANCEL, CYCLE_OFF, CYCLE_HOMING};
#define STAT_HOMING_CYCLE_FAILED 240
#define STAT_HOMING_ERROR_MUST_CLEAR_SWITCHES_BEFORE_HOMING 247
struct {int cycle_state; bool homed[6]; struct {float target[6]; float feed_rate;} gm; struct {float jerk_homing;} a[6];} cm;
struct {struct {int state;} s[8];} sw;
struct {stat_t (*func)(int8_t); int8_t homing_switch, limit_switch; float search_travel, search_velocity, latch_backoff,
        latch_velocity, zero_backoff, zero_target, saved_jerk, saved_feed_rate; bool set_coordinates;
        int saved_coord_system, saved_units_mode, saved_distance_mode, saved_feed_rate_mode;} hm;
static char order[32]; static int n_order;
static void ev(char c) { assert(n_order < 31); order[n_order++] = c; order[n_order] = 0; }
static int raw[8]; static float pos;
static stat_t printed;
static int read_switch(int n) { return raw[n]; }
static stat_t _homing_axis_move(int8_t a, float d, float v) { (void)v; cm.gm.target[a] = pos + d; ev('Q'); return STAT_EAGAIN; }
static stat_t _set_homing_func(stat_t (*f)(int8_t)) { hm.func = f; return STAT_EAGAIN; }
static stat_t _homing_axis_start(int8_t a) { (void)a; return STAT_OK; }
static void cm_set_position(int8_t a, float v) { (void)a; (void)v; ev('Z'); }
static float cm_get_absolute_position(int m, int8_t a) { (void)m; (void)a; return pos; }
static void cm_queue_flush(void) { ev('F'); }
static void mp_flush_planner(void) { ev('M'); }
static void cm_set_axis_jerk(int8_t a, float j) { (void)a; (void)j; }
static void sr_request_status_report(int n) { (void)n; }
static void nv_reset_nv_list(const char *s) { (void)s; }
static void nv_add_message_P(const char *s) { (void)s; }
static void nv_add_message(char *s) { (void)s; }
static void nv_print_list(stat_t s, int a, int b) { (void)a; (void)b; printed = s; ev('P'); }
static char cm_get_axis_char(int8_t a) { return "XYZABC"[a]; }
static void cm_set_coord_system(int c) { (void)c; ev('C'); }
static void cm_set_units_mode(int m) { (void)m; }
static void cm_set_distance_mode(int m) { (void)m; }
static void cm_set_feed_rate_mode(int m) { (void)m; }
static void cm_set_motion_mode(int a, int m) { (void)a; (void)m; }
static void cm_cycle_end(void) { ev('E'); }
'''
NAMES = ['_homing_abort', '_homing_error_exit', '_homing_finalize_exit', '_homing_axis_search',
         '_homing_axis_latch', '_homing_axis_zero_backoff', '_homing_axis_set_zero']
MAIN = r'''
static void reset(void) {
    memset(&hm, 0, sizeof(hm)); memset(raw, 0, sizeof(raw)); memset(&sw, 0, sizeof(sw));
    hm.homing_switch = 0; hm.limit_switch = 1; hm.search_travel = -80; hm.latch_backoff = 5; hm.zero_backoff = 2;
    hm.saved_jerk = 20; hm.set_coordinates = true; raw[0] = raw[1] = SW_INACTIVE;
    sw.s[0].state = sw.s[1].state = SW_INACTIVE; cm.cycle_state = CYCLE_HOMING;
    n_order = 0; order[0] = 0; printed = 0; pos = 10;
}
/* One flush, before the report and before the coordinate restore. */
static void failed_at_rest(const char *what, stat_t want) {
    if (strcmp(order, "FPMCE")) { fprintf(stderr, "%s: event order %s, want FPMCE\n", what, order); }
    assert(!strcmp(order, "FPMCE"));
    assert(printed == want);
    assert(cm.cycle_state == CYCLE_OFF);
}
int main(void) {
    /* a feedhold or a stray switch stopped the search: the homing switch is not active at the latch step */
    reset(); hm.func = _homing_axis_latch;
    assert(hm.func(2) == STAT_EAGAIN && hm.func == _homing_abort);
    n_order = 0; order[0] = 0;
    assert(hm.func(2) == STAT_HOMING_CYCLE_FAILED);
    failed_at_rest("search stopped without the homing switch", STAT_HOMING_CYCLE_FAILED);

    /* the latch backoff ended with the switch still closed */
    reset(); raw[0] = SW_ACTIVE;
    assert(_homing_axis_zero_backoff(2) == STAT_HOMING_CYCLE_FAILED);
    failed_at_rest("switch did not release on the latch", STAT_HOMING_CYCLE_FAILED);

    /* the zero backoff stopped short (N72): still exactly one flush */
    reset(); assert(_homing_axis_zero_backoff(2) == STAT_EAGAIN); pos = 10.5f;
    n_order = 0; order[0] = 0;
    assert(hm.func(2) == STAT_HOMING_CYCLE_FAILED);
    failed_at_rest("zero backoff cut short", STAT_HOMING_CYCLE_FAILED);

    /* an interrupted clear left the switch closed: the search refuses through the error exit directly */
    reset(); raw[0] = SW_ACTIVE;
    assert(_homing_axis_search(2) == STAT_HOMING_ERROR_MUST_CLEAR_SWITCHES_BEFORE_HOMING);
    failed_at_rest("switch still closed after the clear", STAT_HOMING_ERROR_MUST_CLEAR_SWITCHES_BEFORE_HOMING);

    /* the successful zero does not flush or report */
    reset(); assert(_homing_axis_zero_backoff(2) == STAT_EAGAIN); pos = 12;
    n_order = 0; order[0] = 0;
    assert(hm.func(2) == STAT_EAGAIN && !strcmp(order, "Z") && hm.func == _homing_axis_start);
    return 0;
}
'''


def build(src_text):
    code = PRE + ''.join('static stat_t ' + n + ('(int8_t, stat_t);\n' if n == '_homing_error_exit' else '(int8_t);\n')
                         for n in NAMES)
    for name in NAMES:
        code += function(src_text, r'static stat_t ' + name + r'\([^;{]*\)(?=[^;{]*\{)') + '\n'
    return code + MAIN


class HomingAbortFlush(unittest.TestCase):
    def test_failures_end_at_rest(self):
        src = (ROOT / 'firmware/tinyg/cycle_homing.c').read_text(errors='replace')
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / 'n118.c'; p.write_text(build(src)); exe = p.with_suffix('')
            subprocess.run(['cc', '-std=c99', '-fsanitize=address,undefined', str(p), '-o', str(exe), '-lm'], check=True)
            r = subprocess.run([str(exe)], capture_output=True, text=True)
            self.assertEqual(r.returncode, 0, r.stderr)


if __name__ == '__main__':
    unittest.main()
