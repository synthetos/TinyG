"""N119: a move queued while the machine stands still must start from rest.

A move queued into an empty queue takes its entry speed from the runtime (plan_line.c _exit_of_previous():
mr.exit_velocity). That is right only while the freed block's last segment is still moving. Two things leave a
speed there at rest:
- a feedhold: when its deceleration ends, mp_exec_aline() (plan_exec.c) runs its new-block setup once more on the
  held block while the hold is still PENDING and reloads the block's planned exit speed. A resume replans the held
  block from zero; a flush empties the queue, and the next move entered at the stopped block's planned exit speed;
- a block planned as a single segment (plan_zoid.c, case B") can keep an exit speed above zero as the last block:
  the remainder of a block held at its very end did, after a resume (0.005 to 0.15 mm/min).

The replay (real canonical machine, planner, exec and feedhold code) runs a jog as a host sends it, requests a hold
at an exec step, flushes when the hold is reached, and later sends a new move. Every block that starts after the
flush with nothing before it must enter at zero. The same is checked after a resume. A second test pins the rule
itself: the runtime's exit speed is used while a line segment is in flight, zero otherwise.
"""
from pathlib import Path
import subprocess
import tempfile
import unittest

import replay_hold
import trajectory_replay
from source_extract import function

ROOT = Path(__file__).resolve().parents[2]


def _patch(driver):
    driver = replay_hold._hold_patch(driver)
    old = '        if (host_flushed) break;\n'
    assert driver.count(old) == 1, 'flush break not found'
    driver = driver.replace(old, '')
    # After a flush the host sends nothing until the "(next)" line: a new move, later, from rest.
    old = '        room();\n        char *c = line;\n'
    assert driver.count(old) == 1, 'line loop not found'
    driver = driver.replace(old, (
        '        if (strncmp(line, "(next)", 6) && host_flushed) { alarm(0); continue; }\n'
        '        if (!strncmp(line, "(next)", 6)) {\n'
        '            finish(); host_flushed = 0;\n'
        '            printf("NEXT %.9g %d %d\\n", (double)mr.exit_velocity, (int)cm.hold_state, (int)mb.buffers_available);\n'
        '            alarm(0); continue;\n'
        '        }\n') + old)
    return driver


def _stream_patch(driver):
    """A streamed job: when the next line is planned, the block just freed still has its last segment stepping.

    replay_hold drops the in-flight flag as soon as a block's exec loop ends, which is a host that waits for the
    machine to stop before every line. Here the flag stays up until the motion really ends: a hold, or "(next)".
    """
    driver = _patch(driver)
    old = '        host_inflight_flag=0;\n'
    assert driver.count(old) == 1, 'end of exec loop not found'
    driver = driver.replace(old, '        host_inflight_flag=(cm.hold_state==FEEDHOLD_OFF);\n')
    old = '            finish(); host_flushed = 0;\n'
    assert driver.count(old) == 1, 'next marker not found'
    return driver.replace(old, old + '            host_inflight_flag = 0;\n')


def _program(settings, first, later):
    return ('\n'.join(list(settings) + ['G21 G91'] + list(first) + ['(next)'] + list(later)) + '\n').encode()


class EntryAfterHold(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory(prefix='tinyg-n119-')
        cls.exe = trajectory_replay.build(ROOT, Path(cls.tmp.name), extra_patch=_patch)

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def replay(self, program, batch, schedule=''):
        """Rows of one run: ('hold', action), ('next', runtime exit speed) and ('block', entry, cruise, exit)."""
        args = [str(self.exe), str(batch)] + ([schedule] if schedule else [])
        result = subprocess.run(args, input=program, capture_output=True, timeout=60)
        self.assertEqual(result.returncode, 0, (schedule, result.stderr.decode()[-600:]))
        rows, last, segments = [], None, 0
        for line in result.stdout.decode().splitlines():
            f = line.split()
            if not f:
                continue
            if f[0] == 'SEG':
                segments += 1
            elif f[0] == 'BLK':
                block = tuple(float(x) for x in f[1:5])
                if block != last:                       # one BLK line per segment: keep the first of each block
                    rows.append(('block',) + block[:3])
                last = block
            elif f[0] == 'HELD':
                rows.append(('hold', f[3]))
                last = None
            elif f[0] == 'NEXT':
                rows.append(('next', float(f[1])))
                last = None
            elif f[0] in ('STUCK', 'EXEC'):
                self.fail(f'{schedule}: {line}')
        return rows, segments

    def check(self, name, program, batch, stride):
        rows, segments = self.replay(program, batch)
        after = rows[[r[0] for r in rows].index('next') + 1:]
        self.assertEqual(after[0][1], 0, f'{name}: a plain run does not start the later move from rest: {after}')
        held = flushed = 0
        for at in range(1, segments, stride):
            for action in 'fr':
                schedule = f'{at}{action}'
                rows, _ = self.replay(program, batch, schedule)
                if not any(r[0] == 'hold' for r in rows):
                    continue                            # requested after the motion ended
                held += 1
                flushed += action == 'f'
                for i, row in enumerate(rows):
                    start = (row == ('hold', 'f')) or row[0] == 'next'
                    if start and i + 1 < len(rows) and rows[i + 1][0] == 'block':
                        entry, cruise, exit_ = rows[i + 1][1:]
                        self.assertEqual(entry, 0, f'{name}, hold {schedule}: the first block after the stop enters at '
                                                   f'{entry:g} mm/min (cruise {cruise:g}, exit {exit_:g})')
        self.assertGreater(flushed, 20, f'{name}: only {flushed} flushed holds')
        return held

    def test_jog_pieces_then_a_new_jog(self):
        slow = ['{"xvm":300}', '{"xjm":20}']
        program = _program(slow, ['G1 X0.75 F300'] * 10, ['G1 X0.75 F300'] * 2)
        for batch in (2, 3):                            # how many pieces the host keeps queued
            self.check(f'jog, {batch} queued', program, batch, 4)

    def test_reverse_and_single_moves_after_a_stop(self):
        slow = ['{"xvm":300}', '{"xjm":20}']
        self.check('reverse', _program(slow, ['G1 X0.75 F300'] * 10, ['G1 X-0.75 F300'] * 2), 3, 7)
        self.check('single short move', _program(slow, ['G1 X0.75 F300'] * 10, ['G1 X0.05 F300']), 3, 7)

    def test_rapid_on_another_axis_after_a_stop_from_a_rapid(self):
        for jerk, later in ((20, 'G0 Z2'), (500, 'G1 X1.25 F300')):
            fast = ['{"xvm":3000}', '{"xjm":%d}' % jerk, '{"zjm":%d}' % jerk]
            self.check(f'{later} after a rapid, jerk {jerk}', _program(fast, ['G0 X60'] * 4, [later]), 3, 13)


class StarvedStream(unittest.TestCase):
    """The other side of the rule: a queue that runs empty while the machine moves must not plan from zero."""

    def test_next_line_takes_over_the_running_speed(self):
        program = _program([], ['G1 X0.3 F900', 'G1 Y0.2', 'G1 X0.1 Y0.1', 'G1 X0.4'] * 6, ['G1 X5 F600'])
        with tempfile.TemporaryDirectory(prefix='tinyg-n119-stream-') as tmp:
            exe = trajectory_replay.build(ROOT, Path(tmp), extra_patch=_stream_patch)
            for batch in (2, 3):                        # the planner holds one or two blocks: starved
                result = subprocess.run([str(exe), str(batch)], input=program, capture_output=True, timeout=60)
                self.assertEqual(result.returncode, 0, result.stderr.decode()[-600:])
                blocks, last, after_next = [], None, None
                for line in result.stdout.decode().splitlines():
                    f = line.split()
                    if f and f[0] == 'BLK':
                        block = tuple(float(x) for x in f[1:4])
                        if block != last:
                            blocks.append(block)
                        last = block
                    elif f and f[0] == 'NEXT':
                        after_next, last = len(blocks), None
                self.assertGreater(after_next, 20, f'batch {batch}: only {after_next} blocks ran before the pause')
                carried = 0
                for before, block in zip(blocks[:after_next - 1], blocks[1:after_next]):
                    if before[2] > 0:
                        self.assertGreater(block[0], 0, f'batch {batch}: a block enters at zero behind one that '
                                                        f'leaves at {before[2]:g} mm/min while it is still moving')
                        carried += 1
                self.assertGreater(carried, 10, f'batch {batch}: only {carried} blocks followed a moving one')
                self.assertEqual(blocks[after_next][0], 0, f'batch {batch}: the move after the pause enters at '
                                                           f'{blocks[after_next][0]:g}')


class ExitOfPrevious(unittest.TestCase):
    def test_runtime_exit_only_while_a_line_segment_is_in_flight(self):
        source = (ROOT / 'firmware/tinyg/plan_line.c').read_text(errors='replace')
        code = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
enum {MP_BUFFER_EMPTY, MP_BUFFER_QUEUED};
typedef struct mpBuf {struct mpBuf *pv; uint8_t buffer_state; float exit_velocity;} mpBuf_t;
struct {float exit_velocity;} mr;
static bool in_flight;
bool st_aline_in_flight(void){return in_flight;}
'''
        code += function(source, r'static float _exit_of_previous\(const mpBuf_t \*bp\)(?=\s*\{)')
        code += r'''
int main(void){
 mpBuf_t before = {0}, block = {&before, MP_BUFFER_QUEUED, 0};
 mr.exit_velocity = 300;
 // The block before it is still queued: its planned exit, whatever the runtime holds.
 before.buffer_state = MP_BUFFER_QUEUED; before.exit_velocity = 120;
 in_flight = false; assert(_exit_of_previous(&block) == 120);
 in_flight = true;  assert(_exit_of_previous(&block) == 120);
 // Freed, its last segment still prepared or stepping: the block takes over at the runtime's exit (E180).
 before.buffer_state = MP_BUFFER_EMPTY; before.exit_velocity = 0;
 in_flight = true;  assert(_exit_of_previous(&block) == 300);
 // Freed and nothing in flight: the machine stands still.
 in_flight = false; assert(_exit_of_previous(&block) == 0);
 return 0;
}
'''
        with tempfile.TemporaryDirectory() as d:
            p = Path(d)
            (p / 'check.c').write_text(code)
            subprocess.run(['cc', '-std=c99', '-fsanitize=address,undefined', str(p / 'check.c'), '-o', str(p / 'check')],
                           check=True)
            subprocess.run([str(p / 'check')], check=True)


if __name__ == '__main__':
    unittest.main()
