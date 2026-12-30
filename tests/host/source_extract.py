"""Extract complete C function definitions for host fixtures."""
import re


def function(source, signature):
    match = re.search(signature + r'[^\{]*\{', source)
    assert match, signature
    depth = 1
    tokens = re.compile(r'"(?:\\.|[^"\\])*"|\'(?:\\.|[^\'\\])*\'|//[^\n]*|/\*.*?\*/|[{}]', re.S)
    for token in tokens.finditer(source, match.end()):
        depth += (token.group() == '{') - (token.group() == '}')
        if depth == 0:
            return source[match.start():token.end()]
    raise AssertionError(signature)



def region(source, start, last_signature):
    """The source from the first match of `start` through the end of the function `last_signature`,
    for static state that lives between functions."""
    begin = re.search(start, source)
    assert begin, start
    last = function(source[begin.start():], last_signature)
    end = source.index(last, begin.start()) + len(last)
    return source[begin.start():end]


# runtime.h stand-ins for tests that assemble firmware functions which clear the quiescence token or
# reset the runtime state; the rt family itself is exercised in test_runtime_rt.py.
RUNTIME_STUBS = r'''
#ifndef RUNTIME_STUBS
#define RUNTIME_STUBS
static struct { bool allowed, fl_taken; } rt __attribute__((unused));
static inline __attribute__((unused)) void rt_qt_invalidate(void) {}
static inline __attribute__((unused)) void rt_init(void) {}
static inline __attribute__((unused)) void rt_job_end(void) {}
#endif
'''

# Orthogonal override hooks default to the pre-feature state in legacy extracted-function fixtures.
# test_override_* links the actual module and does not use these stubs.
OVERRIDE_STUBS = r'''
#ifndef OVERRIDE_FIXTURE_STUBS
#define OVERRIDE_FIXTURE_STUBS
#include <stdint.h>
#include <stdbool.h>
static inline __attribute__((unused)) void ov_init(void) {}
static inline __attribute__((unused)) void ov_cancel(void) {}
static inline __attribute__((unused)) void ov_reset_job(void) {}
static inline __attribute__((unused)) void rt_override_reset_job(void) {}
static inline __attribute__((unused)) bool _usb_override_byte(uint8_t c,uint8_t status) {(void)c;(void)status;return false;}
#endif
'''
RUNTIME_STUBS += OVERRIDE_STUBS


def canonical_machine_source(firmware, **read_options):
    """Read the canonical-machine implementation files for fixtures extracting functions across the split."""
    return "\n".join((firmware / name).read_text(**read_options)
                     for name in ("canonical_machine.c", "cm_config.c", "coolant.c", "cm_modal.c", "cm_coords.c", "cycle_feedhold.c")
                     if name == "canonical_machine.c" or (firmware / name).exists())


def _joined(firmware, names, read_options):
    return "\n".join((firmware / name).read_text(**read_options) for name in names if (firmware / name).exists())


def config_source(firmware, **read_options):
    """config.c and the files split from it (settings loading, the nv list) for fixtures extracting across them."""
    return _joined(firmware, ("config.c", "config_nvm.c", "nv_list.c"), read_options)


def stepper_source(firmware, **read_options):
    """stepper.c and stepper_config.c (motor configuration) for fixtures extracting across the split."""
    return _joined(firmware, ("stepper.c", "stepper_config.c"), read_options)


def gcode_decoders(source):
    """Include the word decoders when testing firmware after the G/M split."""
    return [name for name in ('_decode_g_word', '_decode_m_word', '_decode_parameter')
            if 'static stat_t ' + name + '(' in source]
