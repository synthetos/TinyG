"""N117: in line mode, control lines answered while G-code waits must not leak line slots.

While a feedhold keeps the planner full, the controller reads only control lines and G-code waits at
the base of the used list. A control line that arrives in more than one piece is completed in step 2
of _readline_linemode(). If step 3 then starts a new filling buffer above it before it is returned,
the control line is freed from the middle of the used list and becomes a fragment, reclaimed only at
the base, which the waiting G-code holds. Each such question costs a slot until none is left; a G-code
line (such as a host's bootloader check, ESC 'S') then takes the last slot and no further input is read.

Drives the real reader with a scripted byte source: G-code waiting, 30 questions sent in two pieces,
one more G-code line, then more questions. Every question must be answered with the free-slot count
unchanged.
"""
from pathlib import Path
import os, re, subprocess, tempfile, unittest
from source_extract import function

ROOT = Path(__file__).resolve().parents[2]


def _program(source):
    code = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#define RX_HEADERS 12
#define RX_BUFFER_POOL_SIZE 1000
#define RX_BUFFER_MIN_SIZE 255
#define NUL 0
#define PSTR(s) s
#define strchr_P strchr
#define strcpy_P strcpy
#define pgm_read_byte(p) (*(p))
#define min(a,b) (((a) < (b)) ? (a) : (b))
#define _FDEV_ERR (-1)
typedef uint8_t stat_t;
enum {XIO_OK=0, XIO_ERR, XIO_EAGAIN, XIO_BUFFER_FULL, XIO_LINE_DAMAGED};
enum {XIO_DEV_USB=0, XIO_DEV_PGM=5};
enum {BUFFER_FREE,BUFFER_FRAGMENT,BUFFER_FILLING,BUFFER_FULL,BUFFER_PROCESSING};
enum {DEV_IS_NONE=0,DEV_IS_CTRL=1,DEV_IS_DATA=2,DEV_IS_BOTH=3,DEV_IS_OVERFLOW=8};
typedef uint8_t devflags_t;
typedef struct hdr {uint8_t bufnum;struct hdr *pv,*nx;int state;uint8_t flags;uint16_t size;char *bufp;} buf_hdr_t;
typedef struct {buf_hdr_t *used_base,*used_top;uint16_t requested_size;uint8_t fragments,free_headers,out_of_ram;char *pool_base,*pool_top;buf_hdr_t buf[RX_HEADERS];} buf_mgr_t;
static buf_mgr_t bm;
static struct {char rx_pool[RX_BUFFER_POOL_SIZE];} bufpool;
static struct {uint8_t primary_src;} xio;

/* Scripted serial input: one chunk per read; a chunk ending in LF completes the line. */
static const char *chunks[256];
static unsigned nchunks, next_chunk, fill_len;
static stat_t _readline_source(char *bufp, uint16_t size)
{
    if (next_chunk == nchunks) { return (XIO_EAGAIN); }
    const char *c = chunks[next_chunk++];
    size_t n = strlen(c);
    assert(fill_len + n < size);
    memcpy(bufp + fill_len, c, n);
    fill_len += n;
    bufp[fill_len] = NUL;
    if ((n > 0) && (c[n-1] == '\n')) {
        bufp[fill_len-1] = NUL;
        fill_len = 0;
        return (XIO_OK);
    }
    return (XIO_EAGAIN);
}
'''
    for name in ['_json_space', '_json_wraps_gcode', '_classify_line']:
        if re.search(r'\b' + name + r'\(', source):
            code += function(source, r'(?:static )?(?:bool|devflags_t) ' + name + r'\([^;{}]*\)(?=\s*\{)') + '\n'
    for name, ret in [('_init_readline_linemode', 'void'), ('_get_free_buffer', r'char \*'),
                      ('_get_filling_buffer', r'char \*'), ('_post_buffer', 'void'),
                      ('_post_overflow', 'void'), ('_next_buffer_to_process', r'char \*'),
                      ('_free_processed_buffer', 'void'), ('_readline_linemode', r'char \*')]:
        code += function(source, r'static ' + ret + r'\s*' + name + r'\([^;{}]*\)(?=\s*\{)') + '\n'
    code += r'''
static void send(const char *c) { assert(nchunks < 256); chunks[nchunks++] = c; }

/* The controller while the planner is full: control reads only, one call per main-loop pass. */
static char *read_ctrl(void)
{
    for (int pass = 0; pass < 8; pass++) {
        devflags_t flags = DEV_IS_CTRL;
        uint16_t size = 0;
        char *line = _readline_linemode(&flags, &size);
        if (line != NULL) { assert(line != (char *)_FDEV_ERR); return (line); }
    }
    return (NULL);
}

static int answer_slots = -1;                   /* free slots while a question is answered */

static void ask(int i)
{
    send("{\"sr\":"); send("null}\n");          /* a question split across two USB packets */
    char *line = read_ctrl();
    if (line == NULL) {
        fprintf(stderr, "question %d unanswered: free_headers=%u fragments=%u\n", i, bm.free_headers, bm.fragments);
    }
    assert(line != NULL && !strcmp(line, "{\"sr\":null}"));
    if (bm.fragments != 0) {
        fprintf(stderr, "question %d: %u fragments (free_headers %u)\n", i, bm.fragments, bm.free_headers);
    }
    assert(bm.fragments == 0);
    if (answer_slots < 0) { answer_slots = bm.free_headers; }
    assert(bm.free_headers == answer_slots);
}

int main(void)
{
    xio.primary_src = XIO_DEV_USB;
    _init_readline_linemode();

    send("G1 X10 F10\n");                       /* waits: the planner is full */
    assert(read_ctrl() == NULL);
    assert(bm.free_headers == RX_HEADERS - 2);  /* the waiting G-code line and the empty filling buffer */

    for (int i = 0; i < 30; i++) { ask(i); }

    send("\x1bS\n");                            /* a G-code line: also waits */
    assert(read_ctrl() == NULL);
    answer_slots--;                             /* it holds one more slot */
    for (int i = 30; i < 60; i++) { ask(i); }

    /* the waiting G-code lines are still queued, in order */
    devflags_t flags = DEV_IS_BOTH;
    uint16_t size = 0;
    char *line = _readline_linemode(&flags, &size);
    assert(line && !strcmp(line, "G1 X10 F10") && (flags & DEV_IS_DATA));
    line = _readline_linemode(&flags, &size);
    assert(line && !strcmp(line, "S") && (flags & DEV_IS_DATA));
    return (0);
}
'''
    return code


def run_check(source_path=None):
    source = Path(source_path or os.environ.get('N117_XIO_SOURCE', ROOT / 'firmware/tinyg/xio.c')).read_text()
    with tempfile.TemporaryDirectory() as d:
        p = Path(d)
        (p / 'check.c').write_text(_program(source))
        subprocess.run(['cc', '-std=c99', '-g', '-fsanitize=address,undefined', str(p / 'check.c'),
                        '-o', str(p / 'check')], check=True)
        return subprocess.run([str(p / 'check')], capture_output=True, text=True)


class Check(unittest.TestCase):
    def test_split_control_lines_keep_their_slots(self):
        r = run_check()
        self.assertEqual(r.returncode, 0, r.stderr)


if __name__ == '__main__':
    unittest.main()
