"""N115 (#322): a line holding a NUL byte is refused with one reply, or is blank if NULs and white space are all it holds.

The USART reader stored 0x00 like any other byte, so read back as a C string the line ended at the NUL: a leading NUL
made it blank (no reply in line mode, none in JSON character mode) and a later one ran the front of the line alone.
The reader now stores a NUL as RX_NUL_MARK (0xFF, never valid in UTF-8), so the line keeps its length and character-mode
footers still count every byte (E164); the controller's _nul_line() decides before dispatch.

Real _nul_line() from controller.c; the reader's substitution is checked in the source.
"""
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import unittest

from source_extract import function

ROOT = Path(__file__).resolve().parents[2]
FW = ROOT / "firmware/tinyg"

PRELUDE = r'''
#include <assert.h>
#include <stdbool.h>
#include <string.h>
#define NUL 0
#define SPC ' '
#define TAB '\t'
#define RX_NUL_MARK ((char)0xFF)
'''

EXERCISE = r'''
static bool check(const char *in, bool refused, const char *after) {
    char line[64];
    strcpy(line, in);
    return (_nul_line(line) == refused) && (strcmp(line, after) == 0);
}

int main(void) {
    assert(check("G1 X1", false, "G1 X1"));                         /* no NUL: untouched */
    assert(check("\xffG91", true, "\xffG91"));                     /* leading NUL */
    assert(check("G90\xffG91", true, "G90\xffG91"));               /* inside: the front must not run alone */
    assert(check("\xffG\xff" "9\xff" "1\xff", true, "\xffG\xff" "9\xff" "1\xff"));   /* a UTF-16 line */
    assert(check("\xff", false, " "));                             /* NUL between CR and LF: blank, same length */
    assert(check("\xff \t\xff", false, "  \t "));
    assert(check("", false, ""));
    return 0;
}
'''


class NulLine(unittest.TestCase):
    def test_controller_refuses_content_and_blanks_nul_only_lines(self):
        cc = shutil.which("cc")
        if not cc:
            self.skipTest("host C compiler not installed")
        code = PRELUDE + function((FW / "controller.c").read_text(), r"static bool _nul_line\(char \*line\)") + EXERCISE
        with tempfile.TemporaryDirectory(prefix="tinyg-n115-") as tmp:
            c, exe = Path(tmp) / "n115.c", Path(tmp) / "n115"
            c.write_text(code)
            subprocess.run([cc, "-std=gnu99", "-O1", "-g", "-fsanitize=address,undefined", "-funsigned-char",
                            str(c), "-o", str(exe)], check=True)
            result = subprocess.run([str(exe)], capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_reader_keeps_a_nul_as_the_mark(self):
        helper = function((FW / "xio/xio_usart.c").read_text(), r"static int _gets_helper\(xioDev_t \*d, xioUsart_t \*dx\)(?=\s*\{)")
        self.assertRegex(helper, r"if \(c == NUL\) \{[^}]*c = \(char\)0xFF;")
        self.assertIn("#define RX_NUL_MARK\t\t\t((char)0xFF)", (FW / "xio.h").read_text())
        for dispatcher in ("_dispatch_command", "_dispatch_control"):
            body = function((FW / "controller.c").read_text(), r"static stat_t " + dispatcher + r"\(\)")
            self.assertRegex(body, r"_nul_line\(cs\.bufp\)\) \{\s*_reject_line\(STAT_INVALID_OR_MALFORMED_COMMAND\)")


if __name__ == "__main__":
    unittest.main()
