# Firmware host tests

Desktop tests of the firmware's C code. They need no board and run in CI on every push.

Most tests pull the real functions out of `firmware/tinyg/*.c` (`source_extract.function()` and `region()`), wrap
them in a small C program with stubs, and compile it with the desktop `cc` under AddressSanitizer and
UndefinedBehaviorSanitizer. That checks the firmware's own logic (parsers, planner math, settings migration,
queue reports) for wrong results and memory or arithmetic errors. A few tests compile firmware files with `avr-gcc`
to check what the AVR build produces, so they need the [pinned toolchain](../../tools/avr-toolchain/README.md).

## Run

From this directory:

```
python3 -I -m unittest discover -s . -t .            # all of them (a few minutes)
python3 -I -m unittest discover -s . -t . -p 'test_n115_nul_line.py'    # one file
python3 -I -m unittest discover -s . -t . -p 'test_e1*.py'
```

Needs Python 3.11 or newer, a C compiler with sanitizer support (gcc or clang) and, for the `avr-gcc` tests,
avr-gcc 7.3.0 on `PATH` (`tools/avr-toolchain/install-apt.sh` on Ubuntu 24.04). A few tests read older firmware
revisions with `git show` (for example `edge-0.97-final` and `998c02eb`), so run them in a full clone with tags;
a shallow clone or a source archive fails those tests.

## How these relate to the board tests

A host test proves the C logic. The [hardware-in-the-loop tests](../hil/README.md) prove what a real board does on the
wire. They complement each other; keep both when they check different things. For example, a host test can show that
a classifier treats a NUL line as empty, while the HIL test shows the reply and the RX credit the host actually gets.

## Writing one

- Name it after the finding or issue it covers (`test_n115_nul_line.py`), with a docstring citing the firmware
  `file:function` and the spec or issue.
- Extract by function signature, never by line number or by matching a comment: comments change in fixes, and a
  test that extracts by comment breaks or, worse, keeps testing the old code.
- Run the whole suite on a fix branch before the merge gate: a host test can pin the old behaviour a fix changes.
