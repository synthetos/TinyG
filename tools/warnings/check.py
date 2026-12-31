"""Compare the normal AVR firmware's diagnostics with the reviewed baseline."""
import argparse
from collections import Counter
from pathlib import Path
import re
import subprocess
import sys

HERE = Path(__file__).resolve().parent
SOURCE = HERE.parents[1] / "firmware/tinyg"


def run(*args):
    result = subprocess.run(args, cwd=SOURCE, capture_output=True, text=True)
    if result.returncode:
        sys.stderr.write(result.stdout + result.stderr)
        raise SystemExit(2)
    return result


def diagnostics():
    # Ask make for exactly the translation units used by the release build.
    sources = run("make", "-s", "--eval=sources:;@echo $(SRCS)", "sources")
    if sources.stderr or not sources.stdout.strip():
        raise SystemExit("Cannot read Makefile SRCS: " + sources.stderr)
    gcc = run("make", "-s", "lint",
              "LINT_FLAGS=-Wextra -fno-diagnostics-show-caret -fdiagnostics-color=never")
    for line in gcc.stderr.splitlines():
        if ": warning: " in line:
            yield "avr-gcc", line
        elif ": note: " not in line and not line.endswith(":") and not line.startswith(" "):
            raise SystemExit("Unexpected avr-gcc output: " + line)

    cpp = run("cppcheck", "-q", "--enable=warning,style,performance,portability",
              "--std=c99", "--platform=avr8", "-D__AVR__", "-D__AVR_ATxmega192A3__",
              "-U__ARM", "-DF_CPU=32000000UL", "-I.",
              "--template={file}:{line}: {severity}: {message} [{id}]",
              *sources.stdout.split())
    for line in cpp.stderr.splitlines():
        yield "cppcheck", line


def fingerprint(tool, line):
    match = re.fullmatch(r"(.+?):(\d+)(?::\d+)?: (.+)", line)
    if not match:
        raise SystemExit("Unexpected diagnostic: " + line)
    path, number, message = match.groups()
    context = (SOURCE / path).read_text(errors="replace").splitlines()[int(number) - 1]
    return f"{tool} {path}: {message} | {context.strip()}"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--emit", action="store_true", help="print current baseline to stdout")
    args = parser.parse_args()
    seen = [(fingerprint(tool, line), line) for tool, line in diagnostics()]
    if args.emit:
        for key, _ in sorted(seen):
            print(key)
        return 0

    remaining = Counter((HERE / "baseline.txt").read_text().splitlines())
    added = 0
    for key, line in seen:
        if remaining[key]:
            remaining[key] -= 1
        else:
            print(line, file=sys.stderr)
            added += 1
    print(f"{len(seen)} diagnostics, {added} new, {remaining.total()} removed")
    return int(bool(added))


if __name__ == "__main__":
    sys.exit(main())
