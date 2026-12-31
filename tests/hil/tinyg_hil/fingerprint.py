"""Compare the step-train fingerprints of two runs (tests/diagnostics/test_step_train_fingerprint.py).

    python -m tinyg_hil.fingerprint RUN_DIR_A RUN_DIR_B

Per step channel: pulse counts, and the largest and mean difference in pulse time (relative to each run's
first pulse). Exit 1 if a count differs.
"""
import json
import pathlib
import sys


def compare(a, b):
    rows, same = [], True
    for name in sorted(set(a) | set(b)):
        ra, rb = a.get(name, []), b.get(name, [])
        row = {"channel": name, "pulses": (len(ra), len(rb))}
        if len(ra) != len(rb):
            same = False
        elif ra:
            diffs = [abs(x - y) for x, y in zip(ra, rb)]
            row["max_us"] = max(diffs) * 1e6
            row["mean_us"] = sum(diffs) / len(diffs) * 1e6
            row["last_pulse_s"] = (ra[-1], rb[-1])
        rows.append(row)
    return same, rows


def main(argv):
    a, b = (json.loads((pathlib.Path(d) / "fingerprint-rises.json").read_text()) for d in argv[:2])
    same, rows = compare(a, b)
    for row in rows:
        print(json.dumps(row))
    print("COUNTS EQUAL" if same else "COUNTS DIFFER")
    return 0 if same else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
