"""Exact grid_terrain Debug sequences, shared by both Qhull backends.

Replayed with C++ 8edf734 and libivp efa5287. The grid's point array is
four bytes past a 16-byte boundary. Each cached grid point read reports
the same assertion, so each complete sequence fits in a single run.
"""

import sys


SCENARIO = 203
DT = 1.0 / 180.0
REPORT = b"ASSERTION FAILURE: (intp(res) & 15) == 0\n"
COUNTS = {"reference": 20576, "mainline": 20659, "locality": 20695}


def check(path, side, expected):
    count = 0
    with open(path, "rb") as stream:
        for line in stream:
            if not line.startswith(b"ASSERTION FAILURE:"):
                continue
            count += 1
            if line != REPORT:
                raise ValueError(f"{side} unexpected assertion #{count}: {line[:120]!r}")
    if count != expected:
        raise ValueError(f"{side} expected {expected} assertions, got {count}")


def main(policy, dt, steps, reference, candidate):
    if float(dt) != DT or int(steps) != 480:
        raise ValueError("grid_terrain baseline requires 480 steps at 1/180 s")
    # Pin the C++ side too, even if both runners drift identically.
    check(reference, "cpp", COUNTS["reference"])
    check(candidate, policy, COUNTS[policy])
    print(f"BASELINE(cpp={COUNTS['reference']},{policy}={COUNTS[policy]})")


if __name__ == "__main__":
    try:
        main(*sys.argv[1:])
    except (KeyError, OSError, ValueError) as error:
        sys.exit(str(error))
