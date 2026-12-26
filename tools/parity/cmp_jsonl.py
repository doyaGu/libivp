#!/usr/bin/env python3
"""Exact comparison of two scenario JSONL files.

usage: cmp_jsonl.py <reference.jsonl> <candidate.jsonl> [steps]

Prints "OK" or "DIFF" with the frame counts, the first frame in which pos,
quat, lin_vel or ang_vel of any object differs (bit for bit, as printed) and
the largest position difference. Exit 0 for identical, 1 for a valid
trajectory difference, 2 for an invalid or incomplete comparison.
"""
import json
import math
import sys
from itertools import zip_longest


def finite(x):
    return type(x) in (float, int) and math.isfinite(x)


def frames(path):
    with open(path) as stream:
        for i, line in enumerate(stream):
            row = json.loads(line)
            if (type(row["step"]) is not int or row["step"] != i or
                    type(row["scenario"]) is not int or not finite(row["dt"]) or
                    not finite(row["time"]) or not isinstance(row["objects"], list)):
                raise ValueError(f"{path}: invalid frame {i}")
            for obj in row["objects"]:
                for field in ("pos", "quat", "lin_vel", "ang_vel"):
                    v = obj[field]
                    axes = "xyzw" if field == "quat" else "xyz"
                    if not all(finite(v[k]) for k in axes):
                        raise ValueError(f"{path}: nonfinite {field} in frame {i}")
            yield row


def main():
    expected = int(sys.argv[3]) + 1 if len(sys.argv) > 3 else None
    first, max_pos, count = None, 0.0, 0
    for i, (a, b) in enumerate(zip_longest(frames(sys.argv[1]), frames(sys.argv[2]))):
        if a is None or b is None:
            raise ValueError(f"unequal frame counts at frame {i}")
        if a["scenario"] != b["scenario"] or a["dt"] != b["dt"]:
            raise ValueError(f"scenario or step size mismatch at frame {i}")
        if len(a["objects"]) != len(b["objects"]):
            raise ValueError(f"object count mismatch at frame {i}")
        for x, y in zip(a["objects"], b["objects"]):
            if x["id"] != y["id"] or x["type"] != y["type"]:
                raise ValueError(f"object identity mismatch at frame {i}")
            if first is None and any(x[k] != y[k] for k in ("pos", "quat", "lin_vel", "ang_vel")):
                first = i
            d = math.sqrt(sum((x["pos"][k] - y["pos"][k]) ** 2 for k in "xyz"))
            max_pos = max(max_pos, d)
        count += 1
    if count == 0 or (expected is not None and count != expected):
        raise ValueError(f"unexpected frame count {count}, expected {expected}")
    print(f"{'OK  ' if first is None else 'DIFF'} frames={count}/{count} first_diff={first} max_pos={max_pos:.3g}")
    return 0 if first is None else 1


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (ValueError, KeyError, TypeError, OSError, OverflowError) as error:
        print(f"INVALID {error}", file=sys.stderr)
        sys.exit(2)
