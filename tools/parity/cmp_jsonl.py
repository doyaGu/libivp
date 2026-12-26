#!/usr/bin/env python3
"""Exact comparison of two scenario JSONL files.

usage: cmp_jsonl.py <reference.jsonl> <candidate.jsonl> [steps] [--grid-debug]

Prints "OK" or "DIFF" with the frame counts, the first frame in which pos,
quat, lin_vel or ang_vel of any object differs (bit for bit, as printed) and
the largest position difference. Exit 0 for identical, 1 for a valid
trajectory difference, 2 for an invalid or incomplete comparison.
"""
import argparse
import json
import math
import sys
from itertools import zip_longest


def finite(x):
    return type(x) in (float, int) and math.isfinite(x)


def unique_fields(pairs):
    values = dict(pairs)
    if len(values) != len(pairs):
        raise ValueError("duplicate JSON field")
    return values


def reject_constant(token):
    # The Python decoder otherwise accepts NaN and infinities in any field.
    raise ValueError(f"invalid JSON constant {token}")


def parse_integer(token):
    # Both runners print negative floating-point zero as -0 with %g.
    return -0.0 if token == "-0" else int(token)


AXES = {"pos": "xyz", "quat": "xyzw", "lin_vel": "xyz", "ang_vel": "xyz"}


def same_motion(a, b):
    for field, axes in AXES.items():
        for axis in axes:
            x, y = a[field][axis], b[field][axis]
            if x != y or (x == 0 and math.copysign(1, x) != math.copysign(1, y)):
                return False
    return True


def frames(path, grid_debug):
    if grid_debug:
        from grid_terrain_debug_assertions import SCENARIO, DT
    decoder = json.JSONDecoder(parse_int=parse_integer, parse_constant=reject_constant,
                               object_pairs_hook=unique_fields)
    with open(path) as stream:
        for i, line in enumerate(stream):
            row = decoder.decode(line)
            if (type(row["step"]) is not int or row["step"] != i or
                    type(row["scenario"]) is not int or not finite(row["dt"]) or
                    not finite(row["time"]) or not isinstance(row["objects"], list)):
                raise ValueError(f"{path}: invalid frame {i}")
            if grid_debug and (row["scenario"] != SCENARIO or row["dt"] != DT):
                raise ValueError(f"{path}: wrong grid_terrain scenario or dt in frame {i}")
            for obj in row["objects"]:
                if type(obj["id"]) is not int or not isinstance(obj["type"], str):
                    raise ValueError(f"{path}: invalid object identity in frame {i}")
                for field, axes in AXES.items():
                    v = obj[field]
                    if (not isinstance(v, dict) or len(v) != len(axes) or
                            not all(finite(v[k]) for k in axes)):
                        raise ValueError(f"{path}: invalid {field} in frame {i}")
            yield row


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("reference")
    parser.add_argument("candidate")
    parser.add_argument("steps", nargs="?", type=int)
    parser.add_argument("--grid-debug", action="store_true")
    args = parser.parse_args()
    expected = args.steps + 1 if args.steps is not None else None
    first, max_pos, count = None, 0.0, 0
    reference = frames(args.reference, args.grid_debug)
    candidate = frames(args.candidate, args.grid_debug)
    for i, (a, b) in enumerate(zip_longest(reference, candidate)):
        if a is None or b is None:
            raise ValueError(f"unequal frame counts at frame {i}")
        if a["scenario"] != b["scenario"] or a["dt"] != b["dt"]:
            raise ValueError(f"scenario or step size mismatch at frame {i}")
        if len(a["objects"]) != len(b["objects"]):
            raise ValueError(f"object count mismatch at frame {i}")
        for x, y in zip(a["objects"], b["objects"]):
            if x["id"] != y["id"] or x["type"] != y["type"]:
                raise ValueError(f"object identity mismatch at frame {i}")
            if first is None and not same_motion(x, y):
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
