#!/usr/bin/env python3
"""Regression tests for parity comparison expectation handling."""

import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest


REPO = Path(__file__).resolve().parents[1]
COMPARE = REPO / "tools" / "parity" / "compare.sh"
SCENARIO = "freefall"


def frame(x, step, scenario, dt):
    zero = {"x": 0.0, "y": 0.0, "z": 0.0}
    return {
        "step": step, "scenario": scenario, "dt": dt, "time": step * dt,
        "objects": [{
            "id": 0, "type": "ball",
            "pos": {"x": x, "y": 0.0, "z": 0.0},
            "quat": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
            "lin_vel": zero,
            "ang_vel": zero,
        }],
    }


class ParityCompareTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        self.reference = self.root / "reference"
        self.candidate = self.root / "candidate"
        self.reference.mkdir()
        self.candidate.mkdir()
        self.write_run(self.reference, 0.0, 0)
        self.write_run(self.candidate, 0.0, 0)

    def tearDown(self):
        self.temp.cleanup()

    @staticmethod
    def write_run(directory, x, return_code, scenario=SCENARIO):
        scenario_id = {"freefall": 0, "grid_terrain": 203, "fast_impacts": 206}[scenario]
        _, dt, steps = next(row.split() for row in (REPO / "tools/scenarios.txt").read_text().splitlines()
                            if row.split()[:1] == [scenario])
        payload = "".join(json.dumps(frame(x, i, scenario_id, float(dt))) + "\n"
                          for i in range(int(steps) + 1))
        (directory / f"{scenario}.jsonl").write_text(payload)
        (directory / f"{scenario}.out").write_text(payload)
        (directory / f"{scenario}.err").write_text("")
        (directory / f"{scenario}.rc").write_text(f"{return_code}\n")

    def compare(self, *options, scenario=SCENARIO):
        environment = os.environ.copy()
        environment["SCENARIOS"] = scenario
        return subprocess.run(
            [str(COMPARE), *options,
             str(self.reference), str(self.candidate)],
            env=environment,
            text=True,
            capture_output=True,
            check=False,
        )

    def expectation_file(self, scenario=SCENARIO):
        path = self.root / "expected.txt"
        path.write_text(f"{scenario}\n")
        return path

    def test_backend_mainline_contracts(self):
        def entries(path):
            return {line.strip() for line in path.read_text().splitlines()
                    if line.strip() and not line.startswith("#")}

        lists = {}
        for backend in ("OFF", "ON"):
            path = subprocess.check_output(
                ["bash", "-uc", 'source "$1"; echo "$EXPECTED_MAINLINE"',
                 "bash", str(COMPARE.with_name("common.sh"))],
                env=dict(os.environ, PARITY_REENTRANT_QHULL=backend),
                text=True,
            ).strip()
            lists[backend] = entries(Path(path))
            scenario = "fast_impacts"
            self.write_run(self.reference, 0.0, 0, scenario)
            for changed in (False, True):
                with self.subTest(backend=backend, changed=changed):
                    self.write_run(self.candidate, float(changed), 0, scenario)
                    exact = self.compare("--expect-differences", path,
                                         scenario=scenario)
                    self.assertEqual(exact.returncode == 0,
                                     changed == (backend == "ON"),
                                     exact.stdout + exact.stderr)
                    sweep = self.compare("--allow-differences", path,
                                         scenario=scenario)
                    self.assertEqual(sweep.returncode == 0,
                                     not changed or backend == "ON",
                                     sweep.stdout + sweep.stderr)

        self.assertEqual(len(lists["OFF"]), 23)
        self.assertEqual(lists["ON"], lists["OFF"] | {"fast_impacts"})
        locality = entries(COMPARE.with_name("edit_locality_expected_differences.txt"))
        self.assertEqual(len(locality), 39)
        self.assertTrue(lists["ON"] < locality)
        self.assertFalse(entries(COMPARE.with_name("mainline_debug_text_differences.txt")))

    def grid_run(self, directory, count, x=0.0):
        self.write_run(directory, x, 0, "grid_terrain")
        path = directory / "grid_terrain.err"
        path.write_bytes(b"ASSERTION FAILURE: (intp(res) & 15) == 0\n" * count)
        return path

    def grid_compare(self, policy):
        options = ["--text", "--asserts", "--assert-policy", policy]
        if policy != "reference":
            options.extend(["--expect-differences", str(self.expectation_file("grid_terrain"))])
        return self.compare(*options, scenario="grid_terrain")

    def test_grid_debug_baseline_is_exact_for_both_sides(self):
        original = self.grid_run(self.reference, 20576)
        for policy, count in (("reference", 20576), ("mainline", 20659), ("locality", 20695)):
            with self.subTest(policy=policy):
                candidate = self.grid_run(self.candidate, count, float(policy != "reference"))
                result = self.grid_compare(policy)
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
                self.assertIn(f"asserts:BASELINE(cpp=20576,{policy}={count})", result.stdout)
                for path in (original, candidate):
                    saved = path.read_bytes()
                    for bad in (saved.split(b"\n", 1)[1], saved + saved.splitlines(True)[0],
                                saved.replace(b"& 15", b"&  3", 1), b""):
                        path.write_bytes(bad)
                        result = self.grid_compare(policy)
                        self.assertNotEqual(result.returncode, 0)
                        self.assertIn("status:UNEXPECTED_DIAGNOSTIC", result.stdout)
                    path.write_bytes(saved)

    def test_grid_baseline_requires_actual_standard_frames(self):
        for field, value in (("scenario", 1), ("dt", 0.01)):
            with self.subTest(field=field):
                for directory, count, x in ((self.reference, 20576, 0.0), (self.candidate, 20659, 1.0)):
                    path = self.grid_run(directory, count, x).with_suffix(".jsonl")
                    rows = path.read_text().splitlines()
                    last = json.loads(rows[-1])
                    last[field] = value
                    rows[-1] = json.dumps(last)
                    path.write_text("\n".join(rows) + "\n")
                result = self.grid_compare("mainline")
                self.assertNotEqual(result.returncode, 0)
                self.assertIn("status:UNEXPECTED_JSON", result.stdout)
                self.assertNotIn("asserts:BASELINE", result.stdout)

    def test_grid_matching_drift_and_wrong_policy_fail(self):
        self.grid_run(self.reference, 20659)
        self.grid_run(self.candidate, 20659)
        result = self.grid_compare("reference")
        self.assertIn("status:UNEXPECTED_DIAGNOSTIC", result.stdout)
        self.grid_run(self.reference, 20576)
        self.grid_run(self.candidate, 20659, 1.0)
        result = self.grid_compare("locality")
        self.assertIn("status:UNEXPECTED_DIAGNOSTIC", result.stdout)
        # Direct --asserts still compares both sequences with no policy override.
        result = self.compare("--asserts", "--expect-differences",
                              str(self.expectation_file("grid_terrain")), scenario="grid_terrain")
        self.assertIn("status:UNEXPECTED_DIAGNOSTIC", result.stdout)

    def test_invalid_grid_json_does_not_hide_assertion_drift(self):
        for side in ("cpp", "mainline"):
            with self.subTest(side=side):
                self.grid_run(self.reference, 20575 if side == "cpp" else 20576)
                err = self.grid_run(self.candidate, 20658 if side == "mainline" else 20659, 1.0)
                err.with_suffix(".jsonl").write_text("{bad}\n")
                result = self.grid_compare("mainline")
                self.assertNotEqual(result.returncode, 0)
                self.assertIn("status:UNEXPECTED_JSON", result.stdout)
                self.assertIn(f"asserts:DIFF({side} expected", result.stdout)
                self.assertNotIn("asserts:BASELINE", result.stdout)

    def test_grid_baseline_cannot_replace_trajectory_or_artifact_checks(self):
        self.grid_run(self.reference, 20576)
        err = self.grid_run(self.candidate, 20659)
        self.assertIn("status:MISSING_EXPECTED_DIFF", self.grid_compare("mainline").stdout)
        self.grid_run(self.candidate, 20659, 1.0)
        err.with_suffix(".rc").write_text("1\n")
        self.assertIn("status:UNEXPECTED_RC", self.grid_compare("mainline").stdout)
        err.with_suffix(".rc").write_text("0\n")
        err.with_suffix(".jsonl").write_text("{}\n")
        self.assertIn("status:UNEXPECTED_JSON", self.grid_compare("mainline").stdout)
        err.unlink()
        self.assertIn("status:UNEXPECTED_MISSING", self.grid_compare("mainline").stdout)

    def test_assert_policy_only_applies_to_standard_grid_debug(self):
        expected = str(self.expectation_file())
        self.write_run(self.candidate, 1.0, 0)
        (self.candidate / f"{SCENARIO}.err").write_text("ASSERTION FAILURE: unexpected\n")
        result = self.compare("--asserts", "--assert-policy", "mainline",
                              "--expect-differences", expected)
        self.assertIn("status:UNEXPECTED_DIAGNOSTIC", result.stdout)
        self.write_run(self.candidate, 0.0, 0)
        for options in (("--assert-policy", "mainline"),
                        ("--asserts", "--assert-policy", "unknown"),
                        ("--asserts", "--assert-policy", "reference", "--steps", "240"),
                        ("--asserts", "--assert-policy", "mainline", "--allow-differences", expected)):
            with self.subTest(options=options):
                result = self.compare(*options)
                self.assertNotEqual(result.returncode, 0)
                self.assertIn("--assert-policy", result.stderr)

    def test_grid_baseline_does_not_exempt_release_stderr_or_unlisted_motion(self):
        self.grid_run(self.reference, 20576)
        self.grid_run(self.candidate, 20659, 1.0)
        result = self.compare("--stderr", "--expect-differences",
                              str(self.expectation_file("grid_terrain")), scenario="grid_terrain")
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("status:UNEXPECTED_DIAGNOSTIC", result.stdout)
        result = self.compare("--asserts", "--assert-policy", "mainline",
                              "--expect-differences", str(self.expectation_file()),
                              scenario="grid_terrain")
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("must be registered", result.stderr)

    def test_identical_runs_pass_without_expectations(self):
        result = self.compare("--text", "--stderr")
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn("1/1 identical", result.stdout)

    def test_only_valid_complete_trajectories_can_be_expected(self):
        path = self.candidate / f"{SCENARIO}.jsonl"
        self.write_run(self.candidate, 1.0, 0)
        rows = path.read_text().splitlines(keepends=True)
        for invalid in ("", "{bad}\n", "".join(rows[:-1]), rows[0] * len(rows),
                        "".join(rows[:-1] + ["{}\n"]),
                        "".join(rows).replace('"x": 1.0', '"x": NaN')):
            with self.subTest(size=len(invalid)):
                path.write_text(invalid)
                result = self.compare("--expect-differences", str(self.expectation_file()))
                self.assertNotEqual(result.returncode, 0)
                self.assertIn("status:UNEXPECTED_JSON", result.stdout)

    def test_invalid_json_constants_outside_motion_fields_fail(self):
        expected = str(self.expectation_file())
        for options in ((), ("--expect-differences", expected), ("--allow-differences", expected)):
            self.write_run(self.candidate, 1.0 if options else 0.0, 0)
            path = self.candidate / f"{SCENARIO}.jsonl"
            rows = path.read_text().splitlines(keepends=True)
            last = json.loads(rows[-1])
            for token in ("NaN", "Infinity", "-Infinity"):
                with self.subTest(options=options, token=token):
                    last["objects"][0]["energy"] = float(token)
                    path.write_text("".join(rows[:-1]) + json.dumps(last) + "\n")
                    result = self.compare(*options)
                    self.assertNotEqual(result.returncode, 0)
                    self.assertIn("status:UNEXPECTED_JSON", result.stdout)

    def test_motion_preserves_the_sign_of_zero(self):
        path = self.candidate / f"{SCENARIO}.jsonl"
        payload = path.read_text()
        for number in ("-0", "-0.0"):
            with self.subTest(number=number):
                path.write_text(payload.replace('"x": 0.0', f'"x": {number}', 1))
                result = self.compare()
                self.assertNotEqual(result.returncode, 0)
                self.assertIn("first_diff=0", result.stdout)
                self.assertIn("status:UNEXPECTED_DIFF", result.stdout)

    def test_invalid_object_cannot_satisfy_an_expected_difference(self):
        path = self.candidate / f"{SCENARIO}.jsonl"
        self.write_run(self.candidate, 1.0, 0)
        rows = path.read_text().splitlines(keepends=True)
        # A valid divergence earlier in the trace must not mask a broken last frame.
        for old, new in (('"id": 0', '"id": false'), ('"type": "ball"', '"type": 0'),
                         ('"pos": {', '"pos": {"w": 1, '), ('"quat": {', '"quat": {"v": 1, '),
                         ('"x": 1.0', '"x": 2, "x": 1.0')):
            with self.subTest(new=new):
                path.write_text("".join(rows[:-1]) + rows[-1].replace(old, new, 1))
                result = self.compare("--expect-differences", str(self.expectation_file()))
                self.assertNotEqual(result.returncode, 0)
                self.assertIn("status:UNEXPECTED_JSON", result.stdout)

    def test_expected_motion_does_not_hide_diagnostics(self):
        self.write_run(self.candidate, 1.0, 0)
        for flag, message in (("--stderr", "error\n"),
                              ("--asserts", "ASSERTION FAILURE: extra\n")):
            for mode in ("--expect-differences", "--allow-differences"):
                with self.subTest(flag=flag, mode=mode):
                    (self.candidate / f"{SCENARIO}.err").write_text(message)
                    result = self.compare(flag, mode, str(self.expectation_file()))
                    self.assertNotEqual(result.returncode, 0)
                    self.assertIn("status:UNEXPECTED_DIAGNOSTIC", result.stdout)

    def test_repeated_assertion_must_have_the_same_multiplicity(self):
        self.write_run(self.candidate, 1.0, 0)
        line = "ASSERTION FAILURE: same\n"
        (self.reference / f"{SCENARIO}.err").write_text(line)
        (self.candidate / f"{SCENARIO}.err").write_text(line * 2)
        result = self.compare("--asserts", "--expect-differences", str(self.expectation_file()))
        self.assertNotEqual(result.returncode, 0)

    def test_equal_nonzero_return_codes_fail(self):
        self.write_run(self.reference, 0.0, 1)
        self.write_run(self.candidate, 1.0, 1)
        result = self.compare("--expect-differences", str(self.expectation_file()))
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("status:UNEXPECTED_RC", result.stdout)

    def test_unlisted_difference_fails(self):
        self.write_run(self.candidate, 1.0, 0)
        result = self.compare()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("status:UNEXPECTED_DIFF", result.stdout)

    def test_listed_difference_passes(self):
        self.write_run(self.candidate, 1.0, 0)
        result = self.compare(
            "--expect-differences", str(self.expectation_file()))
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn("status:EXPECTED_DIFF", result.stdout)
        self.assertIn("1/1 expected differences", result.stdout)

    def test_missing_listed_difference_fails(self):
        result = self.compare(
            "--expect-differences", str(self.expectation_file()))
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("status:MISSING_EXPECTED_DIFF", result.stdout)

    def test_allow_list_accepts_identical_scenario(self):
        result = self.compare(
            "--allow-differences", str(self.expectation_file()))
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn("status:OK", result.stdout)

    def test_allow_list_accepts_listed_difference(self):
        self.write_run(self.candidate, 1.0, 0)
        result = self.compare(
            "--allow-differences", str(self.expectation_file()))
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn("status:ALLOWED_DIFF", result.stdout)

    def test_return_code_difference_is_never_expected(self):
        self.write_run(self.candidate, 1.0, 1)
        result = self.compare(
            "--expect-differences", str(self.expectation_file()))
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("status:UNEXPECTED_RC", result.stdout)

    def test_missing_artifact_is_never_expected(self):
        self.write_run(self.candidate, 1.0, 0)
        (self.candidate / f"{SCENARIO}.rc").unlink()
        result = self.compare(
            "--expect-differences", str(self.expectation_file()))
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("status:UNEXPECTED_MISSING", result.stdout)

    def test_unknown_expected_scenario_fails(self):
        result = self.compare(
            "--expect-differences", str(self.expectation_file("not_a_scene")))
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("unknown expected scenario", result.stderr)


if __name__ == "__main__":
    unittest.main()
