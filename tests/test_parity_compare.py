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


def frame(x, step=0):
    zero = {"x": 0.0, "y": 0.0, "z": 0.0}
    return {
        "step": step, "scenario": 1, "dt": 0.01, "time": step * 0.01,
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
        steps = next(int(row.split()[2]) for row in (REPO / "tools/scenarios.txt").read_text().splitlines()
                     if row.split()[:1] == [scenario])
        payload = "".join(json.dumps(frame(x, i)) + "\n" for i in range(steps + 1))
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

    def test_identical_runs_pass_without_expectations(self):
        result = self.compare("--text", "--stderr")
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn("1/1 identical", result.stdout)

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
