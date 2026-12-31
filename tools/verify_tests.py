"""Discover the repository tests and give verify.ps1 structured unittest results."""

import json
import unittest


class VerifyResult(unittest.TextTestResult):
    passed = 0

    def addSuccess(self, test):
        super().addSuccess(test)
        self.passed += 1


if __name__ == "__main__":
    suite = unittest.defaultTestLoader.discover("tests", pattern="test_*.py")
    result = unittest.TextTestRunner(resultclass=VerifyResult).run(suite)
    notes = [f"SKIP {test}: {reason}" for test, reason in result.skipped]
    notes.extend(f"Expected failure: {test}" for test, _ in result.expectedFailures)
    notes.extend(f"Unexpected success: {test}" for test in result.unexpectedSuccesses)
    notes.extend(f"{test}: {trace.rstrip().splitlines()[-1]}"
                 for test, trace in result.errors + result.failures)
    print(json.dumps(dict(run=result.testsRun, passed=result.passed,
                          skipped=len(result.skipped), notes=notes)))
    raise SystemExit(0 if result.wasSuccessful() and result.passed else 1)
