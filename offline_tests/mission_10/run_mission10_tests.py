
"""Mission 10 - Offline tests and automatic evidence generation."""

import sys
import unittest
from datetime import datetime
from pathlib import Path

from mock_tello import MockTello
from mission10_safety import Mission10Safety
from mission10_imu_log_student import count_no_valid_imu
import json


FIXTURES = Path(__file__).parent / "fixtures"

PROJECT_ROOT = Path(__file__).resolve().parents[2]
EVIDENCE_DIR = PROJECT_ROOT / "evidence" / "mission10"
REPORT_FILE = EVIDENCE_DIR / "M10_validation_report.txt"


class TestMission10LogAnalyzer(unittest.TestCase):

    def test_TC01_normal_log(self):
        result = count_no_valid_imu(FIXTURES / "TC01_normal.csv")
        self.assertEqual(result["count"], 0)
        self.assertIsNone(result["error"])
        self.assertEqual(result["rows_scanned"], 3)

    def test_TC02_explicit_imu_refusal(self):
        result = count_no_valid_imu(FIXTURES / "TC02_imu_refusal.csv")
        self.assertEqual(result["count"], 1)
        self.assertEqual(result["timestamps"], ["12:01:02"])
        self.assertEqual(result["commands"], ["cw 90"])
        self.assertEqual(result["root_cause_status"], "UNRESOLVED")

    def test_TC03_timeout_is_not_imu_refusal(self):
        result = count_no_valid_imu(FIXTURES / "TC03_timeout.csv")
        self.assertEqual(result["count"], 0)
        self.assertIsNone(result["error"])

    def test_TC04_case_insensitive_detection(self):
        result = count_no_valid_imu(
            FIXTURES / "TC04_imu_case_insensitive.csv"
        )
        self.assertEqual(result["count"], 1)
        self.assertEqual(result["timestamps"], ["12:03:01"])
        self.assertEqual(result["commands"], ["CW 90"])

    def test_TC05_missing_response_column(self):
        result = count_no_valid_imu(FIXTURES / "TC05_missing_column.csv")
        self.assertEqual(result["count"], 0)
        self.assertEqual(
            result["error"],
            "Required column 'response' is missing."
        )

    def test_TC06_empty_csv(self):
        result = count_no_valid_imu(FIXTURES / "TC06_empty.csv")
        self.assertEqual(result["count"], 0)
        self.assertEqual(result["rows_scanned"], 0)
        self.assertEqual(result["root_cause_status"], "UNRESOLVED")
        self.assertIsNone(result["error"])


class TestMission10Safety(unittest.TestCase):

    def test_normal_commands_are_accepted(self):
        sdk = MockTello(["ok", "ok"])
        safety = Mission10Safety(sdk)

        self.assertEqual(safety.execute("command"), "OK")
        self.assertEqual(safety.execute("forward 30"), "OK")
        self.assertEqual(len(sdk.sent_commands), 2)

    def test_imu_refusal_activates_safety_lock(self):
        sdk = MockTello(["error No valid imu"])
        safety = Mission10Safety(sdk)

        self.assertEqual(safety.execute("cw 90"), "IMU_REFUSAL")
        self.assertEqual(safety.state, "IMU_FAULT")
        self.assertEqual(safety.execute("forward 30"), "BLOCKED")
        self.assertEqual(sdk.sent_commands, ["cw 90"])

    def test_blocked_command_is_recorded(self):
        sdk = MockTello(["error No valid imu"])
        safety = Mission10Safety(sdk)

        safety.execute("cw 90")
        safety.execute("forward 30")

        self.assertEqual(len(safety.events), 2)
        self.assertEqual(safety.events[1]["status"], "BLOCKED")
        self.assertEqual(safety.events[1]["state"], "IMU_FAULT")
        self.assertEqual(sdk.blocked_commands, ["forward 30"])

    def test_timeout_is_not_imu_refusal(self):
        sdk = MockTello([None])
        safety = Mission10Safety(sdk)

        self.assertEqual(safety.execute("forward 30"), "TIMEOUT")
        self.assertEqual(safety.state, "TIMEOUT")
        self.assertFalse(sdk.imu_fault)

    def test_timeout_blocks_movement_without_imu_fault(self):
        sdk = MockTello([None, "ok"])
        safety = Mission10Safety(sdk)

        self.assertEqual(safety.execute("forward 30"), "TIMEOUT")
        self.assertEqual(safety.state, "TIMEOUT")

        self.assertEqual(safety.execute("right 30"), "BLOCKED")
        self.assertFalse(sdk.imu_fault)

        self.assertEqual(sdk.sent_commands, ["forward 30"])
        self.assertEqual(sdk.blocked_commands, ["right 30"])

    def test_no_automatic_retry_after_imu_refusal(self):
        sdk = MockTello(["error No valid imu"])
        safety = Mission10Safety(sdk)

        safety.execute("cw 90")
        safety.execute("cw 90")

        self.assertEqual(sdk.sent_commands, ["cw 90"])
        self.assertEqual(safety.events[-1]["status"], "BLOCKED")


def generate_report(result):
    """Generate or update the Mission 10 validation report."""

    EVIDENCE_DIR.mkdir(parents=True, exist_ok=True)

    total = result.testsRun
    failures = len(result.failures)
    errors = len(result.errors)
    skipped = len(result.skipped)
    passed = total - failures - errors - skipped

    status = "PASS" if result.wasSuccessful() else "FAIL"

    timestamp = datetime.now().astimezone().strftime(
        "%Y-%m-%d %H:%M:%S %Z"
    )

    report = f"""MISSION 10 - AUTOMATED VALIDATION REPORT

Validation date: {timestamp}

EXECUTION SUMMARY
-----------------
Overall result: {status}
Tests executed: {total}
Passed: {passed}
Failed: {failures}
Errors: {errors}
Skipped: {skipped}

TEST GROUPS
-----------
CSV analyzer tests: 6
Safety policy tests: 6

SCOPE AND LIMITATIONS
---------------------
- All tests are executed offline.
- CSV fixtures are synthetic test data.
- The Mock SDK is self-designed and performs no network communication.
- No real Tello connection or physical flight is involved.
- No physical IMU fault was induced.
- Test success does not demonstrate a physical drone correction.

HISTORICAL INVESTIGATION
------------------------
The historical incident analysis is maintained separately in
M10_historical_analysis.txt.

The original historical CSV archive was not provided to the team.
The historical analysis is based on the information transcribed
in the Mission 10 Student Guide.

The historical root cause remains UNRESOLVED.

This report is automatically regenerated after each test run.
"""

    REPORT_FILE.write_text(report, encoding="utf-8")

    print(f"\nEvidence report updated: {REPORT_FILE}")
    print(f"Overall result: {status} ({passed}/{total} passed)")


def generate_mock_trace():
    """Generate a reproducible offline Mock SDK demonstration trace."""

    EVIDENCE_DIR.mkdir(parents=True, exist_ok=True)

    sdk = MockTello(["error No valid imu"])
    safety = Mission10Safety(sdk)

    first_result = safety.execute("cw 90")
    second_result = safety.execute("forward 30")

    timestamp = datetime.now().astimezone().strftime(
        "%Y-%m-%d %H:%M:%S %Z"
    )

    trace = {
        "title": "Mission 10 - Mock SDK Demonstration",
        "generated_at": timestamp,
        "execution_mode": "OFFLINE SIMULATION",
        "scenario": [
            {
                "step": 1,
                "command": "cw 90",
                "result": first_result,
                "description": "Simulated IMU refusal."
            },
            {
                "step": 2,
                "command": "forward 30",
                "result": second_result,
                "description": "Movement blocked by the safety policy."
            }
        ],
        "final_state": safety.state,
        "sent_commands": sdk.sent_commands,
        "blocked_commands": sdk.blocked_commands,
        "sdk_trace": sdk.command_trace,
        "safety_events": safety.events,
        "limitations": [
            "Synthetic simulation only.",
            "No real Tello connection.",
            "No network communication.",
            "No physical flight or IMU fault injection."
        ]
    }

    trace_file = EVIDENCE_DIR / "M10_mock_sdk_trace.txt"

    trace_file.write_text(
        json.dumps(trace, indent=4, ensure_ascii=False),
        encoding="utf-8"
    )

    print(f"Mock SDK trace generated: {trace_file}")


if __name__ == "__main__":
    suite = unittest.defaultTestLoader.loadTestsFromModule(
        sys.modules[__name__]
    )

    result = unittest.TextTestRunner(verbosity=2).run(suite)

    generate_report(result)
    generate_mock_trace()

    sys.exit(0 if result.wasSuccessful() else 1)