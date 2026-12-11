
"""Mission 9 - Offline test runner.

This runner processes offline JSON fixtures only.
It must never connect to or control a Tello drone.
"""

import json
import sys
from datetime import datetime
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[2]

sys.path.insert(0, str(PROJECT_ROOT / "source"))

from mission09_validator import (
    Observation,
    validate_observation,
    validate_reading_group,
    check_reference_frame,
    parse_timestamp,
    calculate_statistics,
)


CONFIG_PATH = PROJECT_ROOT / "offline_tests" / "mission_9" / "mission09_config.json"
FIXTURES_DIR = PROJECT_ROOT / "offline_tests" / "mission_9" / "fixtures"
REPORT_PATH = PROJECT_ROOT / "evidence" / "mission09" / "M9_offline_validation_report.txt"


def load_json(path):
    with path.open("r", encoding="utf-8") as file:
        return json.load(file)


def make_observation(data):
    return Observation(
        observation_id=data.get("observation_id", ""),
        mid=data.get("mid"),
        x=data.get("x"),
        y=data.get("y"),
        z=data.get("z"),
        timestamp=data.get("timestamp", ""),
        checkpoint=data.get("checkpoint", ""),
        source=data.get("source", ""),
        program_version=data.get("program_version", ""),
    )


def run_fixture(path, config):
    fixture = load_json(path)

    test_id = fixture["test_id"]
    expected = fixture["expected_result"]
    reference_time = parse_timestamp(fixture["reference_time"])

    lines = [
        "",
        "=" * 65,
        f"{test_id} - {fixture['description']}",
        "=" * 65,
        f"Expected result: {expected}",
        f"Program version: {config['program_version']}",
        "",
        "OBSERVATION LOG",
    ]

    seen_ids = set()
    accepted_observations = []
    rejected_codes = []

    for raw_data in fixture["observations"]:
        observation = make_observation(raw_data)

        result = validate_observation(
            observation,
            config,
            reference_time,
            seen_ids,
            expected_checkpoint=fixture["checkpoint"],
        )

        # Register the ID even if this observation was rejected.
        # This allows a later record with the same ID to be detected.
        if observation.observation_id:
            seen_ids.add(observation.observation_id)

        if result.accepted:
            accepted_observations.append(observation)
        else:
            rejected_codes.append(result.reason_code)

        lines.append(
            f"{observation.observation_id}: "
            f"mid={observation.mid}, "
            f"x={observation.x}, y={observation.y}, z={observation.z}, "
            f"time={observation.timestamp}, "
            f"source={observation.source}"
        )
        lines.append(
            f"  Decision: {'ACCEPT' if result.accepted else 'REJECT'}"
        )
        lines.append(f"  Reason code: {result.reason_code}")
        lines.append(f"  Reason: {result.reason}")

    # Test-level decision
    if test_id == "TC01":
        group_result = validate_reading_group(
            accepted_observations, config
        )
        lines.extend([
            "",
            "GROUP VALIDATION",
            f"Decision: {'ACCEPT' if group_result.accepted else 'REJECT'}",
            f"Reason code: {group_result.reason_code}",
            f"Reason: {group_result.reason}",
        ])
        actual = (
            "ACCEPT"
            if len(accepted_observations) == len(fixture["observations"])
            and group_result.accepted
            else "REJECT"
        )
                # Statistical analysis of accepted observations
        statistics_result = calculate_statistics(
            accepted_observations,
            planned_attempts=len(fixture["observations"])
        )

        lines.extend([
            "",
            "STATISTICAL ANALYSIS",
            f"Valid readings: {statistics_result['valid_count']}",
            f"Planned attempts: {statistics_result['planned_attempts']}",
            f"Recognition rate: "
            f"{statistics_result['recognition_rate_percent']}%",
            "",
            "Median coordinates (cm):",
            f"X: {statistics_result['median_x']}",
            f"Y: {statistics_result['median_y']}",
            f"Z: {statistics_result['median_z']}",
            "",
            "Dispersion (cm):",
            f"X: {statistics_result['dispersion_x']}",
            f"Y: {statistics_result['dispersion_y']}",
            f"Z: {statistics_result['dispersion_z']}",
        ])

    elif test_id == "TC05":
        # TC05-A: insufficient number of valid readings
        group_result = validate_reading_group(
            accepted_observations, config
        )

        lines.extend([
            "",
            "TC05-A - INSUFFICIENT READINGS",
            f"Decision: {'ACCEPT' if group_result.accepted else 'REJECT'}",
            f"Reason code: {group_result.reason_code}",
            f"Reason: {group_result.reason}",
            "",
        ])

        scenario_a = (
            "ACCEPT" if group_result.accepted else "REJECT"
        )

        # TC05-B: excessive measurement dispersion
        additional = fixture["additional_scenario"]
        scenario_b_observations = [
            make_observation(data)
            for data in additional["observations"]
        ]

        scenario_b_result = validate_reading_group(
            scenario_b_observations, config
        )

        scenario_b = (
            "ACCEPT" if scenario_b_result.accepted else "REJECT"
        )
        rejected_codes.append(group_result.reason_code)
        rejected_codes.append(scenario_b_result.reason_code)

        lines.extend([
            f"{additional['scenario_id']} - "
            f"{additional['description']}",
            f"Decision: {scenario_b}",
            f"Reason code: {scenario_b_result.reason_code}",
            f"Reason: {scenario_b_result.reason}",
        ])

        actual = (
            "REJECT"
            if scenario_a == fixture["expected_result"]
            and scenario_b == additional["expected_result"]
            and scenario_b_result.reason_code == "UNSTABLE_READINGS"
            else "UNEXPECTED"
        )

    elif test_id == "TC06":
        reference_result = check_reference_frame(
            fixture.get("pad_orientation"),
            fixture.get("room_reference"),
        )

        lines.extend([
            "",
            "REFERENCE FRAME VALIDATION",
            "Local observation: "
            + ("AVAILABLE" if accepted_observations else "NOT AVAILABLE"),
            "Coordinate frame: PAD-LOCAL",
            f"Global conversion: "
            f"{'ALLOWED' if reference_result.accepted else 'REJECTED'}",
            f"Reason code: {reference_result.reason_code}",
            f"Reason: {reference_result.reason}",
        ])

        actual = (
            "REJECT_GLOBAL_CONVERSION"
            if accepted_observations and not reference_result.accepted
            else "UNEXPECTED"
        )


    elif test_id == "TC07":
        reference_result = check_reference_frame(
            fixture.get("pad_orientation"),
            fixture.get("room_reference"),
        )

        lines.extend([
            "",
            "REFERENCE FRAME VALIDATION",
            "Local observation: "
            + ("AVAILABLE" if accepted_observations else "NOT AVAILABLE"),
            "Coordinate frame: PAD-LOCAL",
            f"Global conversion: "
            f"{'ALLOWED' if reference_result.accepted else 'REJECTED'}",
            f"Reason code: {reference_result.reason_code}",
            f"Reason: {reference_result.reason}",
        ])

        actual = (
            "ACCEPT_GLOBAL_CONVERSION"
            if accepted_observations and reference_result.accepted
            else "UNEXPECTED"
        )

    elif test_id == "TC08":
        reference_result = check_reference_frame(
            fixture.get("pad_orientation"),
            fixture.get("room_reference"),
        )

        lines.extend([
            "",
            "REFERENCE FRAME VALIDATION",
            "Local observation: "
            + ("AVAILABLE" if accepted_observations else "NOT AVAILABLE"),
            "Coordinate frame: PAD-LOCAL",
            f"Global conversion: "
            f"{'ALLOWED' if reference_result.accepted else 'REJECTED'}",
            f"Reason code: {reference_result.reason_code}",
            f"Reason: {reference_result.reason}",
        ])

        actual = (
            "REJECT_GLOBAL_CONVERSION"
            if accepted_observations
            and not reference_result.accepted
            and reference_result.reason_code == "INVALID_ROOM_AXES"
            else "UNEXPECTED"
        )


    elif test_id == "TC04":
        statistics_result = calculate_statistics(
            accepted_observations,
            planned_attempts=len(fixture["observations"])
        )

        lines.extend([
            "",
            "STATISTICAL ANALYSIS",
            f"Valid readings: {statistics_result['valid_count']}",
            f"Planned attempts: {statistics_result['planned_attempts']}",
            f"Recognition rate: "
            f"{statistics_result['recognition_rate_percent']}%",
            "Median coordinates (cm):",
            f"X: {statistics_result['median_x']}",
            f"Y: {statistics_result['median_y']}",
            f"Z: {statistics_result['median_z']}",
            "Dispersion (cm):",
            f"X: {statistics_result['dispersion_x']}",
            f"Y: {statistics_result['dispersion_y']}",
            f"Z: {statistics_result['dispersion_z']}",
        ])

        actual = "REJECT" if rejected_codes else "ACCEPT"

    else:
        actual = "REJECT" if rejected_codes else "ACCEPT"

    passed = actual == expected

    lines.extend([
        "",
        f"Actual result: {actual}",
        f"Test status: {'PASS' if passed else 'FAIL'}",
        f"Rejected reason codes: {', '.join(rejected_codes) or 'None'}",
    ])

    return lines, passed


def main():
    config = load_json(CONFIG_PATH)

    fixture_paths = sorted(FIXTURES_DIR.glob("TC*.json"))

    if len(fixture_paths) != 9:
        print(
            f"ERROR: Expected 9 fixture files, found {len(fixture_paths)}."
        )
        return 1

    report_lines = [
        "MISSION 9 - OFFLINE VALIDATION REPORT",
        f"Generated: {datetime.now().astimezone().isoformat()}",
        f"Program version: {config['program_version']}",
        "Execution mode: OFFLINE FIXTURES ONLY",
        "Drone connection: NOT USED",
        "Automatic movement correction: NOT IMPLEMENTED",
    ]

    passed_count = 0

    for fixture_path in fixture_paths:
        lines, passed = run_fixture(fixture_path, config)
        report_lines.extend(lines)

        if passed:
            passed_count += 1

    total = len(fixture_paths)

    report_lines.extend([
        "",
        "=" * 65,
        "FINAL SUMMARY",
        "=" * 65,
        f"Tests passed: {passed_count}/{total}",
        f"Tests failed: {total - passed_count}/{total}",
        f"Overall result: {'PASS' if passed_count == total else 'FAIL'}",
    ])

    REPORT_PATH.parent.mkdir(parents=True, exist_ok=True)
    REPORT_PATH.write_text(
        "\n".join(report_lines) + "\n",
        encoding="utf-8",
    )

    print("\n".join(report_lines))
    print(f"\nReport saved to: {REPORT_PATH.relative_to(PROJECT_ROOT)}")

    return 0 if passed_count == total else 1


if __name__ == "__main__":
    raise SystemExit(main())
