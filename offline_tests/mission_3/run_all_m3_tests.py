
import subprocess
import sys
import os
import re
from pathlib import Path
from datetime import datetime

import matplotlib.pyplot as plt


TEST_DIR = Path(__file__).resolve().parent
ROOT = TEST_DIR.parents[1]

SOURCE = ROOT / "source" / "tello_gui_STARTER_d.py"

EVIDENCE_DIR = ROOT / "evidence" / "mission03"
REPORT = EVIDENCE_DIR / "M3_validation_report.txt"
EDGE_CASE_IMAGE = EVIDENCE_DIR / "M3_edge_cases_validation.png"

TESTS = [
    "test_mock_connection.py",
    "test_m3_delays.py",
    "test_m3_abort.py",
    "test_m3_mock_mission.py",
    "validate_m3.py",
    "test_m3_edge_cases.py",
]

EDGE_CASES = [
    ("test_distance_too_small", "Distance below minimum (10 cm)"),
    ("test_distance_too_large", "Distance above maximum (501 cm)"),
    ("test_unsupported_command", "Unsupported command"),
    ("test_incorrect_return_to_start", "Incorrect return to start"),
    ("test_valid_return_to_start", "Valid return to start"),
    ("test_repeated_scans", "Repeated scans at same point"),
]

results = []
edge_case_results = {}
report_lines = []

timestamp = datetime.now().strftime("%d/%m/%Y %H:%M:%S")

print("\n========== MISSION 3 TEST SUITE ==========\n")

report_lines.append("MISSION 3 - OFFLINE VALIDATION REPORT")
report_lines.append("=" * 50)
report_lines.append(f"Execution date: {timestamp}")
report_lines.append("")

for test in TESTS:
    print(f"\nRunning: {test}")
    print("-" * 50)

    command = [
        sys.executable,
        str(TEST_DIR / test)
    ]

    if test == "validate_m3.py":
        command.append(str(SOURCE))

    result = subprocess.run(
        command,
        cwd=ROOT,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        env={
            **os.environ,
            "PYTHONIOENCODING": "utf-8"
        }
    )

    print(result.stdout)

    if result.stderr:
        print("ERROR OUTPUT:")
        print(result.stderr)

    passed = result.returncode == 0
    status = "PASS" if passed else "FAIL"

    results.append((test, passed))

    # Retrieve individual edge-case results.
    if test == "test_m3_edge_cases.py":
        for line in result.stdout.splitlines():
            match = re.match(
                r"^(PASS|FAIL)\s+\|\s+(test_\w+)\s*$",
                line.strip()
            )

            if match:
                case_status, case_name = match.groups()
                edge_case_results[case_name] = case_status

    print(f"RESULT: {status}")

    report_lines.append(f"TEST: {test}")
    report_lines.append(f"RESULT: {status}")
    report_lines.append("-" * 50)
    report_lines.append(result.stdout)

    if result.stderr:
        report_lines.append("ERROR OUTPUT:")
        report_lines.append(result.stderr)

    report_lines.append("")


passed_count = sum(passed for _, passed in results)
total = len(results)

print("\n========== FINAL TEST REPORT ==========")

report_lines.append("FINAL TEST REPORT")
report_lines.append("=" * 50)

for test, passed in results:
    status = "PASS" if passed else "FAIL"
    print(f"{status} | {test}")
    report_lines.append(f"{status} | {test}")

print(f"\nTOTAL: {passed_count}/{total} tests passed")

report_lines.append("")
report_lines.append(f"TOTAL: {passed_count}/{total} tests passed")

if passed_count == total:
    final_status = "SUCCESS"
    print("MISSION 3 OFFLINE VALIDATION: SUCCESS")
else:
    final_status = "FAILURE"
    print("MISSION 3 OFFLINE VALIDATION: FAILURE")

report_lines.append(f"MISSION 3 OFFLINE VALIDATION: {final_status}")

# Create evidence directory if necessary.
EVIDENCE_DIR.mkdir(parents=True, exist_ok=True)

# Save the text report.
REPORT.write_text(
    "\n".join(report_lines),
    encoding="utf-8"
)

print(f"\nReport saved to: {REPORT}")


# Generate the edge-case visual evidence.
try:
    fig, ax = plt.subplots(figsize=(11, 6))
    ax.axis("off")

    all_edge_cases_passed = all(
        edge_case_results.get(name) == "PASS"
        for name, _ in EDGE_CASES
    )

    overall_status = (
        "ALL 6 EDGE CASES PASSED"
        if all_edge_cases_passed
        else "EDGE CASE VALIDATION INCOMPLETE OR FAILED"
    )

    ax.text(
        0.5, 0.94,
        "MISSION 3 - EDGE CASE VALIDATION",
        ha="center",
        va="center",
        fontsize=17,
        fontweight="bold",
        transform=ax.transAxes
    )

    ax.text(
        0.5, 0.86,
        overall_status,
        ha="center",
        va="center",
        fontsize=12,
        fontweight="bold",
        color="green" if all_edge_cases_passed else "red",
        transform=ax.transAxes
    )

    table_data = []

    for case_name, description in EDGE_CASES:
        status = edge_case_results.get(case_name, "NOT REPORTED")
        table_data.append([description, status])

    table = ax.table(
        cellText=table_data,
        colLabels=["TEST SCENARIO", "RESULT"],
        cellLoc="left",
        colLoc="left",
        colWidths=[0.75, 0.25],
        bbox=[0.08, 0.18, 0.84, 0.60]
    )

    table.auto_set_font_size(False)
    table.set_fontsize(11)

    for (row, col), cell in table.get_celld().items():
        if row == 0:
            cell.set_text_props(
                color="white",
                weight="bold"
            )
            cell.set_facecolor("#263746")
        elif col == 1:
            status = table_data[row - 1][1]

            if status == "PASS":
                cell.set_text_props(
                    color="green",
                    weight="bold"
                )
            elif status == "FAIL":
                cell.set_text_props(
                    color="red",
                    weight="bold"
                )
            else:
                cell.set_text_props(
                    color="gray",
                    weight="bold"
                )

    fig.text(
        0.5, 0.07,
        f"Generated automatically | {timestamp} | Offline simulation",
        ha="center",
        fontsize=9
    )

    plt.savefig(
        EDGE_CASE_IMAGE,
        dpi=180,
        bbox_inches="tight"
    )

    plt.close(fig)

    print(f"Edge-case image saved to: {EDGE_CASE_IMAGE}")

except Exception as error:
    print(f"WARNING: Could not generate edge-case image: {error}")

sys.exit(0 if passed_count == total else 1)
