"""Advanced Mission 10 - offline, no-drone log analysis."""

import csv
from pathlib import Path


def count_no_valid_imu(commands_csv: str | Path) -> dict:
    """Find explicit 'No valid imu' replies in a copied Diagnosis CSV.

    This is a passive log investigation. It does not identify the root cause.
    """

    path = Path(commands_csv)

    result = {
        "count": 0,
        "timestamps": [],
        "commands": [],
        "events": [],
        "rows_scanned": 0,
        "root_cause_status": "UNRESOLVED",
        "error": None,
    }

    if not path.is_file():
        result["error"] = f"File not found: {path}"
        return result

    try:
        try:
            file = path.open("r", newline="", encoding="utf-8-sig")
            reader = csv.DictReader(file)
            rows = list(reader)
            file.close()
        except UnicodeDecodeError:
            with path.open("r", newline="", encoding="cp1252") as file:
                reader = csv.DictReader(file)
                rows = list(reader)

    except OSError as exc:
        result["error"] = f"Cannot read file: {exc}"
        return result

    if not reader.fieldnames:
        result["error"] = "CSV has no header."
        return result

    columns = {
        name.strip().lower(): name
        for name in reader.fieldnames
        if name
    }

    if "response" not in columns:
        result["error"] = "Required column 'response' is missing."
        return result

    response_column = columns["response"]
    command_column = columns.get("command")
    time_column = (
        columns.get("wall_time")
        or columns.get("timestamp")
        or columns.get("time")
    )

    result["rows_scanned"] = len(rows)

    for row in rows:
        response = (row.get(response_column) or "").strip()

        if "no valid imu" not in response.lower():
            continue

        timestamp = (
            (row.get(time_column) or "").strip()
            if time_column else ""
        )
        command = (
            (row.get(command_column) or "").strip()
            if command_column else ""
        )

        event = {
            "timestamp": timestamp,
            "command": command,
            "response": response,
        }

        result["events"].append(event)
        result["timestamps"].append(timestamp)
        result["commands"].append(command)

    result["count"] = len(result["events"])

    return result