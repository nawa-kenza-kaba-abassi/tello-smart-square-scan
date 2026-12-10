
import ast
import sys
import time
from pathlib import Path
from types import SimpleNamespace

from mock_tello import MockTello


SOURCE = (
    Path(__file__).resolve().parents[2]
    / "source"
    / "tello_gui_STARTER_d.py"
)

tree = ast.parse(
    SOURCE.read_text(encoding="utf-8-sig"),
    filename=str(SOURCE)
)

# Extract the real mission configuration.
config_names = {
    "SMART_SQUARE_WAYPOINTS",
    "SMART_SQUARE_SPEED",
    "SMART_SQUARE_SETTLE",
}

config_nodes = []
config = {}

for node in tree.body:
    if isinstance(node, ast.Assign):
        for target in node.targets:
            if isinstance(target, ast.Name) and target.id in config_names:
                config[target.id] = ast.literal_eval(node.value)
                config_nodes.append(node)

mission_function = next(
    node for node in tree.body
    if isinstance(node, ast.FunctionDef)
    and node.name == "make_smart_square_mission"
)

# Create the real MockTello.
drone = MockTello()

scans = []
delays = []
summaries = []


def record_scan(name, direction):
    drone.mark_event(name)
    scans.append((name, direction, drone.x, drone.y))
    return {
        "waypoint": name,
        "direction": direction
    }


panel = SimpleNamespace(
    after=lambda delay, callback: callback(),
    clear_scan_results=lambda: None,
    scan_at_waypoint=record_scan,
    show_scan_summary=lambda results, aborted: summaries.append(
        (list(results), aborted)
    )
)

namespace = {
    **config,
    "_diag_waypoint": lambda name: None,
    "time": SimpleNamespace(sleep=delays.append),
}

# Compile the extracted real mission function.
module = ast.Module(
    body=config_nodes + [mission_function],
    type_ignores=[]
)

exec(compile(module, str(SOURCE), "exec"), namespace)

mission = namespace["make_smart_square_mission"](panel)

print("\n===== RUNNING REAL MISSION WITH MOCK =====")
mission(drone)

# Expected observation positions.
expected_scans = [
    ("POINT A", "left", 0.0, 60.0),
    ("POINT B", "right", 60.0, 60.0),
    ("POINT C", "right", 60.0, 0.0),
]

expected_commands = [
    f"speed {config['SMART_SQUARE_SPEED']}",
    "takeoff",
    "forward 60",
    "ccw 90",
    "cw 90",
    "right 60",
    "cw 90",
    "ccw 90",
    "back 60",
    "cw 90",
    "ccw 90",
    "left 60",
    "land",
]

print("\n===== VALIDATION =====")

assert scans == expected_scans, (
    f"Incorrect scan positions: {scans}"
)
print("PASS: observations at A, B and C")

assert delays == [2.5, 1.5, 1.5], (
    f"Incorrect scan delays: {delays}"
)
print("PASS: observation delays")

assert drone.commands == expected_commands, (
    f"Unexpected commands: {drone.commands}"
)
print("PASS: command sequence and scan rotations")

assert abs(drone.x) < 0.01 and abs(drone.y) < 0.01
print("PASS: final position is START (0, 0)")

assert abs(drone.heading) < 0.01
print("PASS: final heading is 0 degrees")

assert not drone.flying
print("PASS: drone landed")

assert not drone.abort
print("PASS: no mission abort")

assert len(drone.events) == 3
print("PASS: three scan events recorded")

assert len(summaries) == 1 and summaries[0][1] is False
print("PASS: mission summary reports successful completion")

print("\nALL MISSION TESTS PASSED")
drone.show_summary()
