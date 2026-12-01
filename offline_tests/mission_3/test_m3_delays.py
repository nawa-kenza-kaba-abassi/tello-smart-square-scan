import ast
from pathlib import Path
from types import SimpleNamespace


SOURCE = (
    Path(__file__).resolve().parents[2]
    / "source"
    / "tello_gui_STARTER_d.py"
)

tree = ast.parse(SOURCE.read_text(encoding="utf-8-sig"), filename=str(SOURCE))

# Read the mission configuration without importing the GUI.
config_names = {
    "SMART_SQUARE_WAYPOINTS",
    "SMART_SQUARE_SPEED",
    "SMART_SQUARE_SETTLE",
}
config = {}

for node in tree.body:
    if isinstance(node, ast.Assign):
        for target in node.targets:
            if isinstance(target, ast.Name) and target.id in config_names:
                config[target.id] = ast.literal_eval(node.value)

mission_function = next(
    node for node in tree.body
    if isinstance(node, ast.FunctionDef)
    and node.name == "make_smart_square_mission"
)

delays = []
scans = []
summaries = []


class FakeDrone:
    abort = False

    def send(self, command, delay=0):
        # Simulate accepting the command.
        pass


def record_scan(name, direction):
    assert len(delays) == len(scans) + 1, f"Expected one wait before {name}"
    scans.append((name, direction, delays[-1]))
    return {}


panel = SimpleNamespace(
    after=lambda delay, callback: callback(),
    clear_scan_results=lambda: None,
    scan_at_waypoint=record_scan,
    show_scan_summary=lambda results, aborted: summaries.append(
        (list(results), aborted)
    ),
)

namespace = {
    **config,
    "_diag_waypoint": lambda name: None,
    "time": SimpleNamespace(sleep=delays.append),
}

# Load only the mission function, then run it with the fake drone.
module = ast.Module(body=[mission_function], type_ignores=[])
exec(compile(module, str(SOURCE), "exec"), namespace)
mission = namespace["make_smart_square_mission"](panel)
mission(FakeDrone())

expected_scans = [
    ("POINT A", "left", 2.5),
    ("POINT B", "right", 1.5),
    ("POINT C", "right", 1.5),
]

for name, direction, delay in scans:
    print(f"{name}: scan {direction} | wait {delay:.1f} s")

assert delays == [2.5, 1.5, 1.5], f"Unexpected delays: {delays}"
assert scans == expected_scans, f"Unexpected scans: {scans}"
assert summaries == [([{}, {}, {}], False)], f"Unexpected summary: {summaries}"

print("PASS: correct delays and directions at A, B and C in simulation")