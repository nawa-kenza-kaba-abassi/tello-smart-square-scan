import ast
from pathlib import Path
from types import SimpleNamespace

source = Path("source/tello_gui_STARTER_d.py")
tree = ast.parse(source.read_text(encoding="utf-8-sig"), filename=str(source))
mission_function = next(
    node for node in tree.body
    if isinstance(node, ast.FunctionDef)
    and node.name == "make_smart_square_mission"
)
waypoints = next(
    ast.literal_eval(node.value)
    for node in tree.body
    if isinstance(node, ast.Assign)
    and any(
        isinstance(target, ast.Name) and target.id == "SMART_SQUARE_WAYPOINTS"
        for target in node.targets
    )
)

commands = []
scans = []
summaries = []


class FakeDrone:
    abort = False

    def send(self, command, delay=0):
        commands.append(command)
        if command == "ccw 90":
            self.abort = True


def record_scan(name, direction):
    scans.append((name, direction))
    return {}


panel = SimpleNamespace(
    after=lambda delay, callback: callback(),
    clear_scan_results=lambda: None,
    scan_at_waypoint=record_scan,
    show_scan_summary=lambda results, aborted: summaries.append((results, aborted)),
)

namespace = {
    "SMART_SQUARE_WAYPOINTS": waypoints,
    "SMART_SQUARE_SPEED": 30,
    "SMART_SQUARE_SETTLE": 1.5,
    "_diag_waypoint": lambda name: None,
    "time": SimpleNamespace(sleep=lambda seconds: None),
}
# Charger uniquement la fonction de mission, sans démarrer l'application.
module = ast.Module(body=[mission_function], type_ignores=[])
exec(compile(module, str(source), "exec"), namespace)
namespace["make_smart_square_mission"](panel)(FakeDrone())

print("Simulated commands:", " -> ".join(commands))
assert commands == ["speed 30", "takeoff", "forward 60", "ccw 90"], commands
assert scans == [], f"Unexpected scans: {scans}"
assert summaries == [([], True)], f"Unexpected summary: {summaries}"
print("PASS: rotation refused at A, mission aborted before scan or travel to B")