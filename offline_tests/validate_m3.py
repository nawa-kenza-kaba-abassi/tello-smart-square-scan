import ast
import sys
from pathlib import Path

# Lire les constantes du fichier sans importer ni lancer l'application.
tree = ast.parse(Path(sys.argv[1]).read_text(encoding="utf-8-sig"))
names = {"SMART_SQUARE_WAYPOINTS", "SMART_SQUARE_SETTLE"}
config = {}
for node in tree.body:
    if isinstance(node, ast.Assign):
        for target in node.targets:
            if isinstance(target, ast.Name) and target.id in names:
                config[target.id] = ast.literal_eval(node.value)

directions = {
    "forward": (0, 1),
    "right": (1, 0),
    "back": (0, -1),
    "left": (-1, 0),
}

x = y = 0
scans = []

for wp in config["SMART_SQUARE_WAYPOINTS"]:
    dx, dy = directions[wp["leg_dir"]]
    x += dx * wp["leg_cm"]
    y += dy * wp["leg_cm"]

    if wp["scan"]:
        if wp["scan_deg"] != wp["return_deg"]:
            raise SystemExit(f"FAIL: heading is not restored at {wp['name']}")

        delay = wp.get("settle_s", config["SMART_SQUARE_SETTLE"])
        scans.append((wp["name"], delay))
        print(f"{wp['name']}: {delay:.1f} s")

expected = [("POINT A", 2.5), ("POINT B", 1.5), ("POINT B (2nd scan)", 1.5)]
if scans != expected:
    raise SystemExit(f"FAIL: unexpected scan sequence or delays: {scans}")
if (x, y) != (0, 0):
    raise SystemExit(f"FAIL: route ends at ({x}, {y}) cm")

print("PASS: expected scan delays and return to START (0, 0) cm")