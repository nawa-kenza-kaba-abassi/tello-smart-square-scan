import ast
import sys
from pathlib import Path
import matplotlib.pyplot as plt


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
positions = [(0, 0)]
scans = []
scan_labels = []

for wp in config["SMART_SQUARE_WAYPOINTS"]:
    dx, dy = directions[wp["leg_dir"]]
    x += dx * wp["leg_cm"]
    y += dy * wp["leg_cm"]
    positions.append((x, y))

    if wp["scan"]:
        if wp["scan_deg"] != wp["return_deg"]:
            raise SystemExit(f"FAIL: heading is not restored at {wp['name']}")

        delay = wp.get("settle_s", config["SMART_SQUARE_SETTLE"])
        scan_labels.append(
        (x, y, f"{wp['name']}\nScan {wp['scan']} · {delay:.1f} s")
        )
        scans.append((wp["name"], delay))
        print(f"{wp['name']}: {delay:.1f} s")

expected = expected = [("POINT A", 2.5), ("POINT B", 1.5), ("POINT C", 1.5)]
if scans != expected:
    raise SystemExit(f"FAIL: unexpected scan sequence or delays: {scans}")
if (x, y) != (0, 0):
    raise SystemExit(f"FAIL: route ends at ({x}, {y}) cm")

print("PASS: expected scan delays and return to START (0, 0) cm")

fig, ax = plt.subplots(figsize=(7, 6))

for start, end in zip(positions, positions[1:]):
    ax.annotate(
        "", xy=end, xytext=start,
        arrowprops={"arrowstyle": "->", "color": "#4C7262", "lw": 2},
    )

xs, ys = zip(*positions)
ax.scatter(xs, ys, color="#304A43")
ax.annotate("START / END", (0, 0), xytext=(8, -18),
            textcoords="offset points")

for x, y, label in scan_labels:
    ax.annotate(label, (x, y), xytext=(8, 8),
                textcoords="offset points")

ax.set(title="M3 · Planned route (offline)", xlabel="X (cm)", ylabel="Y (cm)")
ax.set_aspect("equal")
ax.margins(0.30)
ax.grid(alpha=0.25)

output = Path("evidence/mission03/M3_planned_route_final_result.png")
output.parent.mkdir(parents=True, exist_ok=True)
fig.savefig(output, dpi=180, bbox_inches="tight")
plt.close(fig)
print(f"Route diagram saved to {output}")