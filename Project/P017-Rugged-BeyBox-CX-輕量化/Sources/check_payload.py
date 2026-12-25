"""Check whether a representative 40 mm gauge can lift through the closed lid."""
import json

import trimesh as tm
from build_assembly import OUT, make_parts

parts = make_parts()
gauge = tm.creation.cylinder(radius=20, height=20, sections=96)
samples = []
for x in (-48.91, 0, 48.91):
    obstruction = []
    for lift in range(0, 55, 2):
        payload = gauge.copy().apply_translation([x, 0, 14.36 + lift])
        for name in ("base", "insert", "lid"):
            overlap = tm.boolean.intersection([payload, parts[name]], engine="manifold")
            if len(overlap.faces) and abs(overlap.volume) > 0.05:
                obstruction.append({"part": name, "lift_mm": lift, "overlap_mm3": round(abs(overlap.volume), 3)})
    samples.append({"seat_x_mm": x, "interference": obstruction})
    print(samples[-1])
(OUT / "retention.json").write_text(json.dumps({
    "gauge_diameter_mm": 40, "gauge_height_mm": 20, "lid_angle_deg": 0,
    "sample_interval_mm": 2, "sample_range_mm": [0, 54], "seats": samples,
    "scope": "Illustrative gauge, not measured Beyblade geometry or a dynamic retention test.",
}, indent=2) + chr(10))
