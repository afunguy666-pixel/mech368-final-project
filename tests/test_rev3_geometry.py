"""Cross-check the Rev3 CAD manifest, firmware dimensions and simulated vehicle."""

import hashlib
import json
import math
from pathlib import Path
import re
import unittest
import zipfile


ROOT = Path(__file__).resolve().parents[1]
CAD = ROOT / "hardware/vehicle/rev3"
G = json.loads((CAD / "geometry.json").read_text(encoding="utf-8"))
VEHICLE = ROOT / "sim/vehicles/revd_tracker.vehicle"


class Rev3Geometry(unittest.TestCase):
    def test_assembly(self):
        assembly = G["assembly"]
        archive = CAD / assembly["archive"]
        self.assertEqual(hashlib.sha256(archive.read_bytes()).hexdigest(), assembly["sha256"])
        with zipfile.ZipFile(archive) as package:
            self.assertIsNone(package.testzip())
            self.assertTrue(package.read("Rev3.step").rstrip().endswith(b"END-ISO-10303-21;"))

    def test_step_sources(self):
        for part in G["parts"]:
            with self.subTest(part=part["file"]):
                raw = (CAD / part["file"]).read_bytes()
                self.assertEqual(hashlib.sha256(raw).hexdigest(), part["sha256"])
                self.assertTrue(raw.rstrip().endswith(b"END-ISO-10303-21;"))

    def test_mounting_offsets(self):
        plate = G["plate_cad_frame"]
        axle = plate["axle_center_xyz_mm"][0]
        self.assertAlmostEqual(axle, sum(plate["motor_hole_x_mm"]) / 2)
        line = plate["front_hole_x_mm"] - axle
        self.assertAlmostEqual(G["line"]["x_mm"], line)
        pitch = math.radians(G["drive"]["nose_down_deg"])
        c, s = math.cos(pitch), math.sin(pitch)
        radius = G["drive"]["wheel_diameter_mm"] / 2
        self.assertAlmostEqual(G["line"]["projected_x_mm"], (line - radius * s) / c, places=5)
        tip = line + 6.55 - 6.70 + 4.25
        self.assertAlmostEqual(G["obstacle"]["x_mm"], tip * c + 4.25 * s, places=3)
        self.assertAlmostEqual(G["drive"]["caster_mount_x_mm"], plate["caster_hole_x_mm"] - axle)
        length = plate["x_bounds_mm"][1] - plate["x_bounds_mm"][0]
        self.assertGreater(length, G["course_cylinder_diameter_mm"])
        self.assertFalse(G["plate_fits_upright"])

    def test_collision_envelope(self):
        disk = G["collision"]
        for name, (lo, hi, y) in disk["boxes_xmin_xmax_abs_y_mm"].items():
            with self.subTest(part=name):
                for x in (lo, hi):
                    radius = math.hypot(x - disk["offset_x_mm"], y)
                    self.assertLessEqual(radius, disk["radius_mm"])

    def test_firmware_drive(self):
        config = (ROOT / "firmware/revd/CarMain/config.h").read_text(encoding="utf-8-sig")
        for key in ("wheel_diameter_mm", "track_mm"):
            match = re.search(r"(?m)^\s*#define\s+" + key.upper() + r"\s+([0-9.]+)f?\b", config)
            self.assertIsNotNone(match, key)
            self.assertAlmostEqual(float(match.group(1)), G["drive"][key], delta=0.001)
        bar = re.search(r"(?m)^\s*#define\s+BAR_AHEAD_MM\s+([0-9.]+)f?\b", config)
        self.assertIsNotNone(bar)
        self.assertAlmostEqual(float(bar.group(1)), G["line"]["projected_x_mm"], delta=0.01)

    def test_simulator(self):
        rows = [s.split("#", 1)[0].split() for s in VEHICLE.read_text(encoding="utf-8-sig").splitlines()]
        drive, disk = G["drive"], G["collision"]
        self.assertEqual([float(r[1]) for r in rows if r and r[0] == "nose_down_deg"],
                         [drive["nose_down_deg"]])
        boxes = [[round(1000 * float(v), 6) for v in r[1:]]
                 for r in rows if r and r[0] == "body_box"]
        self.assertCountEqual(boxes, list(disk["boxes_xmin_xmax_abs_y_mm"].values()))
        for key, mm in {
            "track_width": drive["track_mm"],
            "wheel_radius": drive["wheel_diameter_mm"] / 2,
            "wheel_width": drive["wheel_width_mm"],
            "body_radius": disk["radius_mm"],
            "body_offset": disk["offset_x_mm"],
        }.items():
            values = [float(r[1]) for r in rows if r and r[0] == key]
            self.assertEqual(len(values), 1, key)
            self.assertAlmostEqual(values[0] * 1000, mm, msg=key)

        # y increases from right to left. Check channel identity as well as spacing.
        for kind, geometry, pins in (
            ("line_sensor", G["line"], ["MUX4", "MUX3", "MUX1", "MUX0"]),
            ("ir_reflect", G["obstacle"], ["MUX6", "MUX5"]),
        ):
            sensors = [dict(field.split("=", 1) for field in r[2:] if "=" in field)
                       for r in rows if r and r[0] == kind]
            self.assertCountEqual([s["pin"] for s in sensors], pins)
            self.assertEqual(len(geometry["y_mm"]), len(pins))
            for sensor in sensors:
                index = pins.index(sensor["pin"])
                self.assertAlmostEqual(float(sensor["x"]) * 1000, geometry["x_mm"])
                self.assertAlmostEqual(float(sensor["y"]) * 1000, geometry["y_mm"][index])
                if kind == "ir_reflect":
                    self.assertAlmostEqual(float(sensor["yaw_deg"]), geometry["yaw_deg"])


if __name__ == "__main__":
    unittest.main()
