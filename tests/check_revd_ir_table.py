"""Keep the portable Arduino sketches in sync with the saved J5 calibration."""
import csv
import re
from pathlib import Path

revd = Path(__file__).resolve().parents[1] / "firmware" / "revd"
with (revd / "ir_thresholds.csv").open(encoding="utf-8", newline="") as table:
    rows = list(csv.DictReader(table))
assert [r["sensor"] for r in rows] == ["S1", "S2", "S3", "S4"]
assert [int(r["j5_pin"]) for r in rows] == [4, 5, 7, 8]

def numbers(source, pattern):
    match = re.search(pattern + r"\s*=\s*\{([^}]+)\}", source)
    assert match, pattern
    return [int(v.strip()) for v in match.group(1).split(",")]

for name in ("RevD_IR_5s", "RevD_IR_Calibration"):
    header = (revd / name / "line_reading.h").read_text(encoding="utf-8")
    sensors = (revd / name / "sensors.cpp").read_text(encoding="utf-8")
    for source, pattern, column in (
        (header, r"thresholds\[count\]", "threshold_adc"),
        (header, r"positionsMm\[count\]", "offset_mm"),
        (sensors, r"channels\[\]", "mux_channel"),
    ):
        assert numbers(source, pattern) == [int(r[column]) for r in rows], (name, column)
print("RevD J5 table matches both sketches.")
