#!/usr/bin/env bash
# Re-run the line-following scenarios with a different line-sensor layout.
# Works on a copy of the tracked files under build/sweep/<name>, so the
# checkout is never modified.
#
#   bash scripts/sweep-line-spacing.sh NAME INNER_MM OUTER_MM [SIDE_TOL CENTRED_TOL]
#
# SIDE_TOL / CENTRED_TOL are LineNavigator::Config sideTolerance and
# centredTolerance in metres (defaults: the values in DirectLineTracker.cpp).
# Optional environment overrides for robustness runs:
#   SEEDS=10      seeds per scenario
#   SPOT=0.008    sensing-spot radius in metres (vehicle files use 0.004)
#   TAPE=0.045    tape width in metres in course.world (measured: 0.050)
#   SHIFT=0.003   move every line sensor sideways by this many metres
# Prints pass counts, the largest line offset while following and the finish time.
set -euo pipefail
cd "$(dirname "$0")/.."
[ $# -ge 3 ] || { sed -n '2,15p' "$0"; exit 2; }
name=$1; inner=$2; outer=$3; side=${4:-}; centred=${5:-}
repo=$(pwd)
dir="$repo/build/sweep/$name"
[ -e "$dir" ] && { echo "$dir already exists; pick another name or delete it" >&2; exit 1; }
mkdir -p "$dir"
git ls-files -z | xargs -0 cp --parents -t "$dir"
cd "$dir"

m() { python3 -c "print(f'{$1/1000:.4f}')"; }
fi=$(m "$inner"); fo=$(m "$outer")
for v in sim/vehicles/ir_tracker.vehicle sim/vehicles/ir_tracker_lm393.vehicle; do
  sed -i -E "s/y=-0\.030/y=-$fo/; s/y=-0\.010/y=-$fi/; s/y=0\.010 /y=$fi /; s/y=0\.030/y=$fo/" "$v"
  [ -n "${SPOT:-}" ] && sed -i -E "s/spot=0\.004/spot=$SPOT/" "$v"
done
src=libraries/Mech368Tracker/src/DirectLineTracker.cpp
sed -i -E "s/kLineY\[\] = \{[^}]*\}/kLineY[] = {-${fo}f, -${fi}f, ${fi}f, ${fo}f}/" "$src"
[ -n "$side" ] && sed -i -E "s/sideTolerance = [0-9.]+f/sideTolerance = ${side}f/" "$src"
[ -n "$centred" ] && sed -i -E "s/centredTolerance = [0-9.]+f/centredTolerance = ${centred}f/" "$src"
grep -q "kLineY\[\] = {-${fo}f" "$src" || { echo "could not rewrite kLineY in $src" >&2; exit 1; }
grep -q "y=$fo" sim/vehicles/ir_tracker.vehicle || { echo "could not rewrite the vehicle file" >&2; exit 1; }
[ -n "${TAPE:-}" ] && sed -i -E "s/^line 0\.05 /line $TAPE /" sim/worlds/course.world
if [ -n "${SHIFT:-}" ]; then
  python3 - "$SHIFT" <<'PY'
import re, sys
shift = float(sys.argv[1])
for path in ["sim/vehicles/ir_tracker.vehicle", "sim/vehicles/ir_tracker_lm393.vehicle"]:
    text = open(path).read()
    text = re.sub(r"(line_sensor .*? y=)(-?[0-9.]+)", lambda m: m.group(1) + f"{float(m.group(2)) + shift:.4f}", text)
    open(path, "w").write(text)
PY
fi

bash scripts/run-fw-sim.sh --seeds "${SEEDS:-10}" track_serpentine track_cones track_cones_lm393 \
  track_cones_on_line robot_track_cones > run.txt 2>&1 || true

python3 - "$name" <<'PY'
import glob, re, statistics, sys
run = open("run.txt").read()
res = re.findall(r"^(\w+): (\d+)/(\d+) seeds passed", run, re.M)
ok = sum(int(p) for _, p, _ in res); total = sum(int(n) for _, _, n in res)
offsets, times = [], []
for log in glob.glob("build/fwsim/*-seed*.log"):
    hit = re.search(r"end reached at (-?[\d.]+) s;.*max offset while following ([\d.]+) mm", open(log).read())
    if hit:
        t = float(hit.group(1))
        times.append(t if t > 0 else float("inf"))
        offsets.append(float(hit.group(2)))
print(f"{sys.argv[1]}: {ok}/{total} runs passed  " + " ".join(f"{k}={p}/{n}" for k, p, n in res))
if offsets:
    done = [t for t in times if t != float("inf")]
    print(f"  max offset while following: mean {statistics.mean(offsets):.1f} mm, worst {max(offsets):.1f} mm;"
          f" finish: mean {statistics.mean(done):.1f} s, worst {max(done):.1f} s;"
          f" {len(times) - len(done)} run(s) never reached the end")
PY
