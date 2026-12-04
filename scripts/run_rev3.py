"""Build the two production sketches against the host HAL and run Rev3 scenarios."""
import argparse
import csv
import os
from pathlib import Path
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
SIM = Path("sim/fwsim")
BUILD = Path("build") / os.environ.get("REV3_BUILD_NAME", "rev3")
OUT = BUILD / "reports"
WIN = os.name == "nt"
MSVC = WIN and not (os.environ.get("CXX") or shutil.which("g++"))
EXE = BUILD / ("fwsim.exe" if WIN else "fwsim")


def write_changed(path, text):
    if not path.exists() or path.read_text(encoding="utf8") != text:
        path.write_text(text, encoding="utf8")


def msvc_env():
    if shutil.which("cl"):
        return None
    vswhere = Path(os.environ["ProgramFiles(x86)"]) / "Microsoft Visual Studio/Installer/vswhere.exe"
    root = subprocess.check_output([vswhere, "-latest", "-products", "*", "-requires",
                                    "Microsoft.VisualStudio.Component.VC.Tools.x86.x64",
                                    "-property", "installationPath"], text=True).strip()
    vc = Path(root) / "VC/Auxiliary/Build/vcvars64.bat"
    if not vc.is_file():
        vc = next((Path(os.environ["ProgramFiles"]) / "Microsoft Visual Studio").glob(
            "*/*/VC/Auxiliary/Build/vcvars64.bat"))
    lines = subprocess.check_output(f'call "{vc}" >nul && set', shell=True).decode(errors="replace")
    env = dict(line.split("=", 1) for line in lines.splitlines() if "=" in line and not line.startswith("="))
    os.environ.update(env)
    return None


def build():
    # Give each board its own globals. Host Arduino and library declarations
    # remain in the global namespace, just as in the board build.
    includes = [SIM, SIM / "hostduino"]
    headers = [p for folder in includes for p in folder.glob("*.h")] + [Path("firmware/revd/CarMain/protocol.h")]
    units = [(p, headers) for p in [*SIM.glob("*.cpp"), *SIM.glob("scenarios/*.cpp")]]
    for name in ("CarMain", "Remote"):
        folder = Path("firmware/revd") / name
        for src in [folder / (name + ".ino"), *folder.glob("*.cpp")]:
            unit = BUILD / f"{name}_{src.stem}.cpp"
            code = ("#include <Arduino.h>\n#include <ArduinoBLE.h>\n#include <Arduino_APDS9960.h>\n"
                    "#include <Arduino_BMI270_BMM150.h>\n#include <mbed.h>\n#include <cmath>\n"
                    "#include <algorithm>\n#include \"Runtime.h\"\n"
                    f'namespace sketch_{name} {{\n#include "../../{src.as_posix()}"\n}}\n')
            if src.suffix == ".ino":
                code += (f'static fwsim::SketchRegistrar reg("revd/{name}", '
                         f'&sketch_{name}::setup, &sketch_{name}::loop);\n')
            write_changed(unit, code)
            units.append((unit, headers + [src, *folder.glob("*.h")]))
    env = msvc_env() if MSVC else None
    cc = ["cl", "/nologo", "/EHsc", "/std:c++17", "/utf-8", "/DNOMINMAX", "/O2"] if MSVC else [
        os.environ.get("CXX", "g++" if WIN else "c++"), "-std=c++17", "-O2", "-Wall"]
    flags = [("/I" if MSVC else "-I") + str(i) for i in includes]
    objects, dirty = [], False
    for src, deps in units:
        obj = BUILD / (src.stem + (".obj" if MSVC else ".o"))
        objects.append(str(obj))
        if obj.exists() and all(p.stat().st_mtime_ns <= obj.stat().st_mtime_ns
                                for p in [src, Path(__file__), *deps]):
            continue
        opts = ["/c", "/Fo" + str(obj)] if MSVC else ["-c", "-o", str(obj)]
        subprocess.run(cc + flags + opts + [str(src)], env=env, check=True)
        dirty = True
    if dirty or not EXE.exists() or any(Path(o).stat().st_mtime_ns > EXE.stat().st_mtime_ns for o in objects):
        subprocess.run(cc + objects + (["/Fe" + str(EXE)] if MSVC else ["-o", str(EXE)]), env=env, check=True)


def main():
    os.chdir(ROOT)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scenarios", nargs="*")
    parser.add_argument("--build-only", action="store_true")
    parser.add_argument("--seed", type=int, help="Run only this seed. By default the full suite uses 368 and 1–10. Named scenarios default to 368.")
    args = parser.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    build()
    if args.build_only:
        return 0
    names = args.scenarios or [s.split("\t")[0] for s in subprocess.check_output(
        [EXE, "--list"], text=True).splitlines()]
    seeds = [args.seed] if args.seed is not None else [None] if args.scenarios else [None, *range(1, 11)]
    columns = ("scenario seed result replay lap_s gates rejoined collisions cone_mm wall_mm "
               "follow_rms_mm follow_max_mm follow_samples finish_bar_mm watchdog_ms").split()
    failed = 0
    summary = OUT / ("selection.csv" if args.scenarios or args.seed is not None else "summary.csv")
    with summary.open("w", newline="", encoding="utf8") as stream:
        writer = csv.DictWriter(stream, columns)
        writer.writeheader()
        for seed in seeds:
            for name in names:
                opts = ["--seed", str(seed)] if seed is not None else []
                run = subprocess.run([EXE, "--out", OUT, "--quiet", *opts, name])
                stem = name if seed is None else f"{name}-seed{seed}"
                log = OUT / (stem + ".log")
                html = OUT / (stem + ".html")
                ok = run.returncode == 0 and log.is_file() and html.is_file()
                row = dict(scenario=name, seed=368 if seed is None else seed,
                           result="PASS" if ok else "FAIL", replay=html.name)
                if log.is_file() and run.returncode in (0, 1):
                    for line in log.read_text(encoding="utf8", errors="replace").splitlines():
                        if "] metrics: " in line:
                            row.update(field.split("=", 1) for field in line.split("] metrics: ")[1].split())
                if row.get("cone_mm") == "-1.00":
                    row["cone_mm"] = ""
                writer.writerow(row)
                stream.flush()
                failed += not ok
    print(f"{len(seeds) * len(names)} runs, {failed} failed. See {summary}")
    return int(failed > 0)


if __name__ == "__main__":
    sys.exit(main())
