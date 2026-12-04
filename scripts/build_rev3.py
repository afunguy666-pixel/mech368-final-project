"""Build both RevD sketches and package the application images for USB upload."""
import argparse
import hashlib
import os
from pathlib import Path
import subprocess
import zipfile

ROOT = Path(__file__).resolve().parents[1]
SKETCHES = ROOT / "firmware" / "revd"
BUILD = ROOT / "build" / "rev3"
FQBN = "arduino:mbed_nano:nano33ble"
BOARDS = ("CarMain", "Remote")

INSTRUCTIONS = r"""Rev3 chassis, RevD PCB, two Arduino Nano 33 BLE Sense Rev2 boards

These application images are for the RevD multiplexer and motor latch wiring.
Compare geometry.json with the assembled car. Its STEP references point to
hardware/vehicle/rev3 in the repository. The firmware settings are under
source/CarMain in config.h and navigation.h.
Keep the wheels clear and disconnect motor power during upload. Read the
included REV3.zh-CN.md commissioning guide before enabling motion. Simulation
cannot establish the polarity, trigger distance or stopping time on your car.

Install Arduino Mbed OS Nano Boards 4.6.0 in Arduino IDE or Arduino CLI.
Extract the whole archive. Close serial monitors. Connect one Nano at a time
by USB. Identify its current port in Arduino IDE or with arduino-cli board list.
Replace both example ports below with the actual ports, even if they coincide.

Windows PowerShell, from the extracted directory
  .\upload_rev3.ps1 -Board CarMain -Port COM5
  .\upload_rev3.ps1 -Board Remote  -Port COM7

The script checks the chosen image against SHA256SUMS before upload. Pass
-Cli 'C:\path\to\arduino-cli.exe' if the CLI is installed elsewhere.

Alternatively use Arduino CLI directly, substituting the actual serial ports
  arduino-cli upload -b arduino:mbed_nano:nano33ble -p COM5 -i CarMain.ino.bin
  arduino-cli upload -b arduino:mbed_nano:nano33ble -p COM7 -i Remote.ino.bin

CarMain goes on the vehicle. Remote goes on the tilt handset. These .bin
files exclude the bootloader. No extra libraries are needed to upload them.
To edit and recompile, open the corresponding .ino under source/ and install
ArduinoBLE 2.1.1, Arduino_SpiNINA 0.0.2, Arduino_APDS9960 1.0.4 and
Arduino_BMI270_BMM150 1.2.4. Recheck all calibration after changing settings.
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cli", default="arduino-cli")
    args = parser.parse_args()
    files = {"UPLOAD.txt": INSTRUCTIONS.encode(),
             "geometry.json": (ROOT / "hardware/vehicle/rev3/geometry.json").read_bytes(),
             "upload_rev3.ps1": (ROOT / "scripts/upload_rev3.ps1").read_bytes()}
    version = subprocess.check_output([args.cli, "version"], text=True).strip()
    revision = os.environ.get("GITHUB_SHA", "local build (see source/)")
    files["BUILD.txt"] = f"{revision}\n{FQBN}\n{version}\n".encode()
    sources = {p: p.read_bytes() for board in BOARDS for p in (SKETCHES / board).iterdir()
               if p.suffix.lower() in (".ino", ".cpp", ".c", ".h", ".hpp")}
    for board in BOARDS:
        sketch = SKETCHES / board
        target = BUILD / "arduino" / board
        subprocess.run([args.cli, "compile", "--fqbn", FQBN, "--build-path",
                        str(target), str(sketch)], check=True)
        image = board + ".ino.bin"
        files[image] = (target / image).read_bytes()
        if not files[image]:
            raise SystemExit(f"Empty image: {image}")
    for path, data in sources.items():
        if path.read_bytes() != data:
            raise SystemExit(f"{path} changed during compilation. Rebuild.")
        files["source/" + path.relative_to(SKETCHES).as_posix()] = data
    files["REV3.zh-CN.md"] = (SKETCHES / "REV3.zh-CN.md").read_bytes()
    files["SHA256SUMS"] = "".join(
        f"{hashlib.sha256(data).hexdigest()}  {name}\n"
        for name, data in sorted(files.items())).encode()
    output = BUILD / "firmware"
    if output.exists():
        unexpected = [p for p in output.rglob("*")
                      if p.is_file() and p.relative_to(output).as_posix() not in files]
        if unexpected:
            raise SystemExit(f"Move stale files out of {output} before rebuilding: {unexpected}")
    archive = BUILD / "rev3-firmware.zip"
    with zipfile.ZipFile(archive, "w", zipfile.ZIP_DEFLATED) as package:
        for name, data in sorted(files.items()):
            path = output / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(data)
            package.writestr(name, data)
    print(archive)


if __name__ == "__main__":
    main()
