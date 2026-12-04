# MECH 368 Rev3 navigation on RevD

Use **firmware/revd/CarMain** on the car and **firmware/revd/Remote** on the handset. Both boards are Nano 33 BLE Sense Rev2. All six optical pairs use an LTE-4206 emitter and an LTR-4206 receiver. The robot runs locally with a live BLE handset. GitHub Actions runs the same sketches against simulated hardware and builds USB images.

* [上车、标定与参数](firmware/revd/REV3.zh-CN.md) · [Board wiring and manual drive](firmware/revd/README.md)
* [December 4 assembly, STEP and dimensions](hardware/vehicle/rev3/README.md) · [Machine-readable geometry](hardware/vehicle/rev3/geometry.json)
* [Navigation logic](firmware/revd/CarMain/navigation.h) · [Parameters](firmware/revd/CarMain/config.h) · [Vehicle model](sim/vehicles/revd_tracker.vehicle)

**Fit warning.** The estimated 164.28 mm length exceeds the course's 150 mm upright cylinder. The assembly models one wheel. Confirm the mirrored track, loaded geometry and sensor response before driving.

## Reproduce the checks

Run these commands at the repository root with Python 3 and a C++17 compiler.

```sh
python3 tests/test_rev3_geometry.py
python3 scripts/run_rev3.py
python3 scripts/run_rev3.py --seed 368 revd_track_cones
```

The simulator uses the project field from Figure 6 with measured 50 mm tape, estimated map scale and 80 mm radius cones. It runs the actual car and handset sketches with simulated BLE, multiplexed ADC readings, wheel feedback and IMU samples. The field map is available only to the simulator. Course progress uses ordered axle gates, including the bypass onto the next leg when the middle connector is blocked. Straight tracking errors measure the forward sensor bar in Follow mode away from vertices. They exclude intentional departures during turns and detours. Clearance uses the rotated footprint. Timing ends at the disarm command. These checks cannot certify physical stopping time, optical range or course fit.

Open `build/rev3/reports/summary.csv` after the full suite and `revd_track_cones.html` in the same directory for the default replay. In Actions, select the run for the desired commit and download its simulation and firmware artifacts. The firmware artifact includes both binaries, source, checksums, upload instructions and the Chinese commissioning guide. For local builds install the versions in [CI](.github/workflows/ci.yml) and run `python3 scripts/build_rev3.py`.

## Historical starter sketches

The original top-level `firmware/robot` and `firmware/remote` sketches remain for their original tests. The following notes describe that starter only.

### MECH 368 mobile robot starter

Local starter for two Arduino Nano 33 BLE Sense Rev2 boards: one on the robot,
one in the handheld remote. The only working project logic here is a pure C++
motion-permission state machine. Both sketches are compile-only scaffolds:
they have no pin assignments, sensor reads, BLE traffic, or motor outputs.
This is not a working robot, a demonstrated safety system, or a submission-ready project.

| Path | Purpose |
| --- | --- |
| [Vehicle assembly (SolidWorks 2025 ZIP)](hardware/vehicle/MECH368-vehicle-SolidWorks.zip) | Extract the entire archive and open `寻线小车装配体.SLDASM`. The assembly uses the plain line sensor bracket. The optional bracket in `Variants/` has a small engraved **1** beside the LTR-4206 receiver row. |
| `firmware/robot/` | Robot sketch; integration point for BLE, local recovery, and motor gating |
| `firmware/remote/` | Remote sketch; integration point for pose estimation, BLE, and the E-stop request |
| `libraries/Mech368Safety/` | Portable state machine shared with the host test |
| `tests/` | Deterministic host assertions for watchdog and E-stop behavior |
| `.github/workflows/ci.yml` | Independent host-test and board-compile jobs; no uploads to boards |

## Run locally

On Linux/macOS, or in a Windows Bash environment with the tools on PATH:

```sh
bash scripts/test-host.sh

# Requires Arduino CLI 1.3.1 on PATH (same toolchain CI uses).
arduino-cli core update-index
arduino-cli core install arduino:mbed_nano@4.4.1
bash scripts/compile-firmware.sh
```

The host test requires a C++11 compiler; set `CXX` if necessary. Compile only:
neither script flashes hardware. Arduino's [Rev2 manual](https://docs.arduino.cc/tutorials/nano-33-ble-sense-rev2/cheat-sheet/)
identifies the Mbed OS Nano package. The build target is `arduino:mbed_nano:nano33ble`.

## Implement and verify on the bench

1. **BLE and pose steering.** Verify the two actual boards and confirm which
   endpoint advertises. Implement bounded, nonblocking BLE processing. Map
   calibrated remote roll and pitch to linear and angular velocity. Define
   command units, bounds, packet format and sequence/session handling. Validate
   type, size, version, bounds, and freshness before refreshing the watchdog;
   cached, malformed, duplicated or stale packets must not extend it. Treat
   reported disconnects immediately, and implement the required link-loss LED on
   each device (including detection of a stale peer on the remote).
2. **Motor inhibition and timing.** The state machine expires at 450 ms after
   the last new valid motion packet, leaving 50 ms for scheduling and output
   latency. That is not a hardware timing claim. With motors electrically
   isolated first, capture the last accepted packet and verified zero/disable
   output and demonstrate an end-to-end delay no longer than 500 ms under
   worst observed polling load. Test no packets at startup, packet silence,
   invalid traffic, abrupt disconnect and reconnect. Confirm actual motor
   driver polarity, disable behavior and electrical defaults before connecting
   motor power. All drive modes must share the same output gate.
3. **Emergency stop.** Show that a valid remote E-stop takes precedence over
   motion and a simultaneous recovery gesture, stays latched across a
   disconnect, and ignores further drive commands. Generate a new local
   APDS-9960 gesture event to clear the latch; confirm motion is still blocked
   until another good command arrives after recovery. The latch here is
   RAM-only. Verify startup/reset leaves physical outputs disabled; define
   a deliberate re-arm strategy before allowing motors to operate after reset.
4. **Remaining course hardware.** Verify the well-marked low-battery
   indicator and its threshold on your pack. Characterize wheel direction
   and encoder scaling, validate differential steering, and then test IR
   track following, obstacle avoidance, IMU/odometry pose tracking, and mapping
   against the course handout. Start motor tests with wheels clear of the
   bench and a safe independent means to cut power. Log measurements and
   observed behavior rather than treating compilation as acceptance.
