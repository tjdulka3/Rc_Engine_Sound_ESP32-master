#!/usr/bin/env python3
"""Build separate OTA application images for the vehicle headers."""

import argparse
import csv
import os
from pathlib import Path
import shutil
import subprocess
import sys


ROOT = Path(__file__).resolve().parent.parent
VEHICLES = ROOT / "src" / "vehicles"
OUTPUT = ROOT / ".pio" / "vehicle-firmware"
BUILD = ROOT / ".pio" / "vehicle-build"


def ota_slot_size():
    with (ROOT / "ota_partitions.csv").open(encoding="utf-8", newline="") as partitions:
        rows = csv.reader(line for line in partitions if not line.lstrip().startswith("#"))
        sizes = [
            int(row[4].strip(), 0)
            for row in rows
            if len(row) >= 5 and row[1].strip() == "app" and row[2].strip() in ("ota_0", "ota_1")
        ]
    if len(sizes) != 2:
        raise ValueError("Expected two OTA application slots in ota_partitions.csv")
    return min(sizes)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--vehicle", action="append", metavar="HEADER",
        help="Build only this filename from src/vehicles (repeatable).",
    )
    parser.add_argument(
        "--platformio", metavar="PATH",
        help="PlatformIO executable (default: PATH or the PlatformIO home installation).",
    )
    args = parser.parse_args()

    available = {path.name: path for path in VEHICLES.glob("*.h") if path.name != "00_Master.h"}
    names = args.vehicle if args.vehicle else sorted(available, key=str.casefold)
    invalid = [name for name in names if name not in available]
    if invalid:
        parser.error("Unknown vehicle header(s): " + ", ".join(invalid))
    if not names:
        parser.error("No vehicle headers found")
    platformio = args.platformio or shutil.which("platformio")
    if not platformio:
        executable = "platformio.exe" if os.name == "nt" else "platformio"
        directory = "Scripts" if os.name == "nt" else "bin"
        platformio = str(Path.home() / ".platformio" / "penv" / directory / executable)
    if not shutil.which(platformio):
        parser.error("PlatformIO executable not found: " + platformio)

    max_size = ota_slot_size()
    OUTPUT.mkdir(parents=True, exist_ok=True)
    failures = []
    for name in names:
        destination = OUTPUT / ("pb600-firmware-" + Path(name).stem + ".bin")
        # A failed rebuild must not leave an old image that looks current.
        destination.unlink(missing_ok=True)
        env = os.environ.copy()
        env["PB600_BUILD_VEHICLE"] = name
        env["PLATFORMIO_BUILD_DIR"] = str(BUILD)
        print("\n=== Building {} ===".format(name), flush=True)
        result = subprocess.run(
            [platformio, "run", "-e", "esp32dev"],
            cwd=ROOT, env=env,
        )
        image = BUILD / "esp32dev" / "firmware.bin"
        if result.returncode or not image.is_file():
            failures.append(name)
            print("FAILED: " + name, file=sys.stderr, flush=True)
            continue
        if image.stat().st_size > max_size:
            failures.append(name)
            print("FAILED: {} image exceeds the OTA slot size of {} bytes".format(name, max_size),
                  file=sys.stderr, flush=True)
            continue
        shutil.copyfile(image, destination)
        print("Created {} ({} bytes)".format(destination, destination.stat().st_size), flush=True)

    if failures:
        print("\nFailed vehicle builds: " + ", ".join(failures), file=sys.stderr)
        return 1
    print("\nBuilt {} vehicle image(s) in {}".format(len(names), OUTPUT))
    return 0


if __name__ == "__main__":
    sys.exit(main())
