import os

Import("env")

vehicle = os.environ.get("PB600_BUILD_VEHICLE")
if vehicle:
    if (os.path.basename(vehicle) != vehicle or
            any(char in vehicle for char in '"/\\\r\n') or
            not vehicle.endswith(".h")):
        raise ValueError("PB600_BUILD_VEHICLE must be a vehicle header filename")
    vehicle_path = os.path.join(env.subst("$PROJECT_SRC_DIR"), "vehicles", vehicle)
    if not os.path.isfile(vehicle_path):
        raise ValueError("Vehicle header does not exist: " + vehicle)

    build_dir = env.subst("$BUILD_DIR")
    os.makedirs(build_dir, exist_ok=True)
    override_path = os.path.join(build_dir, "pb600_vehicle_override.h")
    contents = '#include "vehicles/{}"\n'.format(vehicle)
    existing = None
    if os.path.isfile(override_path):
        with open(override_path, encoding="utf-8") as override:
            existing = override.read()
    if existing != contents:
        with open(override_path, "w", encoding="utf-8", newline="\n") as override:
            override.write(contents)
    env.Append(CPPPATH=[build_dir], CPPDEFINES=["PB600_BUILD_VEHICLE"])
