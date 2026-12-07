import re
from pathlib import Path

from SCons.Script import COMMAND_LINE_TARGETS

Import("env")

build_targets = {"buildprog", "upload", "program", "size", "checkprogsize", "__debug", "__test"}
targets = set(COMMAND_LINE_TARGETS)
if (not env.IsCleanTarget() and not env.IsIntegrationDump()
        and "nobuild" not in targets and (not targets or targets & build_targets)):
    source = Path(env.subst("$PROJECT_SRC_DIR")) / "src.ino"
    contents = source.read_bytes()
    pattern = re.compile(
        rb'^([ \t]*char[ \t]+codeVersion[ \t]*\[[ \t]*\][ \t]*=[ \t]*")'
        rb'([0-9]+\.[0-9]+\.)([0-9]+)("[ \t]*;)',
        re.MULTILINE,
    )
    matches = list(pattern.finditer(contents))
    if len(matches) != 1:
        raise ValueError("Expected exactly one numeric major.minor.patch codeVersion in " + str(source))
    match = matches[0]
    patch = str(int(match.group(3)) + 1).zfill(len(match.group(3))).encode("ascii")
    updated = contents[:match.start(3)] + patch + contents[match.end(3):]
    source.write_bytes(updated)
    print("Firmware version: " + (match.group(2) + patch).decode("ascii"))
