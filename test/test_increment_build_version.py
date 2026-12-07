import contextlib
import io
from pathlib import Path
import runpy
import sys
import tempfile
import types
import unittest
from unittest.mock import patch


SCRIPT = Path(__file__).resolve().parents[1] / "tools" / "increment_build_version.py"


class Environment:
    def __init__(self, source_dir, clean=False, integration=False):
        self.source_dir = source_dir
        self.clean = clean
        self.integration = integration

    def subst(self, value):
        assert value == "$PROJECT_SRC_DIR"
        return str(self.source_dir)

    def IsCleanTarget(self):
        return self.clean

    def IsIntegrationDump(self):
        return self.integration


class IncrementBuildVersionTests(unittest.TestCase):
    def run_script(self, source, targets=(), clean=False, integration=False):
        script_module = types.ModuleType("SCons.Script")
        script_module.COMMAND_LINE_TARGETS = list(targets)
        modules = {"SCons": types.ModuleType("SCons"), "SCons.Script": script_module}
        env = Environment(source.parent, clean, integration)
        with patch.dict(sys.modules, modules), contextlib.redirect_stdout(io.StringIO()):
            runpy.run_path(str(SCRIPT), init_globals={"Import": lambda _: None, "env": env})

    def test_increments_and_preserves_surrounding_bytes(self):
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "src.ino"
            source.write_bytes(b'char codeVersion[] = "10.02.09"; // version\r\nother\r\n')
            self.run_script(source)
            self.assertEqual(source.read_bytes(), b'char codeVersion[] = "10.02.10"; // version\r\nother\r\n')
            self.run_script(source, ("upload",))
            self.assertIn(b'"10.02.11"', source.read_bytes())
            source.write_bytes(b'char codeVersion[] = "10.2.99";\n')
            self.run_script(source)
            self.assertIn(b'"10.2.100"', source.read_bytes())

    def test_non_build_targets_do_not_change_version(self):
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "src.ino"
            contents = b'char codeVersion[] = "10.2.01";\n'
            source.write_bytes(contents)
            for targets, clean, integration in [
                ((), True, False), (("__idedata",), False, True),
                (("compiledb",), False, False), (("envdump",), False, False),
                (("upload", "nobuild"), False, False),
            ]:
                self.run_script(source, targets, clean, integration)
                self.assertEqual(source.read_bytes(), contents)

    def test_invalid_or_duplicate_version_fails_without_writing(self):
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "src.ino"
            for contents in [
                b'char codeVersion[] = "10.2.x";\n',
                b'char codeVersion[] = "10.2.01";\nchar codeVersion[] = "10.2.02";\n',
            ]:
                source.write_bytes(contents)
                with self.assertRaisesRegex(ValueError, "exactly one"):
                    self.run_script(source)
                self.assertEqual(source.read_bytes(), contents)


if __name__ == "__main__":
    unittest.main()
