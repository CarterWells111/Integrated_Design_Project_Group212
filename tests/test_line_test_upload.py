"""Check the upload allowlist and guards against overwriting local files."""

from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from tools import build_line_test_upload


EXPECTED_PATHS = {
    "main.py", "runtime.py", "interfaces.py", "timing.py", "navigation.py",
    "motion.py", "indicators.py", "drivers/__init__.py", "drivers/motion_ports.py",
    "drivers/ports.py", "line_test_1116/__init__.py", "line_test_1116/route.py",
    "line_test_1116/runner.py", "line_test_1116/track_motion.py",
}


class LineTestUploadTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory(prefix="line-test-upload-",
                                           dir=build_line_test_upload.REPO_ROOT)
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.output = self.root / "upload"

    def test_stages_exactly_the_board_files_into_an_empty_directory(self):
        self.output.mkdir()
        build_line_test_upload.build_upload(self.output)
        paths = {path.relative_to(self.output).as_posix()
                 for path in self.output.rglob("*") if path.is_file()}
        self.assertEqual(paths, EXPECTED_PATHS)
        source = build_line_test_upload.REPO_ROOT
        launcher = (self.output / "main.py").read_bytes()
        self.assertEqual(launcher, (source / "line_test_1116/board_main.py").read_bytes())
        self.assertNotEqual(launcher, (source / "main.py").read_bytes())
        for relative in paths - {"main.py"}:
            self.assertEqual((self.output / relative).read_bytes(), (source / relative).read_bytes())

    def test_rejects_a_destination_with_a_stale_extra_file(self):
        self.output.mkdir()
        stale = self.output / "boot.py"
        stale.write_bytes(b"existing local file")
        with self.assertRaisesRegex(ValueError, "not empty"):
            build_line_test_upload.build_upload(self.output)
        self.assertEqual(list(self.output.iterdir()), [stale])
        self.assertEqual(stale.read_bytes(), b"existing local file")

    def test_rejects_a_file_as_the_destination(self):
        self.output.write_bytes(b"existing local file")
        with self.assertRaisesRegex(ValueError, "must be a directory"):
            build_line_test_upload.build_upload(self.output)
        self.assertEqual(self.output.read_bytes(), b"existing local file")

    def test_missing_last_source_does_not_create_output(self):
        source = self.root / "source"
        for relative in EXPECTED_PATHS - {"main.py", "line_test_1116/runner.py"}:
            path = source / relative
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(b"fixture")
        (source / "line_test_1116/board_main.py").write_bytes(b"fixture launcher")
        with patch.object(build_line_test_upload, "REPO_ROOT", source):
            with self.assertRaises(FileNotFoundError) as failure:
                build_line_test_upload.build_upload(self.output)
        self.assertEqual(Path(failure.exception.filename), source / "line_test_1116/runner.py")
        self.assertFalse(self.output.exists())


if __name__ == "__main__":
    unittest.main()
