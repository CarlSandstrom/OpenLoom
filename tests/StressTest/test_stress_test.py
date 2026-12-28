"""Tests of scripts/stress-test.py. The first argument is the MeshStepFileReport executable."""

import shutil
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

TEST_FOLDER = Path(__file__).resolve().parent
ROOT = TEST_FOLDER.parent.parent
SCRIPT = ROOT / "scripts/stress-test.py"
UNREADABLE_STEP_FILE = ROOT / "tests/Readers/EmptyBSplineSurface.stp"

DEFECT_COLUMNS = ["missing_face", "excess_face", "surface_mismatch", "folded_faces", "unmeshed_surfaces"]

# Stands in for the mesher: what it does depends on the name of the STEP file.
# It lists the files it was run on in a file next to itself.
FAKE_MESHER = r"""#!/bin/sh
echo "$2" >> "$0.calls"
case "$2" in
    *segmentation_fault*) kill -SEGV $$ ;;
    *exit_code_7*) exit 7 ;;
    *out_of_memory*) exit 4 ;;
    *endless*) printf 'solids\t3\n' > "$3"; echo '[12:00:00] SliverExuder::run: working'; exec sleep 60 ;;
    *insertion_cap*) echo '[12:00:00] SurfaceDelaunayRefiner: reached the insertion cap (5)' ;;
    *options*) shift 3; echo "options: $*" ;;
esac
case "$*" in *--unknown*) echo 'Usage: fake-mesher' >&2; exit 2 ;; esac
"""


class StressTestCase(unittest.TestCase):
    def setUp(self):
        temporary_directory = tempfile.TemporaryDirectory()
        self.addCleanup(temporary_directory.cleanup)
        self.directory = Path(temporary_directory.name)
        self.folder = self.directory / "parts"
        self.folder.mkdir()
        self.output = self.directory / "output"
        self.table = self.output / "results.tsv"

    def command(self, *options):
        return [sys.executable, str(SCRIPT), str(self.folder), str(self.output),
                "--executable", str(self.executable), *options]

    def run_script(self, *options, expected_exit_code=0):
        result = subprocess.run(self.command(*options), stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                encoding="utf-8")
        self.assertEqual(result.returncode, expected_exit_code, result.stdout + result.stderr)
        return result

    def read_rows(self):
        header, *lines = self.table.read_text(encoding="utf-8").splitlines()
        return [dict(zip(header.split("\t"), line.split("\t"))) for line in lines]

    def rows_by_file(self):
        return {row["file"]: row for row in self.read_rows()}


class RealMesherTest(StressTestCase):
    executable = None

    def test_separate_boxes_are_meshed_as_a_volume(self):
        shutil.copy(TEST_FOLDER / "SeparateBoxes.step", self.folder)
        self.run_script()

        row, = self.read_rows()
        self.assertEqual(row["outcome"], "meshed")
        self.assertEqual(row["solids"], "2")
        self.assertGreater(int(row["tetrahedra"]), 0)
        self.assertGreater(float(row["worst_dihedral_degrees"]), 0)
        for column in DEFECT_COLUMNS:
            self.assertEqual(row[column], "0", column)

    def test_separate_boxes_are_meshed_as_surfaces(self):
        shutil.copy(TEST_FOLDER / "SeparateBoxes.step", self.folder)
        self.run_script("--surface")

        row, = self.read_rows()
        self.assertEqual(row["outcome"], "meshed")
        self.assertGreater(int(row["triangles"]), 0)
        for column in ["tetrahedra", "worst_dihedral_degrees", "slivers_below_15"]:
            self.assertEqual(row[column], "", column)

    def test_touching_boxes_get_a_row(self):
        shutil.copy(TEST_FOLDER / "TouchingBoxes.step", self.folder)
        self.run_script("--time-limit", "2")

        row, = self.read_rows()
        self.assertEqual(row["solids"], "2")

    def test_unreadable_file_is_refused(self):
        shutil.copy(UNREADABLE_STEP_FILE, self.folder)
        self.run_script()

        row, = self.read_rows()
        self.assertEqual(row["outcome"], "refused")
        self.assertNotEqual(row["message"], "")


class FakeMesherTest(StressTestCase):
    def setUp(self):
        super().setUp()
        self.executable = self.directory / "fake-mesher"
        self.executable.write_text(FAKE_MESHER, encoding="utf-8")
        self.executable.chmod(0o755)
        self.calls = Path(f"{self.executable}.calls")

    def add_files(self, *names):
        for name in names:
            path = self.folder / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.touch()

    def files_run(self):
        return sorted(Path(line).name for line in self.calls.read_text(encoding="utf-8").splitlines())

    def test_every_file_gets_its_outcome(self):
        self.add_files("segmentation_fault.step", "exit_code_7.step", "out_of_memory.step", "endless.step",
                       "insertion_cap.step", "plain.step")
        self.run_script("--time-limit", "1")

        rows = self.rows_by_file()
        self.assertEqual({file: row["outcome"] for file, row in rows.items()},
                         {"segmentation_fault.step": "crashed", "exit_code_7.step": "crashed",
                          "out_of_memory.step": "out_of_memory", "endless.step": "timed_out",
                          "insertion_cap.step": "meshed", "plain.step": "meshed"})
        self.assertIn("SIGSEGV", rows["segmentation_fault.step"]["message"])
        self.assertIn("7", rows["exit_code_7.step"]["message"])
        self.assertEqual(rows["endless.step"]["solids"], "3")
        self.assertEqual(rows["endless.step"]["last_logged_by"], "SliverExuder")
        self.assertEqual(rows["insertion_cap.step"]["insertion_cap_reached"], "yes")
        self.assertEqual(rows["plain.step"]["insertion_cap_reached"], "no")
        self.assertEqual(rows["plain.step"]["solids"], "")

    def test_file_that_cannot_be_run_costs_only_its_own_row(self):
        too_long_with_log_suffix = "a" * 250 + ".step"
        self.add_files(too_long_with_log_suffix, "plain.step")
        self.run_script()

        rows = self.rows_by_file()
        self.assertEqual(rows[too_long_with_log_suffix]["outcome"], "crashed")
        self.assertIn("not run", rows[too_long_with_log_suffix]["message"])
        self.assertEqual(rows["plain.step"]["outcome"], "meshed")

    def test_rows_are_sorted_by_relative_path(self):
        self.add_files("b/part.step", "a/part.step", "c.STP", "a.StEp", "notes.txt")
        self.run_script()

        self.assertEqual([row["file"] for row in self.read_rows()],
                         ["a.StEp", "a/part.step", "b/part.step", "c.STP"])

    def test_mesher_options_are_passed_on(self):
        self.add_files("options.step")
        self.run_script("--", "--maximum-element-size", "2")

        log = (self.output / "logs/options.step.log").read_text(encoding="utf-8")
        self.assertIn("options: --maximum-element-size 2", log)

    def test_unknown_mesher_option_stops_the_run(self):
        self.add_files("plain.step")
        result = self.run_script("--", "--unknown", "2", expected_exit_code=2)

        self.assertIn("Usage: fake-mesher", result.stderr)
        self.assertFalse(self.output.exists())

    def test_missing_executable_is_explained(self):
        self.add_files("plain.step")
        self.executable.unlink()
        result = self.run_script(expected_exit_code=2)

        self.assertIn("cmake --build", result.stderr)
        self.assertFalse(self.output.exists())

    def test_second_run_leaves_the_table_alone(self):
        self.add_files("plain.step")
        self.run_script()
        before = self.table.read_bytes()
        self.add_files("another.step")
        self.run_script(expected_exit_code=2)

        self.assertEqual(self.table.read_bytes(), before)

    def test_resume_runs_only_files_without_a_row(self):
        self.add_files("b.step", "d.step")
        self.run_script()
        with open(self.table, "a", encoding="utf-8") as table:
            table.write("c.step\tmeshed")  # a row cut off by a kill
        self.add_files("a.step", "c.step")
        self.calls.unlink()
        self.run_script("--resume", "--jobs", "1")

        self.assertEqual(self.files_run(), ["a.step", "c.step"])
        rows = self.read_rows()
        self.assertEqual([row["file"] for row in rows], ["a.step", "b.step", "c.step", "d.step"])
        self.assertEqual({row["outcome"] for row in rows}, {"meshed"})
        self.assertNotIn("", [row["seconds"] for row in rows])

    def test_resume_with_other_settings_is_refused(self):
        self.add_files("plain.step")
        self.run_script()
        before = self.table.read_bytes()

        for options, name in [(["--time-limit", "5"], "time_limit"), (["--surface"], "mode"),
                              (["--memory-limit", "2"], "memory_limit"),
                              (["--", "--maximum-element-size", "2"], "mesher_options")]:
            result = self.run_script("--resume", *options, expected_exit_code=2)
            self.assertIn(name, result.stderr)
        self.assertEqual(self.table.read_bytes(), before)

    def test_resume_with_another_folder_is_refused(self):
        self.add_files("plain.step")
        self.run_script()
        self.folder = self.directory / "other-parts"
        self.add_files("plain.step")
        result = self.run_script("--resume", expected_exit_code=2)

        self.assertIn("folder", result.stderr)

    def test_interrupt_keeps_the_finished_rows(self):
        self.check_signal_keeps_the_finished_rows(signal.SIGINT)

    def test_termination_keeps_the_finished_rows(self):
        self.check_signal_keeps_the_finished_rows(signal.SIGTERM)

    def check_signal_keeps_the_finished_rows(self, signal_number):
        self.add_files("a.step", "endless.step", "z_endless.step")
        process = subprocess.Popen(self.command("--jobs", "2"), stdout=subprocess.DEVNULL)
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline:
            if self.table.exists() and self.read_rows() and len(self.files_run()) == 3:
                break
            time.sleep(0.05)
        process.send_signal(signal_number)

        self.assertEqual(process.wait(timeout=20), 130)
        self.assertEqual([row["file"] for row in self.read_rows()], ["a.step"])


if __name__ == "__main__":
    RealMesherTest.executable = Path(sys.argv.pop(1))
    unittest.main()
