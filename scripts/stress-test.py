#!/usr/bin/env python3
"""Mesh every STEP file below a folder and write one table row per file.

    scripts/stress-test.py <folder> <output-folder> [options] [-- <mesher options>]

Each file is meshed by its own MeshStepFileReport process, so a crash, a hang
or running out of memory costs only that file. The table is
<output-folder>/results.tsv; what each process printed is kept in
<output-folder>/logs/. An empty cell is a figure that is not known. A run that
was interrupted continues with --resume.
"""

import argparse
import collections
import concurrent.futures
import json
import math
import os
import re
import shlex
import signal
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
DEFAULT_EXECUTABLE = ROOT / "build-release/src/Examples/3D/Volume/MeshStepFileReport"

REPORT_COLUMNS = [
    "solids", "nodes", "triangles", "tetrahedra",
    "missing_face", "excess_face", "surface_mismatch", "folded_faces", "below_minimum_feature_width",
    "unmeshed_surfaces", "narrow_surfaces",
    "worst_dihedral_degrees", "slivers_below_15",
]
COLUMNS = ["file", "outcome", "seconds", *REPORT_COLUMNS, "insertion_cap_reached", "last_logged_by", "message"]

# The exit codes of MeshStepFileReport; any other one is a crash.
OUTCOMES = {0: "meshed", 3: "refused", 4: "out_of_memory"}
WRONG_USAGE = 2

# Both refiners log this as a warning only, so such a part can still be meshed.
INSERTION_CAP_MESSAGE = "reached the insertion cap"
# "[12:34:56] RCDTMesher::prepareBoundary: ..." is logged by RCDTMesher.
LOGGING_CLASS = re.compile(r"^\[\d\d:\d\d:\d\d\] ([A-Z]\w*)(?:::\w+)?(?:\(\))?: ", re.MULTILINE)

# File names need not be valid UTF-8.
TEXT = {"encoding": "utf-8", "errors": "surrogateescape", "newline": "\n"}


class MesherRunner:
    """Runs the mesher on one file at a time per calling thread."""

    def __init__(self, arguments, mesher_options):
        self.command = [
            "prlimit", f"--as={int(arguments.memory_limit * 1024**3)}", "--core=0",
            str(arguments.executable.resolve()), mode_of(arguments),
        ]
        self.mesher_options = mesher_options
        self.time_limit = arguments.time_limit
        self.environment = {**os.environ, "SPDLOG_LEVEL": "info"}
        self.lock = threading.Lock()
        self.running = set()
        self.stopped = False

    def run(self, step_file, log_path):
        """The table row of step_file without its name; None if the run was interrupted."""
        log_path.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory() as directory:
            report_path = Path(directory) / "report.tsv"
            start = time.monotonic()
            with open(log_path, "wb") as log:
                return_code = self._run_process([str(step_file), str(report_path)], log)
            seconds = time.monotonic() - start
            # The terminal sends Ctrl-C to the meshers as well.
            if self.stopped or return_code == -signal.SIGINT:
                return None
            report = read_report(report_path)

        outcome = "timed_out" if return_code is None else OUTCOMES.get(return_code, "crashed")
        if outcome == "crashed":
            report["message"] = describe_crash(return_code)
        return {**report, "outcome": outcome, "seconds": f"{seconds:.2f}", **read_log(log_path)}

    def stop(self):
        """Kill the running processes and start no more."""
        with self.lock:
            self.stopped = True
            for process in self.running:
                process.kill()

    def _run_process(self, file_arguments, log):
        """The process's return code; None if it was killed at the time limit or never started."""
        with self.lock:
            if self.stopped:
                return None
            process = subprocess.Popen(
                [*self.command, *file_arguments, *self.mesher_options],
                stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT, env=self.environment)
            self.running.add(process)
        try:
            return process.wait(timeout=self.time_limit)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
            return None
        finally:
            with self.lock:
                self.running.remove(process)


class ResultsTable:
    """The rows of results.tsv, kept in memory and on disk."""

    def __init__(self, path):
        self.path = path
        self.rows = {}

    def load(self):
        """Read the rows on disk; False if the table does not have this script's columns."""
        with open(self.path, **TEXT) as table:
            # What follows the last newline is a row that was not written to its end.
            header, *lines = table.read().split("\n")[:-1] or [""]
        if header.split("\t") != COLUMNS:
            return False
        rows = [dict(zip(COLUMNS, line.split("\t"))) for line in lines]
        self.rows = {row["file"]: row for row in rows}
        return True

    def append(self, row):
        self.rows[row["file"]] = row
        with open(self.path, "a", **TEXT) as table:
            table.write(format_row(row))

    def rewrite(self):
        """Replace the file by the rows sorted by file name."""
        temporary_path = self.path.with_name(self.path.name + ".tmp")
        with open(temporary_path, "w", **TEXT) as table:
            table.write("\t".join(COLUMNS) + "\n")
            table.writelines(format_row(self.rows[file]) for file in sorted(self.rows))
        os.replace(temporary_path, self.path)


def main():
    arguments, mesher_options = parse_arguments()
    if not (arguments.executable.is_file() and os.access(arguments.executable, os.X_OK)):
        print(f"No executable at {arguments.executable}. Build it with:\n"
              f"  cmake -S {shlex.quote(str(ROOT))} -B {shlex.quote(str(ROOT / 'build-release'))}"
              " -DCMAKE_BUILD_TYPE=Release\n"
              f"  cmake --build {shlex.quote(str(ROOT / 'build-release'))} -j5 --target MeshStepFileReport",
              file=sys.stderr)
        return 2
    usage_error = find_usage_error(arguments, mesher_options)
    if usage_error:
        return fail(f"the mesher does not take the options after --\n{usage_error}")
    step_files = find_step_files(arguments.folder)
    if not step_files:
        return fail(f"no STEP files below {arguments.folder}")

    table = ResultsTable(arguments.output_folder / "results.tsv")
    settings_path = arguments.output_folder / "settings.json"
    settings = settings_of(arguments, mesher_options)
    if table.path.exists():
        if not arguments.resume:
            return fail(f"{table.path} exists; continue that run with --resume or choose another output folder")
        difference = describe_difference(settings_path, settings)
        if difference:
            return fail(f"cannot resume: {difference}")
        if not table.load():
            return fail(f"cannot resume: {table.path} has other columns")
    arguments.output_folder.mkdir(parents=True, exist_ok=True)
    settings_path.write_text(json.dumps(settings, indent=4) + "\n", encoding="utf-8")
    table.rewrite()

    remaining_files = {file: path for file, path in step_files.items() if file not in table.rows}
    interrupted = mesh_files(remaining_files, MesherRunner(arguments, mesher_options), table,
                             arguments.output_folder / "logs", arguments.jobs)
    print_summary(table)
    return 130 if interrupted else 0


def parse_arguments():
    """The script's own arguments, and the mesher options after `--`."""
    own_arguments, mesher_options = sys.argv[1:], []
    if "--" in own_arguments:
        separator = own_arguments.index("--")
        own_arguments, mesher_options = own_arguments[:separator], own_arguments[separator + 1:]

    parser = argparse.ArgumentParser(
        description="Mesh every STEP file below a folder and write one table row per file.",
        epilog="Everything after -- goes to the mesher for every file, e.g. -- --maximum-element-size 2")
    parser.add_argument("folder", type=Path)
    parser.add_argument("output_folder", metavar="output-folder", type=Path)
    parser.add_argument("--surface", action="store_true", help="mesh surfaces instead of volumes")
    parser.add_argument("--time-limit", type=positive_number, default=120.0, metavar="SECONDS",
                        help="per file (default: 120)")
    parser.add_argument("--jobs", type=positive_integer, default=4, help="files at a time (default: 4)")
    parser.add_argument("--memory-limit", type=positive_number, default=3.0, metavar="GB",
                        help="address space per file (default: 3)")
    parser.add_argument("--resume", action="store_true",
                        help="continue the run in the output folder: skip the files that have a row")
    parser.add_argument("--executable", type=Path, default=DEFAULT_EXECUTABLE,
                        help="MeshStepFileReport (default: the one in build-release/)")
    arguments = parser.parse_args(own_arguments)
    if not arguments.folder.is_dir():
        parser.error(f"{arguments.folder} is not a folder")
    return arguments, mesher_options


def positive_number(text):
    number = float(text)
    if not 0 < number < math.inf:
        raise ValueError
    return number


def positive_integer(text):
    number = int(text)
    if number < 1:
        raise ValueError
    return number


def mode_of(arguments):
    return "surface" if arguments.surface else "volume"


def find_usage_error(arguments, mesher_options):
    """The mesher's complaint about its options; without this check every file would count as crashed."""
    if not mesher_options:
        return ""
    result = subprocess.run(
        [str(arguments.executable.resolve()), mode_of(arguments), os.devnull, os.devnull, *mesher_options],
        stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE,
        encoding="utf-8", errors="replace")
    return result.stderr if result.returncode == WRONG_USAGE else ""


def settings_of(arguments, mesher_options):
    """What must be the same for two rows to be comparable."""
    return {"folder": str(arguments.folder.resolve()), "mode": mode_of(arguments), "time_limit": arguments.time_limit,
            "memory_limit": arguments.memory_limit, "mesher_options": mesher_options}


def describe_difference(settings_path, settings):
    """How settings differ from those saved by the run to resume; empty if they do not."""
    try:
        saved = json.loads(settings_path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as error:
        return f"cannot read {settings_path}: {error}"
    return ", ".join(f"{name} was {saved.get(name)}, now {value}"
                     for name, value in settings.items() if saved.get(name) != value)


def fail(message):
    print(f"{Path(sys.argv[0]).name}: {message}", file=sys.stderr)
    return 2


def find_step_files(folder):
    """The STEP files below folder, by their relative path as the table shows it."""
    return {to_cell(path.relative_to(folder).as_posix()): path.resolve()
            for path in folder.rglob("*")
            if path.suffix.lower() in (".step", ".stp") and path.is_file()}


def mesh_files(step_files, runner, table, log_folder, jobs):
    """Mesh the files, adding a row to the table for each. True if Ctrl-C or SIGTERM ended it early."""
    # Otherwise the meshers would go on without a time limit.
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    executor = concurrent.futures.ThreadPoolExecutor(jobs)
    try:
        files = {executor.submit(runner.run, step_files[file], log_folder / (file + ".log")): file
                 for file in sorted(step_files)}
        for future in concurrent.futures.as_completed(files):
            try:
                row = future.result()
            except OSError as error:  # e.g. the name is too long once .log is added
                row = {"outcome": "crashed", "message": f"not run: {error}"}
            if row is not None:
                table.append({**row, "file": files[future]})
        return False
    except KeyboardInterrupt:
        return True
    finally:
        runner.stop()
        executor.shutdown(cancel_futures=True)
        table.rewrite()


def read_report(path):
    """The figures the mesher reported before it ended."""
    if not path.exists():
        return {}
    with open(path, **TEXT) as report:
        return dict(line.rstrip("\n").split("\t", 1) for line in report if "\t" in line)


def read_log(path):
    """The cells that depend on the wording of the mesher's log."""
    log = path.read_text(encoding="utf-8", errors="replace")
    classes = LOGGING_CLASS.findall(log)
    return {"insertion_cap_reached": "yes" if INSERTION_CAP_MESSAGE in log else "no",
            "last_logged_by": classes[-1] if classes else ""}


def describe_crash(return_code):
    if return_code >= 0:
        return f"exit code {return_code}"
    try:
        return signal.Signals(-return_code).name
    except ValueError:
        return f"signal {-return_code}"


def format_row(row):
    return "\t".join(to_cell(row.get(column, "")) for column in COLUMNS) + "\n"


def to_cell(text):
    return re.sub(r"[\t\r\n]", " ", text)


def print_summary(table):
    counts = collections.Counter(row["outcome"] for row in table.rows.values())
    for outcome, count in sorted(counts.items()):
        print(f"{outcome}: {count}")
    print(table.path)


if __name__ == "__main__":
    sys.exit(main())
