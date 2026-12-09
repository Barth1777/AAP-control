"""
-- AAP by Barth with SO-100 arm by LEROBOT --

GitHub repestory : https://github.com/Barth1777/AAP-control

update : 09/05/2025, 07/12/2026

Start and stop the external MuJoCo viewer and pass it the active telemetry session.

"""

import json
import shutil
import subprocess
import sys
import tempfile

from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


class VisualizationManager:

    def __init__(self):
        """
        None --> None

        Create the temporary viewer session and its source and log paths.
        """
        self.process = None
        self.session_dir = Path(tempfile.mkdtemp(prefix="aap_twin_"))
        self.source_file = (self.session_dir / "source.json")
        self.log_file = (self.session_dir / "visualization.log")
        self.active_source = None
        self.last_source = None

    def start(self):
        """
        None --> None

        Launch one digital twin process. On macOS use mjpython for the viewer.
        """
        if self.is_running():
            return

        self.session_dir.mkdir(parents=True, exist_ok=True)

        if sys.platform == "darwin":
            exe = shutil.which("mjpython")

            if exe is None:
                raise RuntimeError("mjpython executable not found")
        else:
            exe = sys.executable

        self.last_source = None

        self.update_source(None, None)

        with self.log_file.open("w") as log:
            self.process = subprocess.Popen(
                [
                    exe,
                    "-m",
                    "core.digital_twin",
                    str(self.source_file)
                ],
                cwd=ROOT,
                stdin=subprocess.DEVNULL,
                stdout=log,
                stderr=subprocess.STDOUT
            )

    def is_running(self):
        """
        None --> bool

        Check whether the viewer process is still alive.
        """
        return (self.process is not None and self.process.poll() is None)

    def stop(self):
        """
        None --> None

        Remove the source file to ask the viewer to close, then terminate it if needed.
        """
        self.source_file.unlink(missing_ok=True)

        if self.is_running():
            try:
                self.process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self.process.terminate()

                try:
                    self.process.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    self.process.kill()
                    self.process.wait()

        self.process = None
        self.last_source = None
        self.active_source = None

    def close(self):
        """
        None --> None

        Stop the viewer and delete its temporary session directory.
        """
        self.stop()

        shutil.rmtree(self.session_dir, ignore_errors=True)

    def update_source(self, session_dir, program_name):
        """
        str | Path | None, str | None --> None

        Write the current program and telemetry directory to source.json.
        Replace the file only when the source changes.
        """
        source = {
            "program": program_name,
            "session_dir": (
                str(session_dir)
                if session_dir is not None
                else None
            )
        }

        self.active_source = program_name

        if source == self.last_source:
            return

        tmp = (self.session_dir / "source.tmp")
        tmp.write_text(json.dumps(source), encoding="utf-8")

        tmp.replace(self.source_file)

        self.last_source = source

    def get_exit_code(self):
        """
        None --> int | None

        Exit code of the viewer, if it has finished and is still tracked.
        """
        if self.process is None:
            return None

        return self.process.poll()
