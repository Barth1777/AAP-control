"""
-- AAP by Barth with SO-100 arm by LEROBOT --

GitHub repestory : https://github.com/Barth1777/AAP-control

update : 09/05/2025, 07/12/2026

Manage AAP scripts, the idle monitor and their temporary sessions from the Textual interface.

"""

from pathlib import Path

import tempfile
import subprocess
import shlex
import shutil
import sys
import os

ROOT = Path(__file__).resolve().parent.parent
IDLE_PROGRAM = "scripts.idle_monitor"


class ProgramManager:

    def __init__(self):
        """
        None --> None

        Initialize the supervisor state before starting any program.
        """
        self.active_program = None
        self.pending_program = None
        self.status = "IDLE"
        self.session_dir = None
        self.stop_file = None
        self.exit_file = None
        self.last_exit_code = None
        self.idle_enabled = True
        self.shutdown_requested = False
        self._background_process = None

    def start_idle(self):
        """
        None --> None

        Start the idle monitor only when nothing else is running or queued.
        """
        if (
            self.idle_enabled
            and not self.shutdown_requested
            and self.active_program is None
            and self.pending_program is None
            and self.status == "IDLE"
        ):
            self._start_program(IDLE_PROGRAM)

    def set_idle_enabled(self, enabled):
        """
        bool --> None

        Enable or disable the idle monitor, stopping it if necessary.
        """
        self.idle_enabled = bool(enabled)

        if not self.idle_enabled:
            if self.active_program == IDLE_PROGRAM:
                self.request_stop()
        else:
            self.start_idle()

    def is_idle_monitoring(self):
        """
        None --> bool

        Check if the idle monitor is the active program.
        """
        return self.active_program == IDLE_PROGRAM

    def launch(self, module):
        """
        str --> None

        Launch a module or queue it until the current program has stopped.
        """
        if self.shutdown_requested:
            return

        if self.active_program == module:
            return

        if self.active_program is not None:
            self.pending_program = module

            self.request_stop()
        else:
            self._start_program(module)

    def _start_program(self, module):
        """
        str --> None

        Create a session with stop and exit paths, then launch the chosen module.
        """
        self.session_dir = Path(tempfile.mkdtemp(prefix="aap_"))
        self.stop_file = self.session_dir / "stop"
        self.exit_file = self.session_dir / "exit"
        self.active_program = module
        self.status = "STARTING"
        self.last_exit_code = None

        if module == IDLE_PROGRAM:
            self._start_background_program(module)
        else:
            self._start_terminal_program(module)

        self.status = "RUNNING"

    def _start_background_program(self, module):
        """
        str --> None

        Run the idle monitor in the background with its own log and stop file.
        """
        env = os.environ.copy()
        env["AAP_STOP_FILE"] = str(self.stop_file)
        log_file = self.session_dir / "monitor.log"

        try:
            with log_file.open("w") as log:
                self._background_process = subprocess.Popen(
                    [
                        sys.executable,
                        "-m",
                        module
                    ],
                    cwd=ROOT,
                    env=env,
                    stdin=subprocess.DEVNULL,
                    stdout=log,
                    stderr=subprocess.STDOUT
                )
        except Exception:
            self.active_program = None
            self.status = "ERROR"

            self._cleanup()

            raise

    def _start_terminal_program(self, module):
        """
        str --> None

        Open a macOS Terminal window and run the module through the supervisor wrapper.
        """
        cmd = shlex.join([sys.executable, "-m", "core.program_manager", module, str(self.session_dir)])
        cmd = (f"cd {shlex.quote(str(ROOT))} && " f"{cmd}; exit")
        applescript = """
        on run argv
            tell application "Terminal"
                do script (item 1 of argv)
                activate
            end tell
        end run
        """

        try:
            subprocess.run(
                [
                    "osascript",
                    "-e",
                    applescript,
                    cmd
                ],
                check=True,
                capture_output=True,
                text=True,
                timeout=10
            )
        except Exception:
            self.status = "UNKNOWN"

            raise

    def request_stop(self):
        """
        None --> None

        Create the stop file so the active program can exit cleanly.
        """
        if self.active_program is None:
            return

        self.stop_file.touch(exist_ok=True)
        self.status = "STOP_REQUESTED"

    def cancel_pending(self):
        """
        None --> None

        Remove the queued program.
        """
        self.pending_program = None

    def request_shutdown(self):
        """
        None --> None

        Prevent new launches and request a clean stop of the active program.
        """
        self.shutdown_requested = True
        self.idle_enabled = False

        self.cancel_pending()

        self.request_stop()

    def update(self):
        """
        None --> None

        Check whether the active program has ended, keep logs on error and start the next program if appropriate.
        """
        if self.active_program is None:
            self.start_idle()

            return

        if self._background_process is not None:
            code = self._background_process.poll()

            if code is None:
                return

            self._background_process = None
        else:
            if not self.exit_file.exists():
                return

            code = int(self.exit_file.read_text().strip())

        self.last_exit_code = code
        next_module = self.pending_program
        self.active_program = None
        self.pending_program = None
        self._cleanup(preserve_logs=(code != 0))

        if code != 0:
            self.status = "ERROR"

            return

        self.status = "IDLE"

        if self.shutdown_requested:
            return

        if next_module is not None:
            self._start_program(next_module)
        else:
            self.start_idle()

    def _cleanup(self, preserve_logs=False):
        """
        bool --> None

        Clear the finished session, optionally keeping its files for debugging.
        """
        if self.session_dir is not None:
            if not preserve_logs:
                shutil.rmtree(self.session_dir, ignore_errors=True)

        self.session_dir = None
        self.stop_file = None
        self.exit_file = None
        self._background_process = None

    def is_running(self):
        """
        None --> bool

        Check whether the supervisor has an active program.
        """
        return self.active_program is not None

    def get_status(self):
        """
        None --> dict

        Return the supervisor state for the interface.
        """
        return {
            "status": self.status,
            "active_program": self.active_program,
            "pending_program": self.pending_program,
            "last_exit_code": self.last_exit_code,
            "idle_enabled": self.idle_enabled,
            "shutdown_requested": self.shutdown_requested
        }


def run_program(module, session_dir):
    """
    str, str | Path --> None

    Run the requested module and write its exit code to the session before exiting.
    """
    session_dir = Path(session_dir)
    env = os.environ.copy()
    env["AAP_STOP_FILE"] = str(session_dir / "stop")
    code = 1

    print(f"[INFO] Starting {module}")

    try:
        process = subprocess.Popen([sys.executable, "-m", module], cwd=ROOT, env=env)

        while True:
            try:
                code = process.wait()

                break
            except KeyboardInterrupt:
                continue
    except Exception as error:
        print(f"[ERROR] {error}")

    tmp = session_dir / "exit.tmp"
    exit_file = session_dir / "exit"

    tmp.write_text(str(code))

    tmp.replace(exit_file)

    print(f"\n[INFO] Program finished: {code}")

    sys.exit(code)

if __name__ == "__main__":
    run_program(sys.argv[1], sys.argv[2])
