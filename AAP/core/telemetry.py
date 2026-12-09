"""
-- AAP by Barth with SO-100 arm by LEROBOT --

GitHub repestory : https://github.com/Barth1777/AAP-control

update : 09/05/2025, 07/12/2026

Publish motor readings as JSON so the Textual interface and digital twin can share them.

"""

from pathlib import Path
from threading import Thread, Event
from math import isfinite

import json
import os
import time


class TelemetryPublisher:

    def __init__(self, monitor, frequency=10):
        """
        MotorMonitor, float --> None

        Set the publication rate and locate telemetry.json beside the supervisor stop file.
        """
        if not isfinite(frequency) or frequency <= 0:
            raise ValueError("Invalid publication frequency")

        self.monitor = monitor
        self.frequency = float(frequency)
        self._thread = None
        self._stop_event = Event()
        self.last_error = None
        stop_file = os.environ.get("AAP_STOP_FILE")

        if stop_file is None:
            self.filepath = None
        else:
            self.filepath = (Path(stop_file).parent / "telemetry.json")

    def start(self):
        """
        None --> None

        Start publishing if the program is running in a supervised session.
        """
        if self.filepath is None:
            return

        if self.is_running():
            return

        self._stop_event.clear()

        self.last_error = None
        self._thread = Thread(target=self._publication_loop, name="TelemetryPublisher", daemon=True)

        self._thread.start()

        print("[INFO] Telemetry publisher started")

    def stop(self):
        """
        None --> None

        Stop publication and join the thread.
        """
        self._stop_event.set()

        if self._thread is not None:
            self._thread.join()
            self._thread = None

    def is_running(self):
        """
        None --> bool

        Check whether the publication thread is alive.
        """
        return (self._thread is not None and self._thread.is_alive())

    def publish(self):
        """
        None --> None

        Write motor states and monitor statistics to a temporary JSON file, then replace the old snapshot.
        """
        if self.filepath is None:
            return

        data = {
            "timestamp": time.time(),
            "monotonic_timestamp": time.monotonic(),
            "pid": os.getpid(),
            "monitor": self.monitor.get_statistics(),
            "motors": self.monitor.get_all_states()
        }

        tmp = self.filepath.with_suffix(".tmp")

        with tmp.open("w", encoding="utf-8") as file:
            json.dump(data, file, allow_nan=False)

        tmp.replace(self.filepath)

    def _publication_loop(self):
        """
        None --> None

        Publish at the requested frequency until stopped or a write fails.
        """
        period = 1.0 / self.frequency

        try:
            while not self._stop_event.is_set():
                t0 = time.perf_counter()

                self.publish()

                dt = time.perf_counter() - t0
                dt_wait = max(0.0, period - dt)

                self._stop_event.wait(dt_wait)
        except Exception as error:
            self.last_error = str(error)

            print(f"\n[ERROR] Telemetry publisher: {error}")

            self._stop_event.set()


def read_telemetry(session_dir):
    """
    str | Path | None --> dict | None

    Read the last telemetry snapshot. Return None if the file is absent or unreadable.
    """

    if session_dir is None:
        return None

    filepath = Path(session_dir) / "telemetry.json"

    try:
        with filepath.open("r", encoding="utf-8") as file:
            return json.load(file)
    except (OSError, ValueError):
        return None
