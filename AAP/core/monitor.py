"""
-- AAP by Barth with SO-100 arm by LEROBOT --

GitHub repestory : https://github.com/Barth1777/AAP-control

update : 09/05/2025, 07/12/2026

Read motor telemetry in a separate thread using the existing FE-URT driver.

"""

from feurt_driver import FEURTDriver

from threading import Thread, Event, Lock
from math import isfinite
from copy import deepcopy

import time


class MotorMonitor:

    def __init__(self, driver: FEURTDriver, frequency=10, read_torque=True):
        """
        FEURTDriver, float, bool --> None

        Set up the monitoring thread, its locks and the requested read frequency.
        """
        if not isfinite(frequency) or frequency <= 0:
            raise ValueError("Invalid monitoring frequency")

        self.driver = driver
        self.motor_ids = tuple(driver.motor_ids)
        self._frequency = float(frequency)
        self._read_torque = read_torque
        self._thread = None
        self._lock = Lock()
        self._stop_event = Event()
        self._pause_event = Event()
        self._states = {}
        self._last_error = None
        self._actual_frequency = 0.0
        self._last_cycle_duration = 0.0
        self._cycle_count = 0
        self._last_update = None

    def start(self):
        """
        None --> None

        Reset the old readings and start a fresh monitoring thread.
        """

        if self.is_running():
            return

        self._stop_event.clear()
        self._pause_event.clear()

        with self._lock:
            self._states.clear()
            self._last_error = None
            self._actual_frequency = 0.0
            self._last_cycle_duration = 0.0
            self._cycle_count = 0
            self._last_update = None

        self._thread = Thread(target=self._monitor_loop, name="MotorMonitor", daemon=True)

        self._thread.start()

        print("[INFO] Motor monitoring started")

    def stop(self):
        """
        None --> None

        Signal the thread to stop and wait for it before returning.
        """

        self._stop_event.set()

        if self._thread is not None:
            self._thread.join()
            self._thread = None

        with self._lock:
            self._actual_frequency = 0.0

        print("[INFO] Motor monitoring stopped")

    def pause(self):
        """
        None --> None

        Suspend motor reads without killing the thread.
        """

        self._pause_event.set()

    def resume(self):
        """
        None --> None

        Allow motor reads again.
        """

        self._pause_event.clear()

    def is_running(self):
        """
        None --> bool

        Check if the monitoring thread is alive.
        """

        return (self._thread is not None and self._thread.is_alive())

    def is_paused(self):
        """
        None --> bool

        Read the pause flag.
        """

        return self._pause_event.is_set()

    def set_frequency(self, frequency):
        """
        float --> None

        Set the requested read frequency in Hz.
        """

        if not isfinite(frequency) or frequency <= 0:
            raise ValueError("Invalid monitoring frequency")

        with self._lock:
            self._frequency = float(frequency)

    def get_frequency(self):
        """
        None --> float

        Requested monitoring frequency in Hz.
        """

        with self._lock:
            return self._frequency

    def get_actual_frequency(self):
        """
        None --> float

        Measured frequency in Hz, or zero when stopped or paused.
        """

        if not self.is_running() or self.is_paused():
            return 0.0

        with self._lock:
            return self._actual_frequency

    def _monitor_loop(self):
        """
        None --> None

        Read all motors with Sync Read, optionally including torque register 40.
        Publish a complete set of readings under the lock, never a partial cycle.
        """

        t_prev = None

        try:
            while not self._stop_event.is_set():
                if self._pause_event.is_set():
                    t_prev = None

                    self._stop_event.wait(0.01)
                    continue

                t0 = time.perf_counter()

                with self._lock:
                    period = 1.0 / self._frequency

                states = self.driver.read_all_motor_states()
                timestamp = time.time()
                t_mono = time.perf_counter()

                if set(states) != set(self.motor_ids):
                    raise RuntimeError("Incomplete motor telemetry")

                if self._stop_event.is_set():
                    break

                if self._pause_event.is_set():
                    t_prev = None
                    continue

                if self._read_torque:
                    torques = self.driver.sync_read(address=40, size=1, motor_ids=self.motor_ids)

                    if set(torques) != set(self.motor_ids):
                        raise RuntimeError("Incomplete torque telemetry")

                for m in self.motor_ids:
                    state = states[m]
                    state["timestamp"] = timestamp
                    state["monotonic_timestamp"] = (t_mono)

                    if self._read_torque:
                        torque = int.from_bytes(torques[m], byteorder="little")

                        if torque not in (0, 1):
                            raise RuntimeError(f"Motor {m}: " "invalid torque state")

                        state["torque_enabled"] = bool(torque)

                if self._stop_event.is_set():
                    break

                if self._pause_event.is_set():
                    t_prev = None
                    continue

                t1 = time.perf_counter()

                with self._lock:
                    self._states = states
                    self._last_cycle_duration = (t1 - t0)
                    self._last_update = t1
                    self._cycle_count += 1

                    if t_prev is not None:
                        dt = t1 - t_prev

                        if dt > 0:
                            self._actual_frequency = 1 / dt

                t_prev = t1
                dt_cycle = time.perf_counter() - t0
                dt_wait = max(0.0, period - dt_cycle)

                self._stop_event.wait(dt_wait)
        except Exception as error:
            with self._lock:
                self._last_error = {
                    "type": type(error).__name__,
                    "message": str(error),
                    "timestamp": time.time()
                }

                self._actual_frequency = 0.0

            self._stop_event.set()
        finally:
            with self._lock:
                self._actual_frequency = 0.0

    def get_state(self, motor_id):
        """
        int --> dict | None

        Copy the latest reading for one motor ID, if available.
        """

        if motor_id not in self.motor_ids:
            raise ValueError("Invalid motor ID")

        with self._lock:
            return deepcopy(self._states.get(motor_id))

    def get_all_states(self):
        """
        None --> dict

        Copy the last complete set of motor readings.
        """

        with self._lock:
            return deepcopy(self._states)

    def get_positions(self):
        """
        None --> dict

        Encoder positions indexed by motor ID.
        """

        with self._lock:
            return {m: state["position"] for m, state in self._states.items()}

    def get_temperatures(self):
        """
        None --> dict

        Motor temperatures in C, indexed by ID.
        """

        with self._lock:
            return {m: state["temperature"] for m, state in self._states.items()}

    def get_voltages(self):
        """
        None --> dict

        Supply voltages in V, indexed by motor ID.
        """

        with self._lock:
            return {m: state["voltage"] for m, state in self._states.items()}

    def get_currents(self):
        """
        None --> dict

        Motor currents in A, indexed by ID.
        """

        with self._lock:
            return {m: state["current"] for m, state in self._states.items()}

    def get_last_error(self):
        """
        None --> dict | None

        Copy the last thread error, including its timestamp.
        """

        with self._lock:
            return deepcopy(self._last_error)

    def get_data_age(self, motor_id):
        """
        int --> float | None

        Age in seconds of the latest reading for this motor.
        """

        state = self.get_state(motor_id)

        if state is None:
            return None

        return (time.perf_counter() - state["monotonic_timestamp"])

    def get_statistics(self):
        """
        None --> dict

        Copy the monitoring counters, timing data and error status for the UI.
        """

        running = self.is_running()
        paused = self.is_paused()

        with self._lock:
            freq_mes = (self._actual_frequency if running and not paused else 0.0)

            return {
                "running": running,
                "paused": paused,
                "requested_frequency": self._frequency,
                "actual_frequency": freq_mes,
                "cycle_duration": self._last_cycle_duration,
                "cycle_count": self._cycle_count,
                "motors_available": len(self._states),
                "last_update": self._last_update,
                "last_error": deepcopy(self._last_error)
            }
