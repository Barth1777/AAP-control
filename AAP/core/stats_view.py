"""
-- AAP by Barth with SO-100 arm by LEROBOT --

GitHub repestory : https://github.com/Barth1777/AAP-control

update : 09/05/2025, 07/12/2026

Display live motor readings, gauges and current and temperature history in Textual.

"""

from textual.app import ComposeResult
from textual.containers import Vertical, Horizontal
from textual.widgets import (Static, DataTable, ProgressBar, Sparkline)

from core.telemetry import read_telemetry

from collections import deque
from rich.text import Text

import time

MOTOR_IDS = tuple(range(1, 7))
TEMPERATURE_SCALE = 70
LOAD_SCALE = 100
MAX_DATA_AGE = 1.0
HISTORY_LENGTH = 150


class MotorGauge(Horizontal):
    DEFAULT_CSS = """
    MotorGauge {
        height: 1;
        width: 100%;
    }

    MotorGauge .gauge_name {
        width: 4;
    }

    MotorGauge ProgressBar {
        width: 1fr;
    }

    MotorGauge .gauge_value {
        width: 9;
        content-align: right middle;
    }
    """

    def __init__(self, motor_id, total, unit, **kwargs):
        """
        int, float, str, **kwargs --> None

        Set the motor ID, bar scale and display unit.
        """
        super().__init__(**kwargs)

        self.motor_id = motor_id
        self.total = total
        self.unit = unit

    def compose(self) -> ComposeResult:
        """
        None --> ComposeResult

        Build one motor gauge with its label, bar and value.
        """
        yield Static(f"M{self.motor_id}", classes="gauge_name")
        yield ProgressBar(total=self.total, show_eta=False, show_percentage=False)
        yield Static("-", classes="gauge_value")

    def set_value(self, value):
        """
        float | None --> None

        Update the gauge magnitude and label, or clear them when no reading is available.
        """
        bar = self.query_one(ProgressBar)
        label = self.query_one(".gauge_value", Static)

        if value is None:
            bar.update(progress=0)
            label.update("-")
        else:
            progress = max(0, min(self.total, abs(value)))
            bar.update(progress=progress)

            label.update(f"{value:.0f} {self.unit}")


class StatsView(Vertical):
    DEFAULT_CSS = """

    StatsView {
        height: auto;
        width: 100%;
    }

    StatsView #stats_title {
        height: 3;
        text-style: bold;
        color: $foreground;
        border-bottom: solid $primary;
    }

    StatsView .section_title {
        height: 2;
        margin-top: 1;
        text-style: bold;
    }

    StatsView #program_information {
        height: auto;
        padding: 1 0;
    }

    StatsView #monitor_information {
        height: auto;
        padding: 0 0 1 0;
    }

    StatsView #motor_table {
        height: 8;
        width: 100%;
        margin-bottom: 1;
    }

    StatsView #gauges_container {
        height: auto;
        width: 100%;
    }

    StatsView .gauge_panel {
        width: 1fr;
        height: auto;
        padding: 0 1;
        border: solid $primary;
    }

    StatsView .panel_title {
        height: 2;
        text-style: bold;
    }

    StatsView .history_graph {
        height: 5;
        width: 100%;
        border: solid $primary;
        color: $primary;
    }

    StatsView #monitor_error {
        height: auto;
        color: $error;
    }

    """

    COLUMNS = (
        ("Motor", "motor", 5),
        ("Position", "position", 8),
        ("Speed", "speed", 10),
        ("Load", "load", 8),
        ("Voltage", "voltage", 8),
        ("Temp.", "temperature", 7),
        ("Current", "current", 9),
        ("Torque", "torque", 6),
        ("Error", "error", 7)
    )

    def __init__(self, **kwargs):
        """
        **kwargs --> None

        Keep separate current and temperature histories for the active session.
        """
        super().__init__(**kwargs)

        self.current_history = deque(maxlen=HISTORY_LENGTH)
        self.temperature_history = deque(maxlen=HISTORY_LENGTH)
        self._session_dir = None
        self._last_sample = None

    def compose(self) -> ComposeResult:
        """
        None --> ComposeResult

        Build the motor table, temperature and load gauges, and history graphs.
        """
        yield Static("Project statistics", id="stats_title")
        yield Static("Program information", classes="section_title")
        yield Static("No active program", id="program_information")
        yield Static("Live monitoring", classes="section_title")
        yield Static("No telemetry available", id="monitor_information")
        yield Static("", id="monitor_error")
        yield Static("Motor telemetry", classes="section_title")
        yield DataTable(id="motor_table", zebra_stripes=True, show_cursor=False)

        with Horizontal(id="gauges_container"):
            with Vertical(classes="gauge_panel"):
                yield Static("Motor temperatures", classes="panel_title")

                for m in MOTOR_IDS:
                    yield MotorGauge(m, TEMPERATURE_SCALE, "C", id=f"temperature_{m}")

            with Vertical(classes="gauge_panel"):
                yield Static("Motor loads", classes="panel_title")

                for m in MOTOR_IDS:
                    yield MotorGauge(m, LOAD_SCALE, "%", id=f"load_{m}")

        yield Static("Total motor current", id="current_title", classes="section_title")
        yield Sparkline([], id="current_graph", classes="history_graph")
        yield Static("Maximum motor temperature", id="temperature_title", classes="section_title")
        yield Sparkline([], id="temperature_graph", classes="history_graph")

    def on_mount(self):
        """
        None --> None

        Set up the table columns and one row per motor.
        """
        table = self.query_one("#motor_table", DataTable)

        for label, key, width in self.COLUMNS:
            table.add_column(label, key=key, width=width)

        for m in MOTOR_IDS:
            table.add_row(f"M{m}", "-", "-", "-", "-", "-", "-", "-", "-", key=str(m))

    def update_data(self, manager):
        """
        ProgramManager --> None

        Refresh the panel from the current program session. Discard readings older than MAX_DATA_AGE.
        """
        self.update_program_information(manager)

        if manager.session_dir != self._session_dir:
            self._session_dir = manager.session_dir

            self.clear_history()

            self.clear_motor_data()

        if manager.active_program is None:
            self.show_unavailable("No active program")

            return

        data = read_telemetry(manager.session_dir)

        if data is None:
            self.show_unavailable("Waiting for telemetry")

            return

        age = (time.monotonic() - data["monotonic_timestamp"])

        if age > MAX_DATA_AGE:
            self.show_unavailable("Telemetry data is outdated")

            return

        statistics = data["monitor"]
        states = data["motors"]

        self.update_monitor_information(statistics, age)

        if (not statistics["running"] or statistics["paused"]):
            self.clear_motor_data()

            return

        valid = {}

        for m in MOTOR_IDS:
            state = states.get(str(m))

            if state is not None:
                age_mes = (time.perf_counter() - state["monotonic_timestamp"])

                if age_mes > MAX_DATA_AGE:
                    state = None

            self.update_motor(m, state)

            if state is not None:
                valid[m] = state

        self.update_history(valid)

    def update_program_information(self, manager):
        """
        ProgramManager --> None

        Display the active and queued programs and supervisor status.
        """
        active = manager.active_program or "None"
        pending = manager.pending_program or "None"

        self.query_one(
            "#program_information",
            Static
        ).update(
            Text(
                f"Active program: {active}\n"
                f"Program status: {manager.status}\n"
                f"Pending program: {pending}"
            )
        )

    def update_monitor_information(self, statistics, age):
        """
        dict, float --> None

        Display the monitor status and read timing. Age is given in seconds.
        """
        if not statistics["running"]:
            status = "STOPPED"
        elif statistics["paused"]:
            status = "PAUSED"
        else:
            status = "RUNNING"

        freq_req = statistics["requested_frequency"]
        freq_mes = statistics["actual_frequency"]
        dt_cycle = statistics["cycle_duration"]
        cycles = statistics["cycle_count"]

        self.query_one(
            "#monitor_information",
            Static
        ).update(
            Text(
                f"Monitor status: {status}\n"
                f"Requested frequency: {freq_req:.1f} Hz\n"
                f"Actual frequency: {freq_mes:.1f} Hz\n"
                f"Acquisition duration: {dt_cycle * 1000:.1f} ms\n"
                f"Publication age: {age * 1000:.0f} ms\n"
                f"Acquisition cycles: {cycles}"
            )
        )

        error = statistics.get("last_error")
        err_widget = self.query_one("#monitor_error", Static)

        if error is not None:
            err_widget.update(Text(f"Monitor error: {error['message']}"))
        else:
            err_widget.update("")

    def update_motor(self, motor_id, state):
        """
        int, dict | None --> None

        Fill one motor row with the encoder and electrical readings. Clear it if the state is missing.
        """
        table = self.query_one("#motor_table", DataTable)
        row_key = str(motor_id)

        if state is None:
            for _, col_key, _ in self.COLUMNS[1:]:
                table.update_cell(row_key, col_key, "-")

            self.update_gauges(motor_id, None, None)

            return

        torque = state.get("torque_enabled")

        if torque is None:
            torque_label = "-"
        else:
            torque_label = "ON" if torque else "OFF"

        error = state.get("error", 0)
        error_label = Text(str(error), style="red" if error != 0 else "")
        values = {
            "position": str(state["position"]),
            "speed": f"{state['speed_deg_s']:.1f} d/s",
            "load": f"{state['load']:.1f}%",
            "voltage": f"{state['voltage']:.1f} V",
            "temperature": f"{state['temperature']} C",
            "current": f"{state['current']:.3f} A",
            "torque": torque_label,
            "error": error_label
        }

        for column, value in values.items():
            table.update_cell(row_key, column, value)

        self.update_gauges(motor_id, state["temperature"], state["load"])

    def update_gauges(self, motor_id, temperature, load):
        """
        int, float | None, float | None --> None

        Update the temperature and load bars for one motor.
        """
        self.query_one(f"#temperature_{motor_id}", MotorGauge).set_value(temperature)

        self.query_one(f"#load_{motor_id}", MotorGauge).set_value(load)

    def update_history(self, states):
        """
        dict --> None

        Append the total absolute motor current and highest temperature for each new complete sample.
        """
        if len(states) != len(MOTOR_IDS):
            self.clear_history()

            return

        sample = tuple(states[m]["monotonic_timestamp"] for m in MOTOR_IDS)

        if sample == self._last_sample:
            return

        self._last_sample = sample
        I_tot = sum(abs(state["current"]) for state in states.values())
        T_max = max(state["temperature"] for state in states.values())

        self.current_history.append(I_tot)

        self.temperature_history.append(T_max)

        self.query_one("#current_graph", Sparkline).data = list(self.current_history)
        self.query_one("#temperature_graph", Sparkline).data = list(self.temperature_history)

        self.query_one("#current_title", Static).update(f"Total motor current: {I_tot:.3f} A")

        self.query_one("#temperature_title", Static).update(f"Maximum motor temperature: {T_max} C")

    def clear_history(self):
        """
        None --> None

        Reset the two history buffers and their displayed graphs.
        """
        self.current_history.clear()

        self.temperature_history.clear()

        self._last_sample = None
        self.query_one("#current_graph", Sparkline).data = []
        self.query_one("#temperature_graph", Sparkline).data = []

        self.query_one("#current_title", Static).update("Total motor current: -")

        self.query_one("#temperature_title", Static).update("Maximum motor temperature: -")

    def clear_motor_data(self):
        """
        None --> None

        Clear the six motor rows, gauges and history.
        """
        for m in MOTOR_IDS:
            self.update_motor(m, None)

        self.clear_history()

    def show_unavailable(self, message):
        """
        str --> None

        Show why telemetry is unavailable and clear the old readings.
        """
        self.query_one("#monitor_information", Static).update(Text(message))

        self.query_one("#monitor_error", Static).update("")

        self.clear_motor_data()
