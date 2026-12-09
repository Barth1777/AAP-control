"""
-- AAP by Barth with SO-100 arm by LEROBOT --

GitHub repestory : https://github.com/Barth1777/AAP-control

update : 09/05/2025, 07/12/2026

Textual panel showing the digital twin status and its current telemetry source.

"""

from textual.app import ComposeResult
from textual.containers import Vertical
from textual.widgets import Static

REFRESH_PERIOD = 0.2


class VisualizationView(Vertical):
    DEFAULT_CSS = """
    VisualizationView {
        width: 100%;
        height: auto;
        padding: 1;
    }

    #visualization_title {
        height: 3;
        text-style: bold;
        border-bottom: solid $primary;
    }

    #visualization_status {
        height: auto;
        padding-top: 2;
    }

    #visualization_source {
        height: auto;
        padding-top: 1;
    }

    #visualization_information {
        height: auto;
        padding-top: 2;
        color: $text-muted;
    }
    """

    def compose(self) -> ComposeResult:
        """
        None --> ComposeResult

        Build the status panel for the external MuJoCo window.
        """
        yield Static("Digital Twin", id="visualization_title")
        yield Static("Visualization stopped", id="visualization_status")
        yield Static("Data from: None", id="visualization_source")
        yield Static("", id="visualization_information")

    def update_data(self, program_manager, visualization_manager):
        """
        ProgramManager, VisualizationManager --> None

        Refresh the displayed program, viewer status and log path in case of failure.
        """
        running = visualization_manager.is_running()
        source = program_manager.active_program

        if running:
            status = "Visualization running"
            info = ("The digital twin is displayed " "in an external MuJoCo window.")
        else:
            code = (visualization_manager.get_exit_code())

            if code not in (None, 0):
                status = (f"Visualization error: {code}")
                info = ("Log file: " f"{visualization_manager.log_file}")
            else:
                status = "Visualization stopped"
                info = ("Press Visualization to open " "the MuJoCo window.")

        if not running:
            source = "None"
        elif source is None:
            source = "No active program"

        self.query_one("#visualization_status", Static).update(status)

        self.query_one("#visualization_source", Static).update(f"Data from: {source}")

        self.query_one("#visualization_information", Static).update(info)
