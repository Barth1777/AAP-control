"""
-- AAP by Barth with SO-100 arm by LEROBOT --

GitHub repestory : https://github.com/Barth1777/AAP-control

update : 09/05/2025, 07/12/2026

Textual interface for launching arm programs and displaying live motor data and the MuJoCo twin.

"""
from textual.app import App, ComposeResult
from textual.screen import ModalScreen
from textual.widgets import Button, Static, Markdown
from textual.containers import Horizontal, Vertical, VerticalScroll
from textual.theme import Theme
from textual import events
from core.program_manager import ProgramManager
from core.stats_view import StatsView
from core.visualization_view import (VisualizationView, REFRESH_PERIOD)
from core.visualization_manager import VisualizationManager
import time

from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parent
README_PATH = ROOT / "README.md"

class SettingsMenu(ModalScreen):
    CSS = """
    SettingsMenu {
        align: right top;
        background: $background 40%;
    }

    #settings_menu {
        width: 30;
        height: auto;
        margin: 3 1 0 0;
        padding: 1;
        background: $surface;
        border: solid $primary;
    }

    #settings_menu Button {
        width: 100%;
        margin-bottom: 1;
    }
    """

    BINDINGS = [
        ("escape", "cancel", "Close")
    ]

    def compose(self) -> ComposeResult:
        """
        None --> ComposeResult

        Build the settings or theme menu buttons.
        """
        with Vertical(id="settings_menu"):
            yield Button("Theme", id="theme")
            yield Button("Quit", id="quit")
            yield Button("Program list", id="programs")
            yield Button("Set home", id="set_home")
            yield Button("Calibrate", id="calibrate")
            yield Button("Test PID", id="pid")

    def on_button_pressed(self, event: Button.Pressed):
        """
        Button.Pressed --> None

        Return the selected button ID to the menu callback.
        """
        event.stop()
        self.dismiss(event.button.id)

    def on_click(self, event: events.Click):
        """
        events.Click --> None

        Dismiss the menu if the click falls outside its region.
        """
        menu = self.query_one("#settings_menu")

        if not menu.region.contains(event.screen_x, event.screen_y):
            event.stop()
            self.dismiss(None)

    def action_cancel(self):
        """
        None --> None

        Close the menu without selecting an option.
        """
        self.dismiss(None)

class ThemeMenu(ModalScreen):
    CSS = """
    ThemeMenu {
        align: right top;
        background: $background 40%;
    }

    #theme_menu {
        width: 30;
        height: auto;
        margin: 3 1 0 0;
        padding: 1;
        background: $surface;
        border: solid $primary;
    }

    #theme_menu Button {
        width: 100%;
        margin-bottom: 1;
    }
    """

    BINDINGS = [
        ("escape", "cancel", "Close")
    ]

    def compose(self) -> ComposeResult:
        """
        None --> ComposeResult

        Build the settings or theme menu buttons.
        """
        with Vertical(id="theme_menu"):
            yield Button("Light", id="aap-light")

            yield Button("Dark", id="aap-dark")

    def on_button_pressed(self, event: Button.Pressed):
        """
        Button.Pressed --> None

        Return the selected button ID to the menu callback.
        """
        event.stop()
        self.dismiss(event.button.id)

    def on_click(self, event: events.Click):
        """
        events.Click --> None

        Dismiss the menu if the click falls outside its region.
        """
        menu = self.query_one("#theme_menu")

        if not menu.region.contains(event.screen_x, event.screen_y):
            event.stop()
            self.dismiss(None)

    def action_cancel(self):
        """
        None --> None

        Close the menu without selecting an option.
        """
        self.dismiss(None)

class AAP(App):
    TITLE = "AAP - Automated Arm Project"

    ENABLE_COMMAND_PALETTE = False

    CSS = """

    Screen {
        background: $background;
        layout: vertical;
    }

    /* TOP BAR */

    #top_bar {
        height: 3;
        background: $surface;
        border-bottom: solid $primary;
    }

    #home_button {
        width: 9;
        min-width: 9;
    }

    #app_title {
        width: 1fr;
        height: 3;
        content-align: center middle;
        text-style: bold;
        color: $foreground;
    }

    #settings_button {
        width: 12;
        min-width: 12;
    }

    /* MAIN LAYOUT */

    #workspace {
        height: 1fr;
    }

    /* CONTROL PANEL */

    #control_panel {
        width: 30;
        height: 100%;
        border-right: solid $primary;
        background: $surface;
        padding: 1;
    }

    #control_title {
        height: 3;
        content-align: center middle;
        text-style: bold;
        border-bottom: solid $primary;
    }

    #control_scroll {
        height: 1fr;
        padding-top: 1;
    }

    #control_scroll Button {
        width: 100%;
        margin-bottom: 1;
    }

    #relax_container {
        height: auto;
        border-top: solid $primary;
        padding-top: 1;
    }

    #relax {
        width: 100%;
        background: #CC3333;
        color: #FFFFFF;
    }

    /* MAIN DISPLAY */

    #main_panel {
        width: 1fr;
        height: 100%;
    }

    #page_scroll {
        height: 1fr;
        padding: 1 2;
    }

    #page_content {
        width: 100%;
        height: auto;
    }

    /* BOTTOM BUTTONS */

    #bottom_bar {
        height: 4;
        align: right middle;
        padding: 0 1;
        border-top: solid $primary;
    }

    #bottom_bar Button {
        margin-left: 1;
        width: auto;
        min-width: 12;
    }

    """

    MODULES = {
        "manual": "scripts.main_manual_control",
        "follow": "scripts.follow",
        "zero": "scripts.main_0",
        "relax": "scripts.main_relax",
        "set_home": "scripts.main_set_0",
        "calibrate": "scripts.main_calibrate",
        "pid": "tests.test_pid",
        "simulation": "scripts.main_simulation"

    }

    def compose(self) -> ComposeResult:
        """
        None --> ComposeResult

        Build the navigation, control panel, README, statistics and twin status widgets.
        """
        with Horizontal(id="top_bar"):
            yield Button("Home", id="home_button")

            yield Static("AAP - Automated Arm Project", id="app_title")

            yield Button("Settings", id="settings_button")

        with Horizontal(id="workspace"):
            with Vertical(id="control_panel"):
                yield Static("Control Panel", id="control_title")

                with VerticalScroll(id="control_scroll"):
                    """yield Button(
                        "Test Program 1",
                        id="test_1"
                    )

                    yield Button(
                        "Test Program 2",
                        id="test_2"
                    )"""

                    yield Button("Manual control", id="manual")

                    yield Button("Simulation", id="simulation")

                    yield Button("Record / Play", id="follow")

                    yield Button("Return to home", id="zero")

                with Vertical(id="relax_container"):
                    yield Button("Relax All", id="relax", variant="error")

            with Vertical(id="main_panel"):
                with VerticalScroll(id="page_scroll"):
                    yield Markdown("", id="page_content")

                    yield StatsView(id="stats_view")

                    yield VisualizationView(id="visualization_view")

                with Horizontal(id="bottom_bar"):
                    yield Button("Visualization", id="visualization")

                    yield Button("Stats", id="stats")

    def on_mount(self):
        """
        None --> None

        Create the managers, set the refresh timers and themes, and start idle monitoring.
        """
        self.current_page = "home"

        self.set_interval(0.2, self.update_stats)

        self.program_manager = ProgramManager()
        self.visualization_manager = VisualizationManager()

        self.set_interval(0.1, self.update_program_manager)

        self.register_theme(
            Theme(
                name="aap-dark",
                primary="#808080",
                secondary="#606060",
                accent="#FFFFFF",
                foreground="#FFFFFF",
                background="#000000",
                surface="#101010",
                panel="#202020",
                success="#808080",
                warning="#A0A0A0",
                error="#CC3333",
                dark=True
            )
        )

        self.register_theme(
            Theme(
                name="aap-light",
                primary="#606060",
                secondary="#808080",
                accent="#000000",
                foreground="#000000",
                background="#FFFFFF",
                surface="#F5F5F5",
                panel="#E5E5E5",
                success="#606060",
                warning="#808080",
                error="#CC3333",
                dark=False
            )
        )

        self.theme = "aap-dark"

        self.current_page = "home"

        self.query_one("#stats_view", StatsView).display = False

        self.query_one("#visualization_view", VisualizationView).display = False

        self.set_interval(REFRESH_PERIOD, self.update_visualization)

        self.show_home()
        self.program_manager.start_idle()

    def on_unmount(self):
        """
        None --> None

        Close the external viewer when Textual unmounts the application.
        """
        if hasattr(self, "visualization_manager"):
            self.visualization_manager.close()

    def show_visualization(self):
        """
        None --> None

        Show the twin status page and open MuJoCo using the current telemetry session.
        """
        self.current_page = "visualization"

        screen = self.screen_stack[0]

        screen.query_one("#page_content", Markdown).display = False

        screen.query_one("#stats_view", StatsView).display = False

        view = screen.query_one("#visualization_view", VisualizationView)

        view.display = True

        try:
            self.visualization_manager.start()

            self.visualization_manager.update_source(
                self.program_manager.session_dir,
                self.program_manager.active_program
            )
        except Exception as error:
            self.notify(str(error), severity="error")

        view.update_data(self.program_manager, self.visualization_manager)

        screen.query_one("#page_scroll", VerticalScroll).scroll_home(animate=False)

    def update_visualization(self):
        """
        None --> None

        Keep the viewer connected to the active session even when its status page is
        hidden.
        """
        if self.visualization_manager.is_running():
            self.visualization_manager.update_source(
                self.program_manager.session_dir,
                self.program_manager.active_program
            )

        if self.current_page != "visualization":
            return

        view = self.screen_stack[0].query_one("#visualization_view", VisualizationView)

        view.update_data(self.program_manager, self.visualization_manager)

    def hide_visualization(self):
        """
        None --> None

        Hide the twin status widget without stopping MuJoCo.
        """
        view = self.screen_stack[0].query_one("#visualization_view", VisualizationView)

        view.display = False

    def show_page(self, content):
        """
        str --> None

        Display a Markdown page instead of the live widgets.
        """
        self.hide_visualization()

        self.query_one("#stats_view", StatsView).display = False

        markdown = self.query_one("#page_content", Markdown)

        markdown.display = True

        markdown.update(content)

        self.query_one("#page_scroll", VerticalScroll).scroll_home(animate=False)

    def show_home(self):
        """
        None --> None

        Show the project README, or the built-in page if the file is absent.
        """
        self.current_page = "home"

        if README_PATH.exists():
            content = README_PATH.read_text(encoding="utf-8")
        else:
            content = """
# AAP - Automated Arm Project

Python control environment for the SO-100 robotic arm.

## Project overview

This project provides an independent control system
for the SO-100 robotic arm.

Create a README.md file to customize this page.
"""

        self.show_page(content)

    def show_stats(self):
        """
        None --> None

        Display the live motor statistics and refresh them from the active program.
        """
        self.current_page = "stats"

        self.hide_visualization()

        self.current_page = "stats"

        self.query_one("#page_content", Markdown).display = False

        stats_view = self.query_one("#stats_view", StatsView)

        stats_view.display = True

        stats_view.update_data(self.program_manager)

        self.query_one("#page_scroll", VerticalScroll).scroll_home(animate=False)

    def update_stats(self):
        """
        None --> None

        Refresh motor statistics only while the stats page is displayed.
        """
        if self.current_page != "stats":
            return

        stats_view = self.screen_stack[0].query_one("#stats_view", StatsView)

        stats_view.update_data(self.program_manager)

    def show_programs(self):
        """
        None --> None

        List Python files relative to the project root, ignoring virtual environments and
        cache folders.
        """
        self.current_page = "programs"

        ignored_dirs = {
            "__pycache__",
            ".git",
            ".venv",
            "venv",
            "env"
        }

        files = []

        for path in ROOT.rglob("*.py"):
            rel_path = path.relative_to(ROOT)

            if any(part in ignored_dirs for part in rel_path.parts):
                continue

            files.append(rel_path.as_posix())

        files.sort()

        content = "# Program list\n\n"

        content += f"**Python files: {len(files)}**\n\n"

        for name in files:
            content += f"- `{name}`\n"

        self.show_page(content)

    def open_settings(self):
        """
        None --> None

        Open the settings menu with its selection callback.
        """
        self.push_screen(SettingsMenu(), self.handle_settings)

    def handle_settings(self, choice):
        """
        str | None --> None

        Dispatch a settings choice to the theme menu, program list, shutdown or motor
        script.
        """
        if choice is None:
            return

        if choice == "theme":
            self.push_screen(ThemeMenu(), self.handle_theme)
        elif choice == "quit":
            self.action_quit()
        elif choice == "programs":
            self.show_programs()
        elif choice in self.MODULES:
            self.run_script(self.MODULES[choice])

    def handle_theme(self, choice):
        """
        str | None --> None

        Apply one of the two AAP themes.
        """
        if choice in ("aap-light", "aap-dark"):
            self.theme = choice

    def on_button_pressed(self, event: Button.Pressed):
        """
        Button.Pressed --> None

        Route the main navigation and motor command buttons.
        """
        action = event.button.id

        if action == "home_button":
            self.show_home()
        elif action == "settings_button":
            self.open_settings()
        elif action == "stats":
            self.show_stats()
        elif action == "visualization":
            self.show_visualization()
        elif action in self.MODULES:
            self.run_script(self.MODULES[action])

    def run_script(self, module):
        """
        str --> None

        Pass the selected module to the program manager and display launch errors.
        """
        try:
            self.program_manager.launch(module)
        except Exception as error:
            self.notify(str(error), severity="error")

    def update_program_manager(self):
        """
        None --> None

        Poll the program manager and report changes. Exit only after the active program
        stops.
        """
        manager = self.program_manager

        status_prev = manager.get_status()

        try:
            manager.update()
        except Exception as error:
            self.notify(str(error), severity="error")

            return

        status_now = manager.get_status()

        if manager.shutdown_requested:
            if not manager.is_running():
                self.exit()

            return

        if status_prev != status_now:
            if status_now["status"] == "ERROR":
                self.notify("Program ended with an error", severity="error")
            elif status_now["status"] == "IDLE":
                self.notify("Program finished")
            elif status_now["status"] == "RUNNING":
                if not manager.is_idle_monitoring():
                    self.notify(f"Started {manager.active_program}")

    def action_quit(self):
        """
        None --> None

        Close MuJoCo and request a supervised shutdown before leaving Textual.
        """
        self.visualization_manager.close()

        self.program_manager.request_shutdown()

        if self.program_manager.is_running():
            self.notify("Waiting for the active program to finish")
        else:
            self.exit()

if __name__ == "__main__":
    AAP().run()
