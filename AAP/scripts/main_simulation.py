"""
-- AAP by Barth with SO-100 arm by LEROBOT --

GitHub repestory : https://github.com/Barth1777/AAP-control

update : 09/05/2025, 07/12/2026

Select a recorded movement and replay it in MuJoCo without moving the real arm.

"""

import sys
import time
import shutil
import subprocess

from pathlib import Path

from core.program_control import (
    check_stop,
    controlled_input,
    StopRequested
)

ROOT = Path(__file__).resolve().parent.parent

DATA_FOLDER = ROOT / "data"


def simulation(filepath):
    """
    str | Path --> None

    Open the CSV in the MuJoCo process. Use mjpython on macOS and close the
    child process if AAP requests a stop.
    """
    check_stop()

    if sys.platform == "darwin":
        exe = shutil.which("mjpython")

        if exe is None:
            raise RuntimeError("mjpython not found")
    else:
        exe = sys.executable
    print("[INFO] Launching virtual simulation")
    proc = subprocess.Popen(
        [
            exe,
            "-m",
            "core.simulation",
            str(filepath)
        ],
        cwd=ROOT
    )

    try:
        while proc.poll() is None:
            check_stop()
            time.sleep(0.1)

        if proc.returncode != 0:
            raise RuntimeError("Simulation failed")
    finally:
        if proc.poll() is None:
            proc.terminate()

            try:
                proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()


def main():
    """
    None --> None

    List the saved movements and let the user choose which one to simulate.
    Ignore the temporary acquisition file.
    """
    while True:
        check_stop()
        DATA_FOLDER.mkdir(exist_ok=True)
        recordings = sorted(
            file for file in DATA_FOLDER.glob("*.csv")
            if file.name != "temp_acquisition.csv"
        )
        print("\n=== SIMULATION ===")

        if not recordings:
            print("[INFO] No recordings found")
            return

        for i, file in enumerate(recordings, start=1):
            print(f"{i}. {file.stem}")
        print("0. Exit")
        choice = controlled_input(
            "\nSelect a movement: "
        ).strip()

        try:
            i = int(choice)
        except ValueError:
            print("Invalid choice")
            continue

        if i == 0:
            return

        if not 1 <= i <= len(recordings):
            print("Invalid choice")
            continue
        simulation(recordings[i - 1])


if __name__ == "__main__":
    try:
        main()
    except StopRequested:
        print("\n[INFO] Simulation stopped")
    except KeyboardInterrupt:
        print("\n[INFO] Simulation interrupted")
    except Exception as error:
        print(f"[ERROR] {error}")
        sys.exit(1)
