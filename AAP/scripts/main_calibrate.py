"""
-- AAP by Barth with SO-100 arm by LEROBOT --

GitHub repestory : https://github.com/Barth1777/AAP-control

update : 09/05/2025, 07/12/2026

Record the two mechanical ends and center of each motor from the terminal.

"""
from feurt_driver import FEURTDriver
from config import MOTOR_LIMITS
from utils.error_handler import handle_error

from pathlib import Path
from pprint import pformat

import ast
import shutil
import tempfile
import os
import time

CONFIG_PATH = Path(__file__).resolve().parent.parent / "config.py"

MOTOR_IDS = sorted(MOTOR_LIMITS)


def save_calibration(new_limits):
    """
    dict[int, dict[str, int]] --> None

    Replace the MOTOR_LIMITS assignment in config.py after keeping the other
    motor settings. Back up the old file before replacing it.
    """
    source = CONFIG_PATH.read_text(encoding="utf-8")
    tree = ast.parse(source)
    matches = [
        node for node in tree.body
        if isinstance(node, ast.Assign)
        and any(
            isinstance(target, ast.Name)
            and target.id == "MOTOR_LIMITS"
            for target in node.targets
        )
    ]

    if len(matches) != 1:
        raise RuntimeError(
            "Cannot identify MOTOR_LIMITS in config.py"
        )
    node = matches[0]
    limits = {
        m: dict(MOTOR_LIMITS[m])
        for m in MOTOR_IDS
    }

    for m in MOTOR_IDS:
        limits[m].update(
            new_limits[m]
        )
    lines = source.splitlines(keepends=True)
    new_block = (
        "MOTOR_LIMITS = "
        + pformat(limits, sort_dicts=False)
        + "\n"
    )
    lines[node.lineno - 1:node.end_lineno] = [new_block]
    new_source = "".join(lines)
    ast.parse(new_source)
    backup_path = CONFIG_PATH.with_suffix(".py.bak")
    shutil.copy2(CONFIG_PATH, backup_path)
    tmp_path = None

    try:
        with tempfile.NamedTemporaryFile(
            mode="w",
            encoding="utf-8",
            dir=CONFIG_PATH.parent,
            delete=False
        ) as file:
            tmp_path = file.name
            file.write(new_source)
        os.replace(tmp_path, CONFIG_PATH)
    finally:
        if tmp_path and os.path.exists(tmp_path):
            os.remove(tmp_path)
    print("[OK] Calibration saved in config.py")
    print(f"[INFO] Backup available: {backup_path}")


def calibrate_motor(driver, motor_id):
    """
    FEURTDriver, int --> dict[str, int]

    Read the left end, right end and center in encoder steps. Keep the
    left/right convention even when the motor is mounted in reverse.
    """
    print("\n" + "=" * 60)
    print(f"[INFO] Motor calibration: {motor_id}")
    print("[INFO] Press Ctrl+C to stop live display")

    try:
        while True:
            pos = driver.read_position(motor_id, message=False)
            print(
                f"\rMotor {motor_id} position: {pos:4d}",
                end="",
                flush=True
            )
            time.sleep(0.1)
    except KeyboardInterrupt:
        print("\n[INFO] Capturing positions")

    while True:
        input("Set motor to its LEFT END and press Enter")
        p_left = driver.read_position(motor_id)
        input("Set motor to its RIGHT END and press Enter")
        p_right = driver.read_position(motor_id)
        input("Set motor to its CENTER and press Enter")
        p0 = driver.read_position(motor_id)
        p_min = min(p_left, p_right)
        p_max = max(p_left, p_right)

        if not 0 <= p_min < p_max <= 4095:
            print("[ERROR] Invalid motor limits")
            print("[INFO] Repeat calibration")
            continue

        if not p_min < p0 < p_max:
            print("[ERROR] Center outside motor limits")
            print("[INFO] Repeat calibration")
            continue
        print(f"[INFO] Motor {motor_id} recorded")
        print(f"Min:    {p_left}")
        print(f"Max:    {p_right}")
        print(f"Center: {p0}")
        print(f"Range:  {p_max - p_min} steps")
        return {
            "min": p_left,
            "max": p_right,
            "center": p0
        }


def main(driver):
    """
    FEURTDriver --> None

    Release torque, calibrate each motor by hand and ask before writing the new
    limits to config.py.
    """
    print("[INFO] CALIBRATION MODE")
    print("-" * 60)
    input(
        "[WARNING] Support the arm before releasing torque. "
        "Press Enter to continue."
    )
    driver.relax_all()
    calib = {}

    for m in MOTOR_IDS:
        calib[m] = calibrate_motor(
            driver,
            m
        )
    print("\n" + "=" * 60)
    print("[INFO] CALIBRATION COMPLETED")
    print("=" * 60)
    print(
        f"{'Motor':<10}"
        f"{'Min':<10}"
        f"{'Max':<10}"
        f"{'Center':<10}"
    )

    for m, limits in calib.items():
        print(
            f"{m:<10}"
            f"{limits['min']:<10}"
            f"{limits['max']:<10}"
            f"{limits['center']:<10}"
        )

    while True:
        ans = input(
            "\nSave calibration in config.py? (y/n): "
        ).strip().lower()

        if ans in ("y", "yes", "o", "oui"):
            save_calibration(calib)
            break
        elif ans in ("n", "no", "non"):
            print("[INFO] Configuration unchanged")
            break
        else:
            print("[WARNING] Invalid choice")


if __name__ == "__main__":
    driver = None

    try:
        driver = FEURTDriver(configure=False)
        main(driver)
    except (Exception, KeyboardInterrupt) as error:
        handle_error(error, driver)
    finally:
        if driver is not None:
            driver.close()
