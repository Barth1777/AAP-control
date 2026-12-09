"""
-- AAP by Barth with SO-100 arm by LEROBOT --

GitHub repestory : https://github.com/Barth1777/AAP-control

update : 09/05/2025, 07/12/2026

Record the rest position of the arm and save it in config.py.

"""

from feurt_driver import FEURTDriver
from config import MOTOR_LIMITS
from core.functions import validate_position
from utils.error_handler import handle_error

from pathlib import Path
from pprint import pformat

import ast
import shutil
import tempfile
import os

CONFIG_PATH = Path(__file__).resolve().parent.parent / "config.py"


def save_home_position(positions):
    """
    dict[int, int] --> None

    Save the six encoder positions in HOME_POSITION. Back up config.py and
    replace only that assignment.
    """

    if set(positions) != set(MOTOR_LIMITS):
        raise ValueError("Invalid motor list")

    for m, p in positions.items():
        validate_position(m, p)
    source = CONFIG_PATH.read_text(encoding="utf-8")
    tree = ast.parse(source)
    matches = [
        node for node in tree.body
        if isinstance(node, ast.Assign)
        and any(
            isinstance(target, ast.Name)
            and target.id == "HOME_POSITION"
            for target in node.targets
        )
    ]

    if len(matches) != 1:
        raise RuntimeError(
            "Cannot identify HOME_POSITION in config.py"
        )
    node = matches[0]
    lines = source.splitlines(keepends=True)
    new_block = (
        "HOME_POSITION = "
        + pformat(positions, sort_dicts=True)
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
    print("[OK] Home position saved in config.py")
    print(f"[INFO] Backup available: {backup_path}")


def main(driver):
    """
    FEURTDriver --> None

    Release torque so the arm can be placed by hand, read the six positions and
    ask before saving them.
    """
    print("[INFO] HOME POSITION CONFIGURATION")
    print("-" * 60)
    input(
        "[WARNING] Support the arm before releasing torque. "
        "Press Enter to continue."
    )
    driver.relax_all()
    input(
        "Set the arm to its home position "
        "and press Enter: "
    )
    P = {}

    for m in sorted(MOTOR_LIMITS):
        p = driver.read_position(m, message=False)
        validate_position(m, p)
        P[m] = p
    print("\nHOME_POSITION = {")

    for m, p in P.items():
        print(f"    {m}: {p},")
    print("}")

    while True:
        ans = input(
            "\nSave home position in config.py? (y/n): "
        ).strip().lower()

        if ans in ("y", "yes", "o", "oui"):
            save_home_position(P)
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
