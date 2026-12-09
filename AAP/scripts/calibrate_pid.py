"""
-- AAP by Barth with SO-100 arm by LEROBOT --

GitHub repestory : https://github.com/Barth1777/AAP-control

update : 09/05/2025, 07/12/2026

Tune the PID and deadband of one joint at a time, using its calibrated center.

"""
import ast
import os
import shutil
import sys
import time
import tempfile

from pathlib import Path
from pprint import pformat

from feurt_driver import FEURTDriver
from config import MOTOR_LIMITS

from core.functions import (lock_all, move_all_progressive)

from core.program_control import (StopRequested, check_stop, controlled_input)

CONFIG_PATH = Path(__file__).resolve().parent.parent / "config.py"

AMPLITUDE = 200
SPEED = 50
ACCELERATION = 2

CYCLES = 2
TIMEOUT = 10

MAX_TEMPERATURE = 60
MAX_CURRENT = 2.0

PRESETS = {
    "0": (32, 32, 0, 1),
    "1": (24, 32, 0, 1),
    "2": (16, 32, 0, 1),
    "3": (8, 32, 0, 1),
    "4": (32, 32, 0, 3),
    "5": (32, 32, 0, 5),
    "6": (32, 32, 0, 8),
}

PID_REGISTERS = { 21: "p", 22: "d", 23: "i", 26: "deadband_positive", 27: "deadband_negative" }


def select_motor():
    """
    None --> int | None

    Select a motor from the six joints, or return None to quit.
    """
    check_stop()
    print("\n" + "=" * 60)
    print("MOTOR SELECTION")
    print("=" * 60)
    print("1 - Shoulder rotation")
    print("2 - Shoulder pitch")
    print("3 - Elbow")
    print("4 - Wrist pitch")
    print("5 - Wrist rotation")
    print("6 - Gripper")
    print("Q - Quit program")

    while True:
        choice = controlled_input( "\nSelect motor: " ).strip().lower()
        if choice == "q":
            return None
        if choice in ("1", "2", "3", "4", "5", "6"):
            return int(choice)
        print("[WARNING] Invalid motor ID")


def read_pid(driver, motor_id):
    """
    FEURTDriver, int --> dict[int, int]

    Read the PID and deadband registers of the selected servo.
    """
    return { address: driver.read_register(motor_id, address) for address in PID_REGISTERS }


def write_pid(driver, motor_id, settings):
    """
    FEURTDriver, int, dict[int, int] --> None

    Disable torque before changing EEPROM settings. Relock the EEPROM and check the
    new values.
    """
    driver.set_torque(motor_id, False)
    if driver.read_register(motor_id, 40) != 0:
        raise RuntimeError("Torque is still enabled")
    pid_before = read_pid(driver, motor_id)
    changes = {
        address: value
        for address, value in settings.items()
        if pid_before[address] != value
    }
    if not changes:
        return
    driver.write_register(motor_id, 55, 0)

    try:
        for address, value in changes.items():
            driver.write_register(motor_id, address, value)
    finally:
        driver.write_register(motor_id, 55, 1)
    if read_pid(driver, motor_id) != settings:
        raise RuntimeError("PID verification failed")
    print( f"[OK] Motor {motor_id}: " "PID configuration updated" )


def display_pid(settings):
    """
    dict[int, int] --> None

    Display the PID gains and the two deadband values.
    """
    print(f"P: {settings[21]}")
    print(f"D: {settings[22]}")
    print(f"I: {settings[23]}")
    print(f"Positive deadband: {settings[26]}")
    print(f"Negative deadband: {settings[27]}")


def save_pid_config(motor_id, settings):
    """
    int, dict[int, int] --> None

    Update only the selected motor in MOTOR_PID. Back up config.py before replacing
    it.
    """
    source = CONFIG_PATH.read_text( encoding="utf-8" )
    tree = ast.parse(source)
    pid_node = None

    for node in tree.body:
        if isinstance(node, ast.Assign):
            if (
                len(node.targets) == 1
                and isinstance(node.targets[0], ast.Name)
                and node.targets[0].id == "MOTOR_PID"
            ):
                pid_node = node
                break
    if pid_node is None:
        raise RuntimeError( "MOTOR_PID dictionary not found in config.py" )
    motor_pid = ast.literal_eval(pid_node.value)
    if not isinstance(motor_pid, dict):
        raise RuntimeError( "Invalid MOTOR_PID configuration" )
    if motor_id not in motor_pid:
        raise RuntimeError( "Motor ID missing from MOTOR_PID" )
    motor_pid[motor_id] = {
        name: settings[address]

        for address, name in PID_REGISTERS.items()
    }
    new_block = "MOTOR_PID = " + pformat( motor_pid, width=100, sort_dicts=False ) + "\n"
    lines = source.splitlines(keepends=True)
    lines[pid_node.lineno - 1:pid_node.end_lineno] = [new_block]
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
            prefix="config_",
            suffix=".tmp",
            delete=False
        ) as file:
            tmp_path = Path(file.name)
            file.write(new_source)
            file.flush()
            os.fsync(file.fileno())
        shutil.copymode(CONFIG_PATH, tmp_path)
        os.replace(tmp_path, CONFIG_PATH)
    finally:
        if tmp_path is not None:
            tmp_path.unlink(missing_ok=True)


def move_and_wait(driver, motor_id, target):
    """
    FEURTDriver, int, int --> None

    Command an encoder target and wait until the motor stops within 10 steps of it,
    checking telemetry along the way.
    """
    driver.move_motor(motor_id, target)
    t0 = time.monotonic()

    while True:
        state = driver.read_motor_state(motor_id)
        if state["temperature"] >= MAX_TEMPERATURE:
            raise RuntimeError("Excessive temperature")
        if abs(state["current"]) >= MAX_CURRENT:
            raise RuntimeError("Excessive current")
        if state["error"] != 0:
            raise RuntimeError("Internal motor error")
        dp = target - state["position"]
        print(
            f"\rTarget: {target:4d} | "
            f"Position: {state['position']:4d} | "
            f"Error: {dp:4d} | "
            f"Current: {state['current']:.3f} A | "
            f"Temp: {state['temperature']} C",
            end="",
            flush=True
        )
        if abs(dp) <= 10 and not state["moving"]:
            print()
            return
        if time.monotonic() - t0 > TIMEOUT:
            raise RuntimeError("Movement timeout")
        time.sleep(0.02)


def validate_test_amplitude(motor_id, center):
    """
    int, int --> None

    Check that both ends of the oscillation fit inside the calibrated joint limits.
    """
    limits = MOTOR_LIMITS[motor_id]
    lower = min(limits["min"], limits["max"])
    upper = max(limits["min"], limits["max"])
    p_left = center - AMPLITUDE
    p_right = center + AMPLITUDE
    if not lower <= p_left < p_right <= upper:
        raise RuntimeError( f"Motor {motor_id}: unsafe test amplitude" )


def center_all_motors(driver):
    """
    FEURTDriver --> None

    Check all center positions before locking and moving the joints in the
    specified order.
    """
    print("[INFO] Moving all motors to center position")
    P = { m: MOTOR_LIMITS[m]["center"] for m in MOTOR_LIMITS }

    for m, p in P.items():
        limits = MOTOR_LIMITS[m]
        lower = min(limits["min"], limits["max"])
        upper = max(limits["min"], limits["max"])
        if not lower <= p <= upper:
            raise RuntimeError( f"Motor {m}: invalid center position" )
    lock_all(driver)
    move_all_progressive(driver, P, motor_order=[4,3,2,1,5,6])
    time.sleep(0.5)
    print("[OK] All motors centered")


def oscillation_test(driver, motor_id, center):
    """
    FEURTDriver, int, int --> None

    Run the left-right test around the calibrated center. Ask for support before
    releasing the tested joint.
    """
    validate_test_amplitude(motor_id, center)
    p_left = center - AMPLITUDE
    p_right = center + AMPLITUDE
    driver.write_register(motor_id, 41, ACCELERATION)
    driver.write_register(motor_id, 46, SPEED, size=2)
    driver.set_torque(motor_id, True)

    try:
        for cycle in range(CYCLES):
            print( f"\n[INFO] Cycle {cycle + 1}/{CYCLES}" )
            move_and_wait(driver, motor_id, p_left)
            time.sleep(0.5)
            move_and_wait(driver, motor_id, p_right)
            time.sleep(0.5)
        move_and_wait(driver, motor_id, center)
    except BaseException:
        print( "\n[WARNING] Test interrupted. " "Support the arm before releasing torque." )
        raise
    input( "[WARNING] Support the selected joint " "and press Enter to release its torque" )
    driver.set_torque(motor_id, False)


def menu(motor_id):
    """
    int --> str

    Display the PID presets and read the selected option.
    """
    print("\n" + "=" * 60)
    print(f"PID CONFIGURATION - MOTOR {motor_id}")
    print("=" * 60)

    for key, values in PRESETS.items():
        p, d, i, deadband = values
        print( f"{key} - P={p:2d} D={d:2d} " f"I={i} Deadband={deadband}" )
    print("M - Manual configuration")
    print("Q - Finish motor configuration")
    return input( "\nSelect test: " ).strip().lower()


def manual_configuration():
    """
    None --> tuple[int, int, int, int]

    Read P, D, I and deadband, keeping the values within the experimental ranges.
    """
    p = int(input("P: "))
    d = int(input("D: "))
    i = int(input("I: "))
    deadband = int(input("Deadband: "))
    if not 8 <= p <= 32:
        raise ValueError( "P must be between 8 and 32" )
    if not 16 <= d <= 40:
        raise ValueError( "D must be between 16 and 40" )
    if i != 0:
        raise ValueError( "I must remain zero for these tests" )
    if not 1 <= deadband <= 8:
        raise ValueError( "Deadband must be between 1 and 8" )
    return p, d, i, deadband


def confirm_save(motor_id, settings):
    """
    int, dict[int, int] --> bool

    Ask whether to save the last tested settings in config.py.
    """
    print("\n" + "=" * 60)
    print(f"FINAL PID CONFIGURATION - MOTOR {motor_id}")
    print("=" * 60)
    display_pid(settings)

    while True:
        choice = input( "\nSave these settings to config.py? (y/n): " ).strip().lower()
        if choice == "y":
            return True
        if choice == "n":
            return False
        print("[WARNING] Please enter y or n")


def restore_motion_profile(driver, motor_id, acceleration, speed):
    """
    FEURTDriver, int, int, int --> None

    Restore the original acceleration and speed registers after a test.
    """
    driver.write_register(motor_id, 41, acceleration)
    driver.write_register(motor_id, 46, speed, size=2)
    print("[OK] Original motion profile restored")


def test_motor(driver, motor_id):
    """
    FEURTDriver, int --> None

    Run a tuning session on one joint. Restore the motion profile and revert the
    PID unless the last successful test is explicitly saved. Torque release
    requires confirmation.
    """
    pid_init = read_pid(driver, motor_id)
    acc_init = driver.read_register(motor_id, 41)
    speed_init = driver.read_register(motor_id, 46, 2)
    pid_test = None
    saved = False
    pid_changed = False
    positioning_started = False
    profile_restored = False
    session_completed = False

    try:
        print(f"\n[INFO] Motor selected: {motor_id}")
        print("\n[INFO] Original settings")
        display_pid(pid_init)
        print( "\n[WARNING] Support the arm before testing." )
        print( "[WARNING] Keep all joints clear." )
        input("Press Enter when the arm is safe")
        p0 = MOTOR_LIMITS[motor_id]["center"]
        validate_test_amplitude(motor_id, p0)
        print(f"[INFO] Test center: {p0}")
        print(f"[INFO] Left position: {p0 - AMPLITUDE}")
        print(f"[INFO] Right position: {p0 + AMPLITUDE}")

        while True:
            choice = menu(motor_id)
            if choice == "q":
                break

            try:
                if choice == "m":
                    p, d, i, deadband = manual_configuration()
                elif choice in PRESETS:
                    p, d, i, deadband = PRESETS[choice]
                else:
                    print("[WARNING] Invalid choice")
                    continue
            except ValueError as error:
                print(f"[ERROR] {error}")
                continue
            settings = { 21: p, 22: d, 23: i, 26: deadband, 27: deadband }
            print("\n[INFO] Experimental settings")
            display_pid(settings)
            input( "\nPress Enter to center the arm" )
            validate_test_amplitude(motor_id, p0)
            positioning_started = True
            center_all_motors(driver)
            input(
                "[WARNING] Support the selected joint "
                "and press Enter to apply PID settings"
            )
            pid_changed = True
            write_pid(driver, motor_id, settings)
            oscillation_test(driver, motor_id, p0)
            pid_test = settings.copy()
            print("[OK] Test completed")
        if pid_changed:
            restore_motion_profile(driver, motor_id, acc_init, speed_init)
            profile_restored = True
        if pid_test is not None:
            if confirm_save(motor_id, pid_test):
                if read_pid(driver, motor_id) != pid_test:
                    raise RuntimeError( "Final PID verification failed" )
                save_pid_config(motor_id, pid_test)
                saved = True
                print( f"[OK] Motor {motor_id}: " "PID saved to config.py" )
                print( "[OK] New PID settings preserved" )
        session_completed = True
    finally:
        if pid_changed:
            torque = driver.read_register(motor_id, 40)
            if torque != 0:
                input(
                    "[WARNING] Support the selected joint "
                    "and press Enter to restore its configuration"
                )
                driver.set_torque(motor_id, False)

            try:
                if not saved:
                    print("[INFO] Restoring original PID")
                    write_pid(driver, motor_id, pid_init)
                    print("[OK] Original PID restored")
            finally:
                if not profile_restored:
                    restore_motion_profile(driver, motor_id, acc_init, speed_init)
        if positioning_started and session_completed:
            input( "\n[WARNING] Support the arm " "and press Enter to release all motors" )
            driver.relax_all()
            print("[OK] All motors relaxed")
    print( f"[INFO] Motor {motor_id} configuration completed" )


def main():
    """
    None --> int

    Select and test joints until the user quits. Supervisor stop requests are
    checked at the motor selection stage.
    """
    driver = None
    exit_code = 0

    try:
        check_stop()
        driver = FEURTDriver(configure=False, command_delay=0)
        if not driver.initialized:
            raise RuntimeError( "Driver initialization failed" )

        while True:
            check_stop()
            m = select_motor()
            if m is None:
                break
            test_motor(driver, m)
    except StopRequested:
        print( "\n[INFO] Stop requested by supervisor" )
    except KeyboardInterrupt:
        exit_code = 1
        print("\n[INFO] Test interrupted")
        print( "[WARNING] Some motors may still have torque enabled" )
    except Exception as error:
        exit_code = 1
        print(f"\n[ERROR] {error}")
        print( "[WARNING] Check motor configuration" )
        print( "[WARNING] Some motors may still have torque enabled" )
    finally:
        if driver is not None:
            driver.close()
    print("[INFO] End of PID configuration")
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
