"""
-- AAP by Barth with SO-100 arm by LEROBOT --

GitHub repestory : https://github.com/Barth1777/AAP-control

update : 09/05/2025, 07/12/2026

Interactive test of the SO-100 gripper, with an adjustable contact load.

"""

import sys

from math import isfinite

from feurt_driver import FEURTDriver

from config import GRIPPER_CONFIG

from core.gripper import GripperController

from core.program_control import (check_stop, controlled_input, StopRequested)


def display_status(gripper):
    """
    GripperController --> None

    Print the gripper position, load, current and grip state.
    """
    state = gripper.get_status()
    print("\n=== GRIPPER STATUS ===")
    print(f"Position:     {state['position']}")
    print(f"Load:         {state['load']:.1f}%")
    print(f"Current:      {state['current']:.3f} A")
    print(f"Temperature:  {state['temperature']} C")
    print(f"Voltage:      {state['voltage']:.1f} V")
    print(f"Gripped:      {state['gripped']}")
    print(f"Active:       {state['active']}")
    print("======================")


def main(gripper):
    """
    GripperController --> None

    Test grabbing and releasing objects. The load setpoint can only be changed when
    the gripper is inactive.
    """
    load_cmd = GRIPPER_CONFIG["target_load"]

    while True:
        check_stop()
        print("\n=== GRIPPER TEST ===")
        print(f"Target load: {load_cmd:.1f}%")
        print("G. Grab")
        print("R. Release")
        print("L. Change target load")
        print("S. Display motor status")
        print("Q. Quit")
        choice = controlled_input( "Choice: " ).strip().lower()
        if choice == "g":
            if gripper.active:
                print("[WARNING] Release the gripper first")
                continue
            gripper.grab(target_load=load_cmd)
            display_status(gripper)
        elif choice == "r":
            if not gripper.active:
                print("[INFO] No active grip")
                continue
            gripper.release()
            display_status(gripper)
        elif choice == "l":
            if gripper.active:
                print("[WARNING] Release the gripper first")
                continue

            try:
                load_pct = float( controlled_input("New target load (%): ") )
                if not isfinite(load_pct):
                    raise ValueError
                if not 0 < load_pct < GRIPPER_CONFIG["max_load"]:
                    raise ValueError
                if load_pct >= GRIPPER_CONFIG["torque_limit"]:
                    raise ValueError
                load_cmd = load_pct
            except ValueError:
                print("[ERROR] Invalid target load")
        elif choice == "s":
            display_status(gripper)
        elif choice == "q":
            return
        else:
            print("Invalid choice")


if __name__ == "__main__":
    driver = None
    gripper = None
    exit_code = 0

    try:
        check_stop()
        print("[INFO] Gripper test")
        print("[INFO] Only motor 6 will be controlled")
        print("[WARNING] Support the arm securely")
        print("[WARNING] Keep fingers away from the gripper")
        controlled_input( "Press Enter when ready: " )
        driver = FEURTDriver(configure=False, command_delay=0, allow_torque_enabled=True)
        if not driver.initialized:
            raise RuntimeError( "Driver initialization failed" )
        gripper = GripperController(driver)
        main(gripper)
    except StopRequested:
        print("\n[INFO] Stop requested")
    except KeyboardInterrupt:
        print("\n[INFO] Test interrupted")
        exit_code = 1
    except Exception as error:
        print(f"\n[ERROR] {error}")
        exit_code = 1
    finally:
        if gripper is not None:
            gripper.abort()
        if driver is not None:
            driver.close()
    sys.exit(exit_code)
