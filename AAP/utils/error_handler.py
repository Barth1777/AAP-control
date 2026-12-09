"""
-- AAP by Barth with SO-100 arm by LEROBOT --

GitHub repestory : https://github.com/Barth1777/AAP-control

update : 09/05/2025, 07/12/2026

Display errors and let the user release the arm after a failure.

"""

import traceback

from feurt_driver import FEURTDriver


def handle_error(error, driver=None):
    """
    Exception, FEURTDriver | None --> None

    Print the traceback and ask before releasing the motors.
    If the serial link is no longer open, use the emergency release.
    """

    print("\n" + "=" * 60)
    print("[ERROR] Program interrupted")
    print("=" * 60)

    traceback.print_exception(
        type(error),
        error,
        error.__traceback__
    )

    print("\n[WARNING] Motors may still be enabled")
    print("[WARNING] Support the arm before disabling torque")

    while True:
        rep = input(
            "\nDisable all motor torques? (y/n): "
        ).strip().lower()

        if rep in ("y", "yes", "o", "oui"):
            try:
                if driver is not None and driver.ser.is_open:
                    driver.relax_all()
                else:
                    FEURTDriver.emergency_relax()

            except Exception as relax_error:
                print(f"[ERROR] Relaxation failed: {relax_error}")
                print("[WARNING] Motor torque state is uncertain")

            break

        elif rep in ("n", "no", "non"):
            print("[WARNING] Motor torques left unchanged")
            break

        else:
            print("[WARNING] Invalid choice")
