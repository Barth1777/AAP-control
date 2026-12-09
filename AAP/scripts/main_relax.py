"""
-- AAP by Barth with SO-100 arm by LEROBOT --

GitHub repestory : https://github.com/Barth1777/AAP-control

update : 09/05/2025, 07/12/2026

Send the emergency command to disable torque on all motors from the terminal.

"""
from feurt_driver import FEURTDriver


if __name__ == "__main__":
    try:
        FEURTDriver.emergency_relax()
        print("[INFO] Relaxation command sent")
    except (Exception, KeyboardInterrupt) as error:
        print(f"[ERROR] Relaxation failed: {error}")
