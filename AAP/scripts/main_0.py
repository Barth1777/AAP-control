"""
-- AAP by Barth with SO-100 arm by LEROBOT --

GitHub repestory : https://github.com/Barth1777/AAP-control

update : 09/05/2025, 07/12/2026

Move the arm to its configured rest position and release all motor torques.

"""
from feurt_driver import FEURTDriver
from core.functions import position_0, lock_all
from utils.error_handler import handle_error


if __name__ == "__main__":
    driver = None

    try:
        driver = FEURTDriver(configure=True, allow_torque_enabled=True)
        lock_all(driver)
        position_0(driver)
        driver.relax_all()
    except (Exception, KeyboardInterrupt) as error:
        handle_error(error, driver)
    finally:
        if driver is not None:
            driver.close()
