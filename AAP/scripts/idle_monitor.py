"""
-- AAP by Barth with SO-100 arm by LEROBOT --

GitHub repestory : https://github.com/Barth1777/AAP-control

update : 09/05/2025, 07/12/2026

Read and publish motor states while no other AAP program is running.

"""

from feurt_driver import FEURTDriver
from core.monitor import MotorMonitor
from core.telemetry import TelemetryPublisher
from core.program_control import stop_requested

import sys
import time

MONITOR_FREQUENCY = 10
TELEMETRY_FREQUENCY = 10


def main():
    """
    None --> int

    Keep telemetry available while the arm is idle, without configuring the
    servos or changing their torque. Return the process exit code.
    """
    driver = None
    monitor = None
    telemetry = None
    code = 0

    try:
        if stop_requested():
            return 0
        driver = FEURTDriver(
            configure=False,
            allow_torque_enabled=True,
            command_delay=0
        )
        monitor = MotorMonitor(driver, frequency=MONITOR_FREQUENCY, read_torque=True)
        monitor.start()
        telemetry = TelemetryPublisher(monitor, frequency=TELEMETRY_FREQUENCY)
        telemetry.start()
        print("[INFO] Idle monitoring started")

        while not stop_requested():
            if not monitor.is_running():
                raise RuntimeError(
                    f"Monitor stopped: {monitor.get_last_error()}"
                )

            if telemetry.filepath is not None:
                if not telemetry.is_running():
                    raise RuntimeError(
                        f"Telemetry stopped: {telemetry.last_error}"
                    )
            time.sleep(0.1)
        print("[INFO] Idle monitoring stopped")
    except (Exception, KeyboardInterrupt) as error:
        code = 1
        print(f"[ERROR] {error}")
    finally:
        try:
            if telemetry is not None:
                telemetry.stop()
        finally:
            try:
                if monitor is not None:
                    monitor.stop()
            finally:
                if driver is not None:
                    driver.close()
    return code


if __name__ == "__main__":
    sys.exit(main())
