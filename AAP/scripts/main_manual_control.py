"""
-- AAP by Barth with SO-100 arm by LEROBOT --

GitHub repestory : https://github.com/Barth1777/AAP-control

update : 09/05/2025, 07/12/2026

Control one motor at a time with the keyboard.
WARNING : this code is currently not working
          waiting for update

"""
from feurt_driver import FEURTDriver
from config import MOTOR_LIMITS
from core.functions import lock_all, validate_position, position_0
from core.program_control import StopRequested, check_stop
from utils.error_handler import handle_error
from core.monitor import MotorMonitor
from core.telemetry import TelemetryPublisher

import sys
import os
import time
import select
import termios
import tty

STEP = 20
DELAY = 0.03

LIMIT_MARGIN = 5
MAX_TRACKING_ERROR = 100

KEY_TIMEOUT = 0.25


class TerminalKeyboard:

    def __init__(self):
        """
        None --> None

        Keep the terminal file descriptor and a byte buffer for incomplete key
        sequences.
        """
        self.fd = sys.stdin.fileno()
        self.original_settings = None
        self.buffer = b""

    def __enter__(self):
        """
        None --> TerminalKeyboard

        Switch the terminal to cbreak mode so keys can be read without pressing
        Enter.
        """
        self.original_settings = termios.tcgetattr(self.fd)
        tty.setcbreak(self.fd)
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        """
        type | None, BaseException | None, traceback | None --> None

        Restore the terminal settings even when manual control raises an error.
        """
        termios.tcsetattr(self.fd, termios.TCSADRAIN, self.original_settings)

    def read_keys(self):
        """
        None --> list[str]

        Read available bytes without blocking. Decode the left and right arrows
        and keep incomplete escape sequences for the next read.
        """
        ready, _, _ = select.select(
            [self.fd],
            [],
            [],
            0
        )

        if ready:
            data = os.read(self.fd, 1024)

            if not data:
                raise EOFError("Terminal input closed")
            self.buffer += data
        keys = []

        while self.buffer:
            if self.buffer.startswith(b"\x1b"):
                if len(self.buffer) < 3:
                    break
                seq = self.buffer[:3]
                self.buffer = self.buffer[3:]

                if seq in (b"\x1b[D", b"\x1bOD"):
                    keys.append("LEFT")
                elif seq in (b"\x1b[C", b"\x1bOC"):
                    keys.append("RIGHT")
            else:
                c = self.buffer[:1]
                self.buffer = self.buffer[1:]
                keys.append(c.decode("ascii", errors="ignore"))
        return keys


def main(driver):
    """
    FEURTDriver --> None

    Move the selected motor in encoder steps using the arrow keys. Keep the
    commanded position within the mechanical margin and tracking error limit.
    Space ends manual control.
    """
    print("[INFO] Manual control of the motors")
    print("-" * 60)
    print("Select motor: 1 / 2 / 3 / 4 / 5 / 6")
    print("Movement: LEFT / RIGHT")
    print("STOP: SPACE")
    print("-" * 60)
    check_stop()
    lock_all(driver)
    m_sel = None
    p_cmd = None
    sens_prev = 0
    t_key = 0

    with TerminalKeyboard() as terminal:
        while True:
            check_stop()
            keys = terminal.read_keys()
            sens = 0

            if " " in keys:
                break

            for key in keys:
                if key in ("1", "2", "3", "4", "5", "6"):
                    m = int(key)

                    if m != m_sel:
                        m_sel = m
                        p_cmd = None
                        sens = 0
                        sens_prev = 0
                        print(
                            f"[INFO] Motor selected: "
                            f"{m_sel}"
                        )
                elif key == "LEFT":
                    sens = -1
                elif key == "RIGHT":
                    sens = 1
            t = time.perf_counter()

            if t - t_key > KEY_TIMEOUT:
                p_cmd = None
                sens_prev = 0

            if m_sel is not None and sens != 0:
                m = m_sel
                p_mes = driver.read_position(m, message=False)
                validate_position(m, p_mes)
                limits = MOTOR_LIMITS[m]
                p_min = min(limits["min"], limits["max"])
                p_max = max(limits["min"], limits["max"])
                p_min += LIMIT_MARGIN
                p_max -= LIMIT_MARGIN

                if (
                    p_cmd is None
                    or sens != sens_prev
                ):
                    p_cmd = p_mes
                p_next = p_cmd + sens * STEP
                p_next = max(p_min, min(p_max, p_next))

                if abs(p_next - p_mes) > MAX_TRACKING_ERROR:
                    p_next = p_cmd
                check_stop()

                if p_next != p_cmd:
                    driver.move_motor(m, p_next)
                    p_cmd = p_next
                sens_prev = sens
                t_key = t
            time.sleep(DELAY)
    print("[INFO] End of manual control")


def shutdown(driver):
    """
    FEURTDriver --> None

    Return the arm to its rest position before releasing torque.
    """
    print("\n[INFO] Returning to home position")
    position_0(driver)
    time.sleep(0.5)
    driver.relax_all()
    print("[INFO] End")


if __name__ == "__main__":
    driver = None
    monitor = None
    telemetry = None
    exit_code = 0

    try:
        check_stop()
        driver = FEURTDriver(command_delay=0)
        monitor = MotorMonitor(driver, frequency=10, read_torque=True)
        monitor.start()
        telemetry = TelemetryPublisher(monitor, frequency=10)
        telemetry.start()

        try:
            main(driver)
        except StopRequested:
            print(
                "\n[INFO] Stop requested by supervisor"
            )
        shutdown(driver)
    except StopRequested:
        print(
            "\n[INFO] Program cancelled before initialization"
        )
    except (Exception, KeyboardInterrupt) as error:
        exit_code = 1

        if telemetry is not None:
            telemetry.stop()

        if monitor is not None:
            monitor.stop()
        handle_error(error, driver)
    finally:
        if telemetry is not None:
            telemetry.stop()

        if monitor is not None:
            monitor.stop()

        if driver is not None:
            driver.close()
    sys.exit(exit_code)
