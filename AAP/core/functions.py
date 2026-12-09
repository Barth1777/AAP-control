"""
-- AAP by Barth with SO-100 arm by LEROBOT --

GitHub repestory : https://github.com/Barth1777/AAP-control

update : 09/05/2025, 07/12/2026

Common motor commands, calibrated position conversions and progressive movements for the SO-100.

"""
from feurt_driver import FEURTDriver
from config import MOTOR_LIMITS, HOME_POSITION

from math import isfinite
import time


def read_position(driver: FEURTDriver, motor_id: int) -> int:
    """
    FEURTDriver, int --> int

    Read the encoder position of the given motor.
    """
    return driver.read_position(motor_id)


def validate_position(motor_id, position):
    """
    int, int --> int

    Check that the encoder position is an integer within the calibrated limits of this motor.
    """

    lim = MOTOR_LIMITS[motor_id]
    p_min = min(lim["min"], lim["max"])
    p_max = max(lim["min"], lim["max"])

    if not isinstance(position, int):
        raise ValueError("Motor position must be an integer")

    if not p_min <= position <= p_max:
        raise ValueError(f"Motor {motor_id}: position {position} " f"outside limits [{p_min}, {p_max}]")

    return position


def move_motor_virtual(driver: FEURTDriver, motor_id: int, virtual_pos: int, virtual_max=4000):
    """
    FEURTDriver, int, int, int --> None

    Map a position from the virtual range to the real motor range and send it.
    """

    if virtual_max <= 0:
        raise ValueError("Invalid virtual range")

    if not 0 <= virtual_pos <= virtual_max:
        raise ValueError("Virtual position outside limits")

    p = driver.convert_position(motor_id, virtual_pos, virtual_max)

    driver.move_motor(motor_id, p)


def convert_position(motor_id, angle):
    """
    int, float --> int

    Map an angle in degrees (-180 to 180) to encoder steps using the calibrated center and ends.
    """

    if not isfinite(angle) or not -180 <= angle <= 180:
        raise ValueError("Angle outside virtual range")

    lim = MOTOR_LIMITS[motor_id]
    p0 = lim["center"]
    p_min = lim["min"]
    p_max = lim["max"]

    if angle >= 0:
        target = p0 + (angle / 180) * (p_max - p0)
    else:
        target = p0 + (-angle / 180) * (p_min - p0)

    target = round(target)

    return validate_position(motor_id, target)


def go_to(driver, motor_id, angle, speed=50, delay=0.03):
    """
    FEURTDriver, int, float, int, float --> None

    Move towards a virtual angle, using speed as the step size and delay in seconds.
    """

    target = convert_position(motor_id, angle)
    move_progressive(driver, motor_id, target, step=speed, delay=delay)


def center_all(driver, step=50, delay=0.05):
    """
    FEURTDriver, int, float --> None

    Move the motors one after another to their calibrated centers.
    """

    print("[INFO] Centering all motors")

    targets = {m: lim["center"] for m, lim in MOTOR_LIMITS.items()}
    move_all_progressive(driver, targets, motor_order=list(MOTOR_LIMITS), step=step, delay=delay)

    print("[OK] Centering completed")


def position_0(driver):
    """
    FEURTDriver --> None

    Return the arm to HOME_POSITION in the order 2, 4, 1, 6, 5, 3.
    """

    print("[INFO] Moving to home position")

    ordre = [2, 4, 1, 6, 5, 3]
    move_all_progressive(driver, HOME_POSITION, motor_order=ordre, step=50, delay=0.05)

    print("[OK] Home position reached")


def relax_all(driver: FEURTDriver):
    """
    FEURTDriver --> None

    Disable torque on all motors through the driver.
    """

    driver.relax_all()


def lock_all(driver: FEURTDriver):
    """
    FEURTDriver --> None

    Check all encoder positions first, then enable torque on motors that are still relaxed.
    """

    for m in MOTOR_LIMITS:
        p = driver.read_position(m, message=False)

        validate_position(m, p)

    for m in MOTOR_LIMITS:
        if driver.read_register(m, 40) == 0:
            driver.set_torque(m, True)

        print(f"[INFO] Motor {m} locked")

    print("[OK] All motors locked")


def move_progressive(
    driver: FEURTDriver,
    motor_id: int,
    target: int,
    step=50,
    delay=0.05,
    tolerance=10,
    timeout=5
):
    """
    FEURTDriver, int, int, int, float, float, float --> None

    Send successive encoder targets separated by delay seconds.
    Then wait for the real motor to settle within tolerance before the timeout.
    """

    if not isinstance(step, int) or step <= 0:
        raise ValueError("Invalid movement step")

    if not isfinite(delay) or delay <= 0:
        raise ValueError("Invalid movement delay")

    if not isfinite(timeout) or timeout <= 0:
        raise ValueError("Invalid movement timeout")

    if not isfinite(tolerance) or tolerance < 0:
        raise ValueError("Invalid position tolerance")

    validate_position(motor_id, target)

    p_mes = driver.read_position(motor_id, message=False)

    validate_position(motor_id, p_mes)

    print(f"[INFO] Motor {motor_id}: " f"{p_mes} -> {target}")

    p = p_mes

    while p != target:
        if p < target:
            p = min(p + step, target)
        else:
            p = max(p - step, target)

        driver.move_motor(motor_id, p)

        time.sleep(delay)

    t0 = time.perf_counter()

    while True:
        state = driver.read_motor_state(motor_id)
        p_mes = state["position"]

        if state["error"]:
            raise RuntimeError(f"Motor {motor_id}: motor error")

        validate_position(motor_id, p_mes)

        if (abs(p_mes - target) <= tolerance and not state["moving"]):
            break

        if time.perf_counter() - t0 > timeout:
            raise TimeoutError(f"Motor {motor_id}: target not reached")

        time.sleep(0.05)

    print(f"[OK] Motor {motor_id}: " f"target reached ({p_mes})")


def move_all_progressive(driver, targets, motor_order, step=50, delay=0.05):
    """
    FEURTDriver, dict, list, int, float --> None

    Validate every requested and current position before moving the motors in the given order.
    """

    for m in motor_order:
        validate_position(m, targets[m])

        p_mes = driver.read_position(m, message=False)

        validate_position(m, p_mes)

    for m in motor_order:
        move_progressive(driver, m, targets[m], step=step, delay=delay)
