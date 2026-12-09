"""
-- AAP by Barth with SO-100 arm by LEROBOT --

GitHub repestory : https://github.com/Barth1777/AAP-control

update : 09/05/2025, 07/12/2026

Compare individual motor writes with verified and unverified Sync Write commands.

"""
import sys
import time
import statistics

from feurt_driver import FEURTDriver
from config import MOTOR_LIMITS
from core.functions import lock_all

ITERATIONS = 200
MOTOR_IDS = (1, 2, 3, 4, 5, 6)

MAX_TEMPERATURE = 60
MAX_CURRENT = 2.0
MAX_POSITION_ERROR = 50


def standard_write(driver, positions):
    """
    FEURTDriver, dict[int, int] --> None

    Send the encoder targets one motor at a time.
    """
    for m in MOTOR_IDS:
        driver.move_motor(m, positions[m])


def sync_write_verified(driver, positions):
    """
    FEURTDriver, dict[int, int] --> None

    Send all six targets together, with verification enabled.
    """
    driver.move_all(positions, verify=True)


def sync_write_unverified(driver, positions):
    """
    FEURTDriver, dict[int, int] --> None

    Send the six targets together without the driver verification step.
    """
    driver.move_all(positions, verify=False)


def check_torque(driver):
    """
    FEURTDriver --> None

    Read register 40 and reject any motor with torque disabled.
    """
    frames = driver.sync_read(address=40, size=1)

    for m, data in frames.items():
        torque = int.from_bytes(data, "little")
        if torque != 1:
            raise RuntimeError( f"Motor {m}: torque is disabled" )


def validate_positions(positions):
    """
    dict[int, int] --> None

    Check the six motor IDs and their calibrated encoder limits.
    """
    if set(positions) != set(MOTOR_IDS):
        raise RuntimeError("Invalid motor IDs")

    for m, p in positions.items():
        limits = MOTOR_LIMITS[m]
        lower = min(limits["min"], limits["max"])
        upper = max(limits["min"], limits["max"])
        if not lower <= p <= upper:
            raise RuntimeError( f"Motor {m}: unsafe position" )


def check_motor_states(driver, positions):
    """
    FEURTDriver, dict[int, int] --> None

    Check motor errors, temperature, current and deviation from the reference
    positions.
    """
    states = driver.read_all_motor_states()

    for m, state in states.items():
        if state["error"] != 0:
            raise RuntimeError( f"Motor {m}: internal error" )
        if state["temperature"] >= MAX_TEMPERATURE:
            raise RuntimeError( f"Motor {m}: excessive temperature" )
        if abs(state["current"]) >= MAX_CURRENT:
            raise RuntimeError( f"Motor {m}: excessive current" )
        dp = abs( positions[m] - state["position"] )
        if dp > MAX_POSITION_ERROR:
            raise RuntimeError( f"Motor {m}: excessive position error" )


def verify_targets(driver, positions):
    """
    FEURTDriver, dict[int, int] --> None

    Read back register 42 to compare the stored targets with the requested
    positions.
    """
    frames = driver.sync_read(address=42, size=2)

    for m, data in frames.items():
        p_read = int.from_bytes( data, byteorder="little" )
        p_cmd = positions[m]
        if p_read != p_cmd:
            raise RuntimeError( f"Motor {m}: " f"expected {p_cmd}, received {p_read}" )
    print("[OK] All target registers verified")


def benchmark(name, function, driver, positions):
    """
    str, Callable, FEURTDriver, dict[int, int] --> dict

    Time repeated writes at fixed reference positions. Safety checks are outside
    the timed section.
    """
    print("\n" + "=" * 60)
    print(name)
    print("=" * 60)
    check_torque(driver)
    check_motor_states(driver, positions)
    dt_list = []

    for i in range(ITERATIONS):
        t0 = time.perf_counter()
        function(driver, positions)
        dt = time.perf_counter() - t0
        dt_list.append(dt)
        if i % 10 == 0:
            check_torque(driver)
            check_motor_states(driver, positions)
        print( f"\rProgress: {i + 1}/{ITERATIONS}", end="", flush=True )
    print()
    check_torque(driver)
    check_motor_states(driver, positions)
    verify_targets(driver, positions)
    T = sum(dt_list)
    dt_mean = statistics.mean(dt_list)
    dt_med = statistics.median(dt_list)
    dt_min = min(dt_list)
    dt_max = max(dt_list)
    sigma = statistics.pstdev(dt_list)
    p95 = statistics.quantiles( dt_list, n=100, method="inclusive" )[94]
    freq = ITERATIONS / T
    print(f"\nTotal time:       {T:.3f} s")
    print(f"Average:          {dt_mean * 1000:.3f} ms")
    print(f"Median:           {dt_med * 1000:.3f} ms")
    print(f"Minimum:          {dt_min * 1000:.3f} ms")
    print(f"Maximum:          {dt_max * 1000:.3f} ms")
    print(f"95th percentile:  {p95 * 1000:.3f} ms")
    print(f"Jitter:           {sigma * 1000:.3f} ms")
    print(f"Frequency:        {freq:.2f} Hz")
    return { "name": name, "average": dt_mean, "frequency": freq, "deviation": sigma, "p95": p95 }


def display_results(results):
    """
    list[dict] --> None

    Compare write timings and frequencies against the first method.
    """
    ref = results[0]
    print("\n" + "=" * 85)
    print("FINAL RESULTS")
    print("=" * 85)
    print(
        f"{'Method':28s} | "
        f"{'Time (ms)':>10s} | "
        f"{'Frequency':>12s} | "
        f"{'Gain':>8s} | "
        f"{'Jitter (ms)':>11s}"
    )
    print("-" * 85)

    for result in results:
        gain = ( result["frequency"] / ref["frequency"] )
        print(
            f"{result['name']:28s} | "
            f"{result['average'] * 1000:10.3f} | "
            f"{result['frequency']:9.2f} Hz | "
            f"x{gain:7.2f} | "
            f"{result['deviation'] * 1000:11.3f}"
        )


def main():
    """
    None --> int

    Run the three write tests without intentional movement. Ask for support before
    releasing torque.
    """
    driver = None
    torque_activation_started = False
    exit_code = 0

    try:
        print("\n" + "=" * 60)
        print("SYNCHRONOUS WRITE TEST")
        print("=" * 60)
        print("[INFO] Motor torques will be enabled")
        print("[INFO] No intentional movement")
        print("[INFO] Support the arm securely")
        print(f"[INFO] Iterations: {ITERATIONS}")
        driver = FEURTDriver(configure=False, command_delay=0, allow_torque_enabled=True)
        if not driver.initialized:
            raise RuntimeError( "Driver initialization failed" )
        input("\nPress Enter to enable torque and start")
        P = driver.read_all_positions()
        validate_positions(P)
        torque_activation_started = True
        lock_all(driver)
        check_torque(driver)
        time.sleep(0.5)
        P = driver.read_all_positions()
        validate_positions(P)
        check_motor_states(driver, P)
        print("\n[INFO] Reference positions")

        for m, p in P.items():
            print( f"Motor {m}: {p}" )
        methods = [
            ("Standard Write", standard_write),
            ("Sync Write verified", sync_write_verified),
            ("Sync Write unverified", sync_write_unverified)
        ]
        results = []

        for name, function in methods:
            result = benchmark(name, function, driver, P)
            results.append(result)
        display_results(results)
        print("\n[OK] All write benchmarks completed")
    except KeyboardInterrupt:
        exit_code = 1
        print("\n[INFO] Test interrupted")
    except Exception as error:
        exit_code = 1
        print(f"\n[ERROR] {error}")
    finally:
        if driver is not None:
            try:
                if torque_activation_started:
                    input( "\n[WARNING] Support the arm " "and press Enter to release torque" )
                    driver.relax_all()
                    print("[OK] All motor torques disabled")
            except (Exception, KeyboardInterrupt) as error:
                exit_code = 1
                print( f"\n[ERROR] Torque release failed: {error}" )
                print( "[WARNING] Some motors may still " "have torque enabled" )
            finally:
                driver.close()
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
