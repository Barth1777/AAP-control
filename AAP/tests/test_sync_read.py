"""
-- AAP by Barth with SO-100 arm by LEROBOT --

GitHub repestory : https://github.com/Barth1777/AAP-control

update : 09/05/2025, 07/12/2026

Read-only comparison of individual UART reads and Sync Read on the six motors.

"""
import sys
import time
import statistics

from feurt_driver import FEURTDriver

ITERATIONS = 200

MOTOR_IDS = (1, 2, 3, 4, 5, 6)

POSITION_TOLERANCE = 2


def standard_read_positions(driver):
    """
    FEURTDriver --> dict[int, int]

    Read each encoder separately, with terminal output disabled.
    """
    return { m: driver.read_position(m, message=False) for m in MOTOR_IDS }


def standard_read_states(driver):
    """
    FEURTDriver --> dict[int, dict]

    Read the telemetry of each motor separately.
    """
    return { m: driver.read_motor_state(m) for m in MOTOR_IDS }


def compare_positions(driver):
    """
    FEURTDriver --> bool

    Compare individual and synchronous encoder readings within the configured
    tolerance.
    """
    print("\n" + "=" * 60)
    print("POSITION VERIFICATION")
    print("=" * 60)
    P_std = standard_read_positions(driver)
    P_sync = driver.read_all_positions()
    valid = True

    for m in MOTOR_IDS:
        dp = abs(P_std[m] - P_sync[m])
        status = ( "OK" if dp <= POSITION_TOLERANCE else "WARNING" )
        print(
            f"Motor {m} | "
            f"Standard: {P_std[m]:4d} | "
            f"Sync: {P_sync[m]:4d} | "
            f"Difference: {dp:3d} | "
            f"{status}"
        )
        if dp > POSITION_TOLERANCE:
            valid = False
    return valid


def compare_states(driver):
    """
    FEURTDriver --> bool

    Compare telemetry fields, motor IDs and encoder positions from both read
    methods.
    """
    print("\n" + "=" * 60)
    print("TELEMETRY VERIFICATION")
    print("=" * 60)
    states_std = standard_read_states(driver)
    states_sync = driver.read_all_motor_states()
    valid = True

    for m in MOTOR_IDS:
        print(f"\nMotor {m}")
        if states_std[m].keys() != states_sync[m].keys():
            raise RuntimeError( f"Motor {m}: telemetry format mismatch" )

        for key in states_std[m]:
            val_std = states_std[m][key]
            val_sync = states_sync[m][key]
            print( f"{key:22s} | " f"{str(val_std):>12s} | " f"{str(val_sync):>12s}" )
        if states_sync[m]["id"] != m:
            valid = False
        if abs( states_std[m]["position"] - states_sync[m]["position"] ) > POSITION_TOLERANCE:
            valid = False
    return valid


def benchmark(name, function, driver):
    """
    str, Callable, FEURTDriver --> dict

    Measure repeated reads, checking the returned IDs outside the timed section.
    """
    print(f"\n[INFO] Running {name}")
    dt_list = []

    for i in range(ITERATIONS):
        t0 = time.perf_counter()
        result = function(driver)
        dt = time.perf_counter() - t0
        if set(result) != set(MOTOR_IDS):
            raise RuntimeError( "Missing or unexpected motor IDs" )
        dt_list.append(dt)
        print( f"\rProgress: {i + 1}/{ITERATIONS}", end="", flush=True )
    print()
    T = sum(dt_list)
    dt_mean = statistics.mean(dt_list)
    dt_med = statistics.median(dt_list)
    dt_min = min(dt_list)
    dt_max = max(dt_list)
    sigma = statistics.pstdev(dt_list)
    p95 = statistics.quantiles( dt_list, n=100, method="inclusive" )[94]
    freq = ITERATIONS / T
    results = {
        "name": name,
        "iterations": ITERATIONS,
        "total": T,
        "average": dt_mean,
        "median": dt_med,
        "minimum": dt_min,
        "maximum": dt_max,
        "deviation": sigma,
        "p95": p95,
        "frequency": freq
    }
    print(f"Total time:    {T:.3f} s")
    print(f"Average:       {dt_mean * 1000:.3f} ms")
    print(f"Median:        {dt_med * 1000:.3f} ms")
    print(f"Minimum:       {dt_min * 1000:.3f} ms")
    print(f"Maximum:       {dt_max * 1000:.3f} ms")
    print(f"95th percentile: {p95 * 1000:.3f} ms")
    print(f"Jitter:        {sigma * 1000:.3f} ms")
    print(f"Frequency:     {freq:.2f} Hz")
    return results


def compare_performance(standard, synchronous):
    """
    dict, dict --> None

    Print the frequency gain, time reduction and jitter for Sync Read.
    """
    gain = ( synchronous["frequency"] / standard["frequency"] )
    time_reduction = ( 1 - synchronous["average"] / standard["average"] ) * 100
    print("\n" + "-" * 60)
    print( f"Standard frequency: " f"{standard['frequency']:.2f} Hz" )
    print( f"Sync frequency:     " f"{synchronous['frequency']:.2f} Hz" )
    print(f"Speed gain:         x{gain:.2f}")
    print(f"Time reduction:     {time_reduction:.2f}%")
    print( f"Standard jitter:    " f"{standard['deviation'] * 1000:.3f} ms" )
    print( f"Sync jitter:        " f"{synchronous['deviation'] * 1000:.3f} ms" )


def main():
    """
    None --> int

    Check read consistency with the arm stationary, then benchmark positions and
    full telemetry.
    """
    driver = None
    exit_code = 0

    try:
        driver = FEURTDriver(configure=False, command_delay=0)
        if not driver.initialized:
            raise RuntimeError( "Driver initialization failed" )
        print("\n" + "=" * 60)
        print("SYNCHRONOUS COMMUNICATION TEST")
        print("=" * 60)
        print("[INFO] Read-only test")
        print("[INFO] Keep the robot stationary")
        print(f"[INFO] Iterations: {ITERATIONS}")
        input("\nPress Enter to start")
        if not compare_positions(driver):
            raise RuntimeError( "Position verification failed" )
        if not compare_states(driver):
            raise RuntimeError( "Telemetry verification failed" )
        print("\n" + "=" * 60)
        print("POSITION READ BENCHMARK")
        print("=" * 60)
        pos_std = benchmark( "Standard Read Positions", standard_read_positions, driver )
        pos_sync = benchmark( "Sync Read Positions", lambda d: d.read_all_positions(), driver )
        compare_performance(pos_std, pos_sync)
        print("\n" + "=" * 60)
        print("TELEMETRY READ BENCHMARK")
        print("=" * 60)
        states_std = benchmark( "Standard Read Telemetry", standard_read_states, driver )
        states_sync = benchmark(
            "Sync Read Telemetry",
            lambda d: d.read_all_motor_states(),
            driver
        )
        compare_performance(states_std, states_sync)
        print("\n" + "=" * 60)
        print("FINAL RESULTS")
        print("=" * 60)
        print( f"{'Method':28s} | " f"{'Time (ms)':>10s} | " f"{'Frequency':>10s}" )
        print("-" * 60)

        for result in (pos_std, pos_sync, states_std, states_sync):
            print(
                f"{result['name']:28s} | "
                f"{result['average'] * 1000:10.3f} | "
                f"{result['frequency']:8.2f} Hz"
            )
        print("\n[OK] All communication tests completed")
    except KeyboardInterrupt:
        print("\n[INFO] Test interrupted")
        exit_code = 1
    except Exception as error:
        print(f"\n[ERROR] {error}")
        exit_code = 1
    finally:
        if driver is not None:
            driver.close()
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
