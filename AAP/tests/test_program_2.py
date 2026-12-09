"""
-- AAP by Barth with SO-100 arm by LEROBOT --

GitHub repestory : https://github.com/Barth1777/AAP-control

update : 09/05/2025, 07/12/2026

Test a program that runs for twenty seconds without checking supervisor stop requests.

"""
import time


def main():
    """
    None --> None

    Display elapsed time during a fixed twenty-second run.
    """
    print("[INFO] Program 2 started")
    print("[INFO] This program cannot be interrupted")
    T = 20
    t0 = time.perf_counter()

    while time.perf_counter() - t0 < T:
        dt = time.perf_counter() - t0
        print( f"\r[RUNNING] Program 2 | {dt:.1f}/{T} s", end="", flush=True )
        time.sleep(0.1)
    print("\n[INFO] Program 2 finished successfully")


if __name__ == "__main__":
    main()
