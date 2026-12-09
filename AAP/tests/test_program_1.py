"""
-- AAP by Barth with SO-100 arm by LEROBOT --

GitHub repestory : https://github.com/Barth1777/AAP-control

update : 09/05/2025, 07/12/2026

Test the supervisor stop request and a five-second cleanup procedure.

"""
from core.program_control import stop_requested

import time


def main():
    """
    None --> None

    Display elapsed time until a stop is requested, then simulate cleanup for five
    seconds.
    """
    print("[INFO] Program 1 started")
    print("[INFO] This program supports graceful stopping")
    t0 = time.perf_counter()

    while not stop_requested():
        dt = time.perf_counter() - t0
        print( f"\r[RUNNING] Program 1 | {dt:.1f} s", end="", flush=True )
        time.sleep(0.1)
    print("\n[INFO] Stop request received")

    for i in range(5, 0, -1):
        print(f"[INFO] Cleaning up: {i} s remaining")
        time.sleep(1)
    print("[INFO] Program 1 finished successfully")


if __name__ == "__main__":
    main()
