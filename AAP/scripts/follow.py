"""
-- AAP by Barth with SO-100 arm by LEROBOT --

GitHub repestory : https://github.com/Barth1777/AAP-control

update : 09/05/2025, 07/12/2026

Teach the SO-100 a movement by hand, save it in a CSV and play it back.
Saved movements can also be checked in MuJoCo.

"""
import os
import sys
import subprocess
import shutil

sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

from utils.error_handler import handle_error
from feurt_driver import FEURTDriver
from config import MOTOR_LIMITS
from core.functions import relax_all, position_0

from core.program_control import StopRequested, check_stop, controlled_input

from core.monitor import MotorMonitor
from core.telemetry import TelemetryPublisher

from pynput import keyboard
from scipy.interpolate import PchipInterpolator

import pandas as pd
import numpy as np
import time

from utils.trajectory import load_trajectory, save_trajectory


DATA_FOLDER = "data"


def traitement_csv(filepath, frequency):
    """
    str, int or float --> str

    Put the recording on a regular time grid (Hz) with PCHIP.
    Keep the last point even if it falls between two samples.
    The CSV is overwritten, then its path is returned.
    """

    check_stop()

    if not np.isfinite(frequency) or frequency <= 0:
        raise ValueError("Invalid frequency")

    samples = load_trajectory(filepath)
    df = pd.DataFrame(samples)

    t = df["time"].to_numpy()
    t = t - t[0]
    T = t[-1]
    t_interp = np.arange(0, T, 1 / frequency)

    if np.isclose(t_interp[-1], T, atol=1e-10, rtol=0):
        t_interp[-1] = T
    else:
        t_interp = np.append(t_interp, T)

    result = pd.DataFrame()
    result["time"] = t_interp

    for m in sorted(MOTOR_LIMITS):
        check_stop()

        col = f"motor_{m}"
        interp = PchipInterpolator(t, df[col].to_numpy(), extrapolate=False)
        p_interp = interp(t_interp)

        result[col] = np.round(p_interp).astype(int)

    rows = result.to_dict(orient="records")

    check_stop()
    save_trajectory(filepath, rows)
    return filepath


def acquisition(driver, output_file="acquisition.csv", frequency=200):
    """
    FEURTDriver, str, int or float --> None

    Record encoder positions while moving the SO-100 by hand.
    The space bar starts and ends the recording. Each sample is timestamped
    at the middle of the UART read. Frequency is in Hz; the file goes in data/.
    """

    check_stop()

    if not np.isfinite(frequency) or frequency <= 0:
        raise ValueError("Invalid acquisition frequency")

    print("[INFO] Press space to start recording...")

    started = False
    stopped = False

    def on_press(key):
        """
        keyboard.Key or keyboard.KeyCode or None --> bool or None

        First space starts the acquisition, second space ends it.
        False tells pynput to stop listening.
        """

        nonlocal started, stopped

        if key == keyboard.Key.space:
            if not started:
                print("[INFO] Start of recording")
                started = True
            elif not stopped:
                print("\n[INFO] End of recording")
                stopped = True

                return False

    with keyboard.Listener(on_press=on_press):
        while not started:
            check_stop()
            time.sleep(0.1)

    dt = 1.0 / frequency
    t0 = time.perf_counter()
    t_display = 0
    rows = []

    with keyboard.Listener(on_press=on_press):
        while not stopped:
            check_stop()

            t_read = time.perf_counter()
            positions = driver.read_all_positions()
            t_end = time.perf_counter()

            check_stop()
            if stopped:
                break

            t_mes = (t_read + t_end) / 2
            t = t_mes - t0

            row = {"time": round(t, 6)}

            for m in MOTOR_LIMITS:
                row[f"motor_{m}"] = positions[m]

            rows.append(row)

            if t_end - t_display >= 0.1:
                display = " | ".join(f"M{i}: {positions[i]:4d}" for i in MOTOR_LIMITS)

                print(f"\r{display}", end="", flush=True)
                t_display = t_end

            dt_cycle = time.perf_counter() - t_read
            wait = max(0.0, dt - dt_cycle)
            time.sleep(wait)

    check_stop()

    if len(rows) < 2:
        raise RuntimeError("Recording contains insufficient data")

    T = rows[-1]["time"] - rows[0]["time"]
    freq_mes = (len(rows) - 1) / T

    print(f"\n[INFO] Samples: {len(rows)}")
    print(f"[INFO] Recording duration: {T:.3f} s")
    print(f"[INFO] Requested frequency: {frequency:.2f} Hz")
    print(f"[INFO] Actual frequency: {freq_mes:.2f} Hz")

    os.makedirs(DATA_FOLDER, exist_ok=True)
    filepath = os.path.join(DATA_FOLDER, output_file)
    save_trajectory(filepath, rows)

    print(f"[INFO] Recorded movement: {filepath}")


def execution(driver, filepath):
    """
    FEURTDriver, str --> None

    Play back a CSV on the real arm, sending all motor targets together.
    If a step starts over 1 ms late, shift the rest of the trajectory
    rather than trying to catch up with it.
    """

    check_stop()

    sequence = load_trajectory(filepath)

    print(f"[INFO] {len(sequence)} steps loaded")

    t_csv0 = sequence[0]["time"]
    T_csv = sequence[-1]["time"] - t_csv0
    t0 = time.perf_counter()
    t_exec = t0

    retard_max = 0
    retard_total = 0
    dt_sum = 0
    dt_max = 0

    for row in sequence:
        check_stop()

        t_cmd = t0 + row["time"] - t_csv0

        while time.perf_counter() < t_cmd:
            check_stop()
            time.sleep(0.0002)

        check_stop()

        retard = max(0, time.perf_counter() - t_cmd)
        retard_max = max(retard_max, retard)

        if retard > 0.001:
            t0 += retard
            retard_total += retard

        positions = {m: row[f"motor_{m}"] for m in MOTOR_LIMITS}

        t_send = time.perf_counter()
        driver.move_all(positions, verify=True)
        dt = time.perf_counter() - t_send

        dt_sum += dt
        dt_max = max(dt_max, dt)

        check_stop()

    T_exec = time.perf_counter() - t_exec
    dt_mean = dt_sum / len(sequence)

    print("[INFO] Movement commands completed")
    print(f"[INFO] Expected duration: {T_csv:.3f} s")
    print(f"[INFO] Actual duration: {T_exec:.3f} s")
    print(f"[INFO] Average command duration: {dt_mean * 1000:.3f} ms")
    print(f"[INFO] Max command duration: {dt_max * 1000:.3f} ms")
    print(f"[INFO] Max lateness: {retard_max * 1000:.3f} ms")
    print(f"[INFO] Total added delay: {retard_total:.3f} s")


def simulation(filepath):
    """
    str --> None

    Preview a recorded movement in MuJoCo without driving the arm.
    Use mjpython on macOS and close the viewer on exit.
    """

    check_stop()

    if sys.platform == "darwin":
        exe = shutil.which("mjpython")

        if exe is None:
            raise RuntimeError("mjpython not found")
    else:
        exe = sys.executable

    print("[INFO] Launching virtual simulation")

    proc = subprocess.Popen([exe, "-m", "core.simulation",
                             os.path.abspath(filepath)])

    try:
        while proc.poll() is None:
            check_stop()
            time.sleep(0.1)

        if proc.returncode != 0:
            raise RuntimeError("Simulation failed")
    finally:
        if proc.poll() is None:
            proc.terminate()

            try:
                proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()


def list_recordings():
    """
    None --> list[str]

    List the saved movements in data/, without the temporary recording.
    Return the CSV names in alphabetical order.
    """

    os.makedirs(DATA_FOLDER, exist_ok=True)

    files = [f for f in os.listdir(DATA_FOLDER)
             if f.endswith(".csv") and f != "temp_acquisition.csv"]

    files.sort()

    print("\n[INFO] Available recordings:")

    for f in files:
        print(f"  - {f}")

    return files


def shutdown(driver):
    """
    FEURTDriver --> None

    Bring the SO-100 back to position 0 before cutting motor torque.
    """

    print("\n[INFO] Returning to home position")
    position_0(driver)
    time.sleep(0.5)
    driver.relax_all()

    print("[INFO] End")


def main(driver):
    """
    FEURTDriver --> None

    Follow menu: teach a movement by hand, replay it or try it in MuJoCo.
    A recording only gets its final name once the user accepts it.
    """

    while True:
        check_stop()

        print("\n=== MAIN MENU ===")
        print("1. Acquisition of a movement")
        print("2. Execution of a movement")
        print("3. Simulation of a movement")
        print("4. Stop")

        choice = controlled_input("Choice: ").strip()

        if choice == "1":
            check_stop()
            position_0(driver)
            time.sleep(0.5)
            check_stop()
            relax_all(driver)

            while True:
                try:
                    hz = int(controlled_input("Restitution frequency (200Hz max): "))

                    if hz <= 0 or hz > 200:
                        raise ValueError

                    break
                except ValueError:
                    print("Invalid input. Enter an integer between 1 and 200.")

            temp_file = "temp_acquisition.csv"
            acquisition(driver, output_file=temp_file)

            satis = controlled_input("Are you satisfied? (y/n): ").strip().lower()

            if satis != "y":
                print("[INFO] Restart")
                continue

            name = controlled_input("Name of movement: ").strip()
            temp_path = os.path.join(DATA_FOLDER, temp_file)
            final_path = os.path.join(DATA_FOLDER, name + ".csv")

            traitement_csv(temp_path, frequency=hz)
            check_stop()
            os.replace(temp_path, final_path)

            print(f"[INFO] Movement saved as: {final_path}")

        elif choice == "2":
            files = list_recordings()

            if not files:
                print("[INFO] No files found")

                continue

            name = controlled_input("Name of the movement to execute: ").strip()
            filepath = os.path.join(DATA_FOLDER, name)

            if not filepath.endswith(".csv"):
                filepath += ".csv"

            if not os.path.exists(filepath):
                print("File not found")

                continue

            check_stop()

            position_0(driver)

            check_stop()

            execution(driver, filepath)

        elif choice == "3":
            files = list_recordings()

            if not files:
                print("[INFO] No files found")

                continue

            name = controlled_input("Name of the movement to simulate: ").strip()
            filepath = os.path.join(DATA_FOLDER, name)

            if not filepath.endswith(".csv"):
                filepath += ".csv"

            if not os.path.exists(filepath):
                print("File not found")

                continue

            check_stop()

            simulation(filepath)

        elif choice == "4":
            break
        else:
            print("Invalid choice.")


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
            print("\n[INFO] Stop requested by supervisor")

        shutdown(driver)
    except StopRequested:
        print("\n[INFO] Program cancelled before initialization")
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