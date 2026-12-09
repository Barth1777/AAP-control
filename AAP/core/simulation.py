"""
-- AAP by Barth with SO-100 arm by LEROBOT --

GitHub repestory : https://github.com/Barth1777/AAP-control

update : 09/05/2025, 07/12/2026

Replay recorded encoder positions on the MuJoCo model without driving the physical arm.

"""

import csv
import sys
import time

from pathlib import Path

import numpy as np
import mujoco
import mujoco.viewer

from config import TWIN_OFFSETS, TWIN_DIRECTIONS
from core.program_control import check_stop, StopRequested

ROOT = Path(__file__).resolve().parent.parent
MODEL_PATH = (ROOT / "mujoco_menagerie" / "trs_so_arm100" / "so_arm100.xml")
MOTOR_IDS = (1, 2, 3, 4, 5, 6)
JOINT_NAMES = ["Rotation", "Pitch", "Elbow", "Wrist_Pitch", "Wrist_Roll", "Jaw"]
OFFSETS = np.asarray(TWIN_OFFSETS, dtype=float)
DIRECTIONS = np.asarray(TWIN_DIRECTIONS, dtype=float)
MODULO = 4096
FPS = 60


def load_simulation_trajectory(filepath):
    """
    str | Path --> tuple[np.ndarray, np.ndarray]

    Read timestamps and the six motor columns. Time starts at zero.
    Only numerical and time checks are used here, not the physical motor limits.
    """

    T = []
    P = []
    cols = [f"motor_{m}" for m in MOTOR_IDS]

    with open(filepath, "r", newline="") as file:
        reader = csv.DictReader(file)
        required = {"time", *cols}

        if not required.issubset(reader.fieldnames or []):
            raise ValueError("Invalid CSV columns")

        for row in reader:
            check_stop()

            T.append(float(row["time"]))

            P.append([float(row[column]) for column in cols])

    if not T:
        raise ValueError("Empty trajectory")

    T = np.asarray(T, dtype=float)
    P = np.asarray(P, dtype=float)

    if not np.all(np.isfinite(T)):
        raise ValueError("Invalid timestamps")

    if not np.all(np.isfinite(P)):
        raise ValueError("Invalid positions")

    if np.any(np.diff(T) <= 0):
        raise ValueError("Timestamps must be increasing")

    T -= T[0]

    return T, P


def positions_to_angles(positions):
    """
    np.ndarray --> np.ndarray

    Convert encoder steps to radians using the twin calibration.
    Wrap normal encoder values but keep positions outside the 4096-step range unwrapped.
    """
    delta = positions - OFFSETS
    delta_mod = ((delta + MODULO / 2) % MODULO - MODULO / 2)
    delta = np.where((positions >= 0) & (positions < MODULO), delta_mod, delta)

    return DIRECTIONS * delta * 2 * np.pi / MODULO


def simulation(filepath):
    """
    str | Path --> None

    Play the CSV at its recorded times in MuJoCo. Update joint geometry directly,
    without integrating the physics. Leave the viewer open at the last position.
    """
    check_stop()

    T, P = load_simulation_trajectory(filepath)
    duree = T[-1]

    print("[INFO] Simulation mode")
    print("[INFO] Physical safety checks disabled for simulation")
    print(f"[INFO] Samples: {len(T)}")
    print(f"[INFO] Duration: {duree:.3f} s")

    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    data = mujoco.MjData(model)
    adr = [model.joint(name).qposadr[0] for name in JOINT_NAMES]
    Q = np.asarray([positions_to_angles(row) for row in P])
    data.qpos[adr] = Q[0]

    mujoco.mj_forward(model, data)

    with mujoco.viewer.launch_passive(model, data, show_left_ui=False, show_right_ui=False) as viewer:
        t0 = time.perf_counter()
        completed = False

        while viewer.is_running():
            check_stop()

            t_frame = time.perf_counter()
            t = min(t_frame - t0, duree)
            k = np.searchsorted(T, t, side="right") - 1
            k = max(0, k)

            with viewer.lock():
                data.qpos[adr] = (Q[k])

                mujoco.mj_forward(model, data)

            viewer.sync()

            if t >= duree and not completed:
                completed = True

                print("[INFO] Simulation completed")
                print("[INFO] Close the viewer to return")

            dt_wait = max(0.0, 1 / FPS - (time.perf_counter() - t_frame))

            time.sleep(dt_wait)

if __name__ == "__main__":
    try:
        if len(sys.argv) != 2:
            raise ValueError("Missing CSV filepath")

        simulation(sys.argv[1])
    except StopRequested:
        print("[INFO] Simulation stopped")
    except (Exception, KeyboardInterrupt) as error:
        print(f"[ERROR] {error}")

        sys.exit(1)
