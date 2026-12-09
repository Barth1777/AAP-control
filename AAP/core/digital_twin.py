"""
-- AAP by Barth with SO-100 arm by LEROBOT --

GitHub repestory : https://github.com/Barth1777/AAP-control

update : 09/05/2025, 07/12/2026

Display live SO-100 joint positions in MuJoCo using telemetry from the active AAP program.

"""

import json
import sys
import time

from pathlib import Path

import numpy as np
import mujoco
import mujoco.viewer

from core.telemetry import read_telemetry
from config import TWIN_OFFSETS, TWIN_DIRECTIONS

ROOT = Path(__file__).resolve().parent.parent
MODEL_PATH = (ROOT / "mujoco_menagerie/trs_so_arm100/so_arm100.xml")
MOTOR_IDS = [1, 2, 3, 4, 5, 6]
JOINT_NAMES = ["Rotation", "Pitch", "Elbow", "Wrist_Pitch", "Wrist_Roll", "Jaw"]
OFFSETS = np.array(TWIN_OFFSETS)
DIRECTIONS = np.array(TWIN_DIRECTIONS)
MODULO = 4096
FREQUENCY = 50
MAX_DATA_AGE = 1.0


def positions_to_angles(positions):
    """
    np.ndarray --> np.ndarray

    Convert the six encoder values to joint angles in radians with calibrated offsets and directions.
    """
    delta = (positions - OFFSETS + MODULO // 2) % MODULO
    delta = delta - MODULO // 2

    return DIRECTIONS * delta * 2 * np.pi / MODULO


def read_source(source_file):
    """
    Path --> Path | None

    Read the session directory from the source JSON written by the visualization manager.
    """
    try:
        source = json.loads(source_file.read_text(encoding="utf-8"))
        session_dir = source.get("session_dir")

        if session_dir is None:
            return None

        return Path(session_dir)
    except (OSError, ValueError, TypeError):
        return None


def read_positions(session_dir):
    """
    str | Path | None --> np.ndarray | None

    Read the six encoder positions from the current session. Ignore stale, missing or invalid readings.
    """
    if session_dir is None:
        return None

    telemetry = read_telemetry(session_dir)

    if telemetry is None:
        return None

    try:
        age = (time.monotonic() - telemetry["monotonic_timestamp"])

        if age > MAX_DATA_AGE:
            return None

        motors = telemetry["motors"]
        P = []

        for m in MOTOR_IDS:
            state = motors[str(m)]
            age = (time.perf_counter() - state["monotonic_timestamp"])

            if age > MAX_DATA_AGE:
                return None

            P.append(state["position"])

        P = np.array(P, dtype=float)

        if not (np.all(np.isfinite(P)) and np.all(P >= 0) and np.all(P < MODULO)):
            return None

        return P
    except (KeyError, TypeError, ValueError):
        return None


def main(source_file):
    """
    str | Path --> None

    Run the viewer, follow the current telemetry source and update the joints when the arm moves.
    Close when the manager removes its source file.
    """
    source_file = Path(source_file)
    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    data = mujoco.MjData(model)
    adr = [model.joint(name).qposadr[0] for name in JOINT_NAMES]
    P_prev = None

    mujoco.mj_forward(model, data)

    with mujoco.viewer.launch_passive(model, data, show_left_ui=False, show_right_ui=False) as viewer:
        print("[INFO] Digital twin started")

        while viewer.is_running():
            t0 = time.perf_counter()

            if not source_file.exists():
                break

            session_dir = read_source(source_file)
            P = read_positions(session_dir)

            if P is not None:
                if (P_prev is None or not np.array_equal(P, P_prev)):
                    q = positions_to_angles(P)

                    with viewer.lock():
                        data.qpos[adr] = q

                        mujoco.mj_forward(model, data)

                    P_prev = P.copy()

            viewer.sync()

            dt = time.perf_counter() - t0

            time.sleep(max(0, 1 / FREQUENCY - dt))

    print("[INFO] Digital twin stopped")

if __name__ == "__main__":
    main(sys.argv[1])
