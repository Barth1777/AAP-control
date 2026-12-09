"""
-- AAP by Barth with SO-100 arm by LEROBOT --

GitHub repestory : https://github.com/Barth1777/AAP-control

update : 09/05/2025, 07/12/2026

Read, write and check recorded arm movements stored in CSV files.

"""

import os
import sys
sys.path.insert(0, os.path.abspath(
    os.path.join(os.path.dirname(__file__), "..")
))
import csv
import tempfile
from math import isfinite
from config import MOTOR_LIMITS

MAX_SPEED = 10e6
MAX_ACCELERATION = 10e6
MAX_LOCAL_ERROR = 50
MAX_TIME_INTERVAL = 0.5
MOTOR_IDS = tuple(sorted(MOTOR_LIMITS))
COLUMNS = ["time"] + [
    f"motor_{motor_id}" for motor_id in MOTOR_IDS
]

class TrajectoryError(ValueError):
    pass


def validate_trajectory(sequence):
    """
    list[dict] --> list[dict]

    Check the timestamps and the 12-bit encoder values against the motor limits.
    Check speed, acceleration and local deviations before returning the converted rows.
    """

    if len(sequence) < 2:
        raise TrajectoryError("Trajectory must contain at least two rows")

    valid = []

    for i, row in enumerate(sequence):
        line = i + 2

        if set(row.keys()) != set(COLUMNS):
            raise TrajectoryError(f"Line {line}: invalid columns")

        row_ok = {}

        for key in COLUMNS:
            try:
                value = float(row[key])

            except (ValueError, TypeError):
                raise TrajectoryError(f"Line {line}: invalid value in {key}")

            if not isfinite(value):
                raise TrajectoryError(f"Line {line}: non-finite value in {key}")

            row_ok[key] = value

        if row_ok["time"] < 0:
            raise TrajectoryError(f"Line {line}: negative timestamp")

        for m in MOTOR_IDS:
            key = f"motor_{m}"
            pos = row_ok[key]
            limits = MOTOR_LIMITS[m]
            p_min = min(limits["min"], limits["max"])
            p_max = max(limits["min"], limits["max"])

            if not pos.is_integer():
                raise TrajectoryError(
                    f"Line {line}: non-integer position "
                    f"for motor {m}"
                )

            pos = int(pos)

            if not 0 <= pos <= 4095:
                raise TrajectoryError(
                    f"Line {line}: invalid encoder position "
                    f"for motor {m}: {pos}"
                )

            if not p_min <= pos <= p_max:
                raise TrajectoryError(
                    f"Line {line}: motor {m}, "
                    f"position {pos} outside "
                    f"[{p_min}, {p_max}]"
                )

            row_ok[key] = pos

        valid.append(row_ok)

    for i in range(1, len(valid)):
        dt = (
            valid[i]["time"]
            - valid[i - 1]["time"]
        )

        if dt <= 0:
            raise TrajectoryError(f"Line {i + 2}: invalid time interval")

        if dt > MAX_TIME_INTERVAL:
            raise TrajectoryError(
                f"Line {i + 2}: excessive time interval "
                f"({dt:.4f} s)"
            )


    for m in MOTOR_IDS:
        key = f"motor_{m}"

        for i in range(1, len(valid)):
            r0 = valid[i - 1]
            r1 = valid[i]
            dt = r1["time"] - r0["time"]
            dp = r1[key] - r0[key]
            v = dp / dt

            if abs(v) > MAX_SPEED:
                raise TrajectoryError(
                    f"Line {i + 2}: motor {m}, "
                    f"excessive speed {v:.1f} steps/s"
                )

    for m in MOTOR_IDS:
        key = f"motor_{m}"

        for i in range(1, len(valid) - 1):
            r0 = valid[i - 1]
            r1 = valid[i]
            r2 = valid[i + 1]
            t0 = r0["time"]
            t1 = r1["time"]
            t2 = r2["time"]
            p0 = r0[key]
            p1 = r1[key]
            p2 = r2[key]
            dt1 = t1 - t0
            dt2 = t2 - t1
            v1 = (p1 - p0) / dt1
            v2 = (p2 - p1) / dt2
            a = (2 * (v2 - v1) / (dt1 + dt2))

            if abs(a) > MAX_ACCELERATION:
                raise TrajectoryError(
                    f"Line {i + 2}: motor {m}, "
                    f"excessive acceleration "
                    f"{a:.1f} steps/s2"
                )

            p_interp = (p0 + (p2 - p0) * dt1 / (dt1 + dt2))
            err = abs(p1 - p_interp)

            if err > MAX_LOCAL_ERROR:
                raise TrajectoryError(
                    f"Line {i + 2}: motor {m}, "
                    f"local outlier of {err:.1f} steps"
                )

    return valid


def load_trajectory(filepath):
    """
    str --> list[dict]

    Read a movement from a CSV file and check it before sending it to the arm.
    """

    print(f"[INFO] Loading trajectory: {filepath}")

    with open(filepath, mode="r", newline="") as file:
        reader = csv.DictReader(file, strict=True)

        if (
            reader.fieldnames is None
            or len(reader.fieldnames) != len(COLUMNS)
            or set(reader.fieldnames) != set(COLUMNS)
        ):
            raise TrajectoryError("Invalid CSV header")

        sequence = list(reader)

    sequence = validate_trajectory(sequence)

    print(
        f"[OK] Trajectory validated: "
        f"{len(sequence)} samples"
    )

    return sequence


def save_trajectory(filepath, sequence):
    """
    str, list[dict] --> str

    Check the movement and write it to a temporary file before replacing the CSV.
    Returns the absolute path of the saved file.
    """

    sequence = validate_trajectory(sequence)
    filepath = os.path.abspath(filepath)
    folder = os.path.dirname(filepath)

    os.makedirs(folder, exist_ok=True)

    tmp_path = None

    try:


        with tempfile.NamedTemporaryFile(
            mode="w",
            newline="",
            dir=folder,
            delete=False
        ) as file:
            tmp_path = file.name
            writer = csv.DictWriter(
                file,
                fieldnames=COLUMNS
            )

            writer.writeheader()
            writer.writerows(sequence)

        os.replace(tmp_path, filepath)

    finally:
        if tmp_path and os.path.exists(tmp_path):
            os.remove(tmp_path)

    print(f"[OK] Trajectory saved: {filepath}")

    return filepath


def analyse_trajectory(sequence):
    """
    list[dict] --> dict

    Compute the position range, peak speed and acceleration of each motor.
    Also measure the largest deviation from the line between neighbouring samples.
    """

    sequence = validate_trajectory(sequence)
    results = {}

    for m in MOTOR_IDS:
        key = f"motor_{m}"
        P = [row[key] for row in sequence]
        T = [row["time"] for row in sequence]
        V = []
        A = []
        E = []

        for i in range(1, len(sequence)):
            dt = T[i] - T[i - 1]
            v = (
                P[i] - P[i - 1]
            ) / dt

            V.append(v)

        for i in range(1, len(V)):
            dt = (T[i + 1] - T[i - 1]) / 2
            a = (
                V[i] - V[i - 1]
            ) / dt

            A.append(a)

            alpha = (
                (T[i] - T[i - 1])
                / (T[i + 1] - T[i - 1])
            )

            p_interp = P[i - 1] + alpha * (P[i + 1] - P[i - 1])

            E.append(abs(P[i] - p_interp))

        results[m] = {
            "min_position": min(P),
            "max_position": max(P),
            "max_speed": max(map(abs, V), default=0),
            "max_acceleration": max(
                map(abs, A), default=0
            ),
            "max_local_error": max(E, default=0)
        }

    return results
