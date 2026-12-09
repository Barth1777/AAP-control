import time
import numpy as np
import mujoco
import mujoco.viewer

from feurt_driver import FEURTDriver


MODEL_PATH = "mujoco_menagerie/trs_so_arm100/so_arm100.xml"

MOTOR_IDS = [1, 2, 3, 4, 5, 6]

JOINT_NAMES = [
    "Rotation",
    "Pitch",
    "Elbow",
    "Wrist_Pitch",
    "Wrist_Roll",
    "Jaw"
]

# Temporary encoder reference positions
OFFSETS = np.array([2164, 3245, 977, 2190, 1080, 1743]) 

# Motor rotation directions
DIRECTIONS = np.array([1, 1, 1, 1, 1, 1])

MODULO = 4096
FREQUENCY = 50


def positions_to_angles(positions):

    # Compute signed angular differences
    delta = (positions - OFFSETS + MODULO // 2) % MODULO
    delta = delta - MODULO // 2

    return DIRECTIONS * delta * 2 * np.pi / MODULO


def main():

    # Load the virtual robot
    model = mujoco.MjModel.from_xml_path(MODEL_PATH)
    data = mujoco.MjData(model)

    # Retrieve joint position addresses
    addresses = [
        model.joint(name).qposadr[0]
        for name in JOINT_NAMES
    ]

    # Connect to the physical robot
    driver = FEURTDriver(
        configure=False,
        command_delay=0.001
    )


    try:
        # Open the 3D viewer
        with mujoco.viewer.launch_passive(
                        model,
                        data,
                        show_left_ui=False,
                        show_right_ui=False
                    ) as viewer:

            print("[INFO] Digital twin started")

            while viewer.is_running():

                start = time.perf_counter()

                # Read physical motor positions
                positions = np.array([
                    driver.read_position(i,message=False)
                    for i in MOTOR_IDS
                ], dtype=float)

                # Reject invalid encoder values
                if (
                    np.all(np.isfinite(positions))
                    and np.all(positions >= 0)
                    and np.all(positions < MODULO)
                ):

                    angles = positions_to_angles(positions)

                    # Update virtual joint positions
                    with viewer.lock():
                        data.qpos[addresses] = angles
                        mujoco.mj_forward(model, data)

                    viewer.sync()

                # Maintain the target refresh rate
                elapsed = time.perf_counter() - start
                time.sleep(max(0, 1 / FREQUENCY - elapsed))

    finally:
        driver.ser.close()
        print("[INFO] Digital twin stopped")


if __name__ == "__main__":
    main()