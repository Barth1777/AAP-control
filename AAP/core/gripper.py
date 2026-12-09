"""
-- AAP by Barth with SO-100 arm by LEROBOT --

GitHub repestory : https://github.com/Barth1777/AAP-control

update : 09/05/2025, 07/12/2026

Control the SO-100 gripper using motor load feedback and a temporary torque limit.

"""

import time

from math import isfinite

from config import MOTOR_LIMITS, GRIPPER_CONFIG

from core.program_control import check_stop


class GripperController:

    def __init__(self, driver):
        """
        FEURTDriver --> None

        Read the gripper settings and its calibrated encoder limits.
        """
        self.driver = driver
        self.config = GRIPPER_CONFIG.copy()
        self.motor_id = self.config["motor_id"]
        self.direction = self.config["closing_direction"]

        if self.direction not in (-1, 1):
            raise ValueError("Configure gripper closing direction first")

        lim = MOTOR_LIMITS[self.motor_id]
        self.lower = min(lim["min"], lim["max"])
        self.upper = max(lim["min"], lim["max"])
        self.initial_position = None
        self.target_position = None
        self.initial_torque_limit = None
        self.gripped = False
        self.active = False

    def read_state(self):
        """
        None --> dict

        Read the telemetry of the gripper motor.
        """
        return self.driver.read_motor_state(self.motor_id)

    def get_status(self):
        """
        None --> dict

        Motor telemetry with the current grip and target information.
        """
        state = self.read_state()

        return {
            **state,
            "gripped": self.gripped,
            "active": self.active,
            "initial_position": self.initial_position,
            "target_position": self.target_position
        }

    def _check_safety(self, state):
        """
        dict --> None

        Check the gripper position, current, load, temperature and motor error before continuing.
        """
        if state["error"] != 0:
            raise RuntimeError("Gripper internal error")

        if not self.lower <= state["position"] <= self.upper:
            raise RuntimeError("Gripper position outside limits")

        if not isfinite(state["current"]):
            raise RuntimeError("Invalid gripper current")

        if not isfinite(state["load"]):
            raise RuntimeError("Invalid gripper load")

        if abs(state["current"]) >= self.config["max_current"]:
            raise RuntimeError("Gripper excessive current")

        if abs(state["load"]) >= self.config["max_load"]:
            raise RuntimeError("Gripper excessive load")

        if state["temperature"] >= self.config["max_temperature"]:
            raise RuntimeError("Gripper excessive temperature")

    def _set_torque_limit(self, percentage):
        """
        float --> None

        Write the torque limit in register 48 (0.1 percent per register unit).
        """
        if not 0 < percentage <= 100:
            raise ValueError("Invalid torque limit")

        reg = round(percentage * 10)
        self.driver.write_register(self.motor_id, address=48, value=reg, size=2, verify=True)

    def _restore_torque_limit(self):
        """
        None --> None

        Put back the torque limit read before closing the gripper.
        """
        if self.initial_torque_limit is None:
            return

        self.driver.write_register(
            self.motor_id,
            address=48,
            value=self.initial_torque_limit,
            size=2,
            verify=True
        )

    def grab(self, target_load=None):
        """
        float | None --> dict

        Close by small encoder steps until the requested load is sustained.
        Use the configured load if none is given. Return the last motor state.
        """
        check_stop()

        self.driver._check_initialized()

        if self.active:
            raise RuntimeError("Release the gripper before grabbing again")

        if target_load is None:
            target_load = self.config["target_load"]

        if not isfinite(target_load):
            raise ValueError("Invalid target load")

        if not 0 < target_load < self.config["max_load"]:
            raise ValueError("Unsafe target load")

        if target_load >= self.config["torque_limit"]:
            raise ValueError("Target load must be below torque limit")

        state = self.read_state()

        self._check_safety(state)

        self.initial_position = state["position"]
        self.target_position = self.initial_position
        self.initial_torque_limit = (self.driver.read_register(self.motor_id, address=48, size=2))
        self.active = True
        self.gripped = False
        period = 1 / self.config["frequency"]
        pas = self.config["closing_step"]
        n_contact = 0

        try:
            self._set_torque_limit(self.config["torque_limit"])

            self.driver.move_motor(self.motor_id, self.initial_position)

            self.driver.set_torque(self.motor_id, True)

            print("[GRIPPER] Closing")

            t0 = time.perf_counter()

            while True:
                check_stop()

                t_cycle = time.perf_counter()

                if t_cycle - t0 >= self.config["timeout"]:
                    raise TimeoutError("Gripper closing timeout")

                state = self.read_state()

                self._check_safety(state)

                charge = abs(state["load"])
                I = abs(state["current"])
                p = state["position"]

                if self.driver.read_register(self.motor_id, 40) != 1:
                    raise RuntimeError("Gripper torque unexpectedly disabled")

                print(
                    f"\rPosition: {p:4d} | "
                    f"Load: {charge:5.1f}% | "
                    f"Current: {I:.3f} A | "
                    f"Temperature: {state['temperature']} C",
                    end="",
                    flush=True
                )

                if charge >= target_load:
                    n_contact += 1

                    if n_contact >= self.config["contact_samples"]:
                        self.gripped = True

                        print("\n[GRIPPER] Target load reached")

                        return state
                else:
                    n_contact = 0
                    p_next = (self.target_position + self.direction * pas)

                    if not self.lower <= p_next <= self.upper:
                        raise RuntimeError("Closing limit reached without confirmed grip")

                    self.driver.move_motor(self.motor_id, p_next)

                    self.target_position = p_next

                dt = time.perf_counter() - t_cycle

                time.sleep(max(0, period - dt))
        except BaseException:
            self.gripped = False

            self.abort()

            raise

    def release(self):
        """
        None --> None

        Open back to the position saved before grabbing, then restore the torque limit.
        """
        if not self.active:
            return

        if self.initial_position is None:
            raise RuntimeError("No initial gripper position available")

        self.driver._check_initialized()

        print("\n[GRIPPER] Releasing")

        period = 1 / self.config["frequency"]
        step = self.config["closing_step"]
        t0 = time.perf_counter()

        try:
            state = self.read_state()
            target = state["position"]

            while target != self.initial_position:
                check_stop()

                t_cycle = time.perf_counter()

                if t_cycle - t0 >= self.config["timeout"]:
                    raise TimeoutError("Gripper release timeout")

                state = self.read_state()

                self._check_safety(state)

                dp = self.initial_position - target
                dp_cmd = max(-step, min(step, dp))
                target += dp_cmd

                self.driver.move_motor(self.motor_id, target)

                self.target_position = target
                dt = time.perf_counter() - t_cycle

                time.sleep(max(0, period - dt))

            while True:
                check_stop()

                state = self.read_state()

                self._check_safety(state)

                err = abs(self.initial_position - state["position"])

                if err <= 10 and not state["moving"]:
                    break

                if time.perf_counter() - t0 >= self.config["timeout"]:
                    raise TimeoutError("Gripper failed to reach release position")

                time.sleep(period)

            self._restore_torque_limit()

            self.gripped = False
            self.active = False
            self.initial_position = None
            self.initial_torque_limit = None

            print("[GRIPPER] Released")
        except BaseException:
            self.abort()

            raise

    def abort(self):
        """
        None --> None

        Cut torque on the gripper only. Restore its settings if communication is still healthy.
        """
        self.gripped = False

        print("\n[GRIPPER] Aborting")

        try:
            self.driver.set_torque(self.motor_id, False)

            if not self.driver._communication_fault:
                self._restore_torque_limit()

                self.initial_torque_limit = None
                self.initial_position = None
                self.active = False
            else:
                print("[WARNING] Gripper parameters " "could not be verified")
        except Exception as error:
            print(f"[ERROR] Gripper abort failed: {error}")
