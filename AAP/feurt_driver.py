"""
-- AAP by Barth with SO-100 arm by LEROBOT --

GitHub repestory : https://github.com/Barth1777/AAP-control

update : 09/05/2025, 07/12/2026

Low-level FE-URT serial driver for the six SO-100 motors. Handles packets, register access,
initialization, motor protection, torque control and synchronous communication.

"""
import serial
import time
from time import sleep
from threading import RLock
from numbers import Integral, Real
from math import isfinite

from utils.port_finder import find_feurt_port
from config import MOTOR_LIMITS,MOTOR_PROTECTIONS

class FEURTDriver:
    def __init__(self, baudrate=1_000_000, command_delay=0.01, configure=True, allow_torque_enabled=False):
        """
        int, float, bool, bool --> None

        Open the serial port and initialize the six motors. Close the port if
        initialization raises an error.
        """
        self.command_delay = command_delay
        self.motor_ids = tuple(range(1, 7))

        self.initialized = False
        self.configure = configure

        self._bus_lock = RLock()
        self._response_levels = {}
        self._communication_fault = False

        port = find_feurt_port()

        self.ser = serial.Serial(port, baudrate=baudrate, timeout=0.1, write_timeout=0.1)

        print(f"[INFO] Connected to {port} at {baudrate} bauds")

        try:
            self.allow_torque_enabled = allow_torque_enabled
            self.initialisation(configure=self.configure)
        except Exception:
            self.ser.close()
            raise

    def reconnect(self, baudrate=1_000_000):
        """
        int --> None

        Restart the serial connection and run the same initialization checks.
        """
        with self._bus_lock:
            self.initialized = False

            print("[INFO] Serial port restart...")

            self.ser.close()
            sleep(0.5)

            port = find_feurt_port()

            self.ser = serial.Serial(port, baudrate=baudrate, timeout=0.1, write_timeout=0.1)

            self._communication_fault = False

            try:
                self.initialisation(configure=self.configure)
            except Exception:
                self.ser.close()
                raise

            print("[INFO] Serial port reconnected")

    def close(self):
        """
        None --> None

        Close the serial port under the bus lock and mark the driver uninitialized.
        """
        with self._bus_lock:
            self.initialized = False
            self.ser.close()

            print("[INFO] Serial port closed")

    def _check_motor_id(self, motor_id):
        """
        int --> None

        Reject IDs that do not belong to this arm, including booleans.
        """
        if (
            not isinstance(motor_id, Integral)
            or isinstance(motor_id, bool)
            or motor_id not in self.motor_ids
        ):
            raise ValueError(f"Invalid motor ID: {motor_id}")

    def _check_initialized(self):
        """
        None --> None

        Reject commands if initialization is incomplete or communication has failed.
        """
        if not self.initialized:
            raise RuntimeError("Driver is not initialized")

        if self._communication_fault:
            raise RuntimeError("Communication fault detected")

    def _communication_error(self):
        """
        None --> None

        Latch a bus fault and prevent further normal motor commands.
        """
        self.initialized = False
        self._communication_fault = True

    def decode_error(self, error):
        """
        int --> list[str]

        Decode the error bits returned by a motor into their corresponding messages.
        """
        error_names = {
            0: "Voltage error",
            1: "Sensor error",
            2: "Temperature error",
            3: "Overcurrent error",
            4: "Angle error",
            5: "Overload error",
            6: "Unknown error bit 6",
            7: "Unknown error bit 7"
        }

        return [
            name
            for bit, name in error_names.items()
            if error & (1 << bit)
        ]

    def send_command(self, motor_id, instruction, params):
        """
        int, int, list[int] --> None

        Build a unicast packet with its complemented checksum and send it over the FE-URT
        bus.
        """
        self._check_motor_id(motor_id)

        if self._communication_fault:
            raise RuntimeError("Communication fault detected")

        if len(params) > 253:
            raise ValueError("Packet too large")

        with self._bus_lock:
            try:
                trame = bytearray([ 0xFF, 0xFF, motor_id, len(params) + 2, instruction ])

                trame.extend(params)

                chk = (~sum(trame[2:])) & 0xFF

                trame.append(chk)

                n_written = self.ser.write(trame)

                if n_written != len(trame):
                    raise RuntimeError("Incomplete packet transmission")

                self.ser.flush()

                if self.command_delay > 0:
                    sleep(self.command_delay)
            except Exception:
                self._communication_error()
                raise

    def receive_response(self, motor_id, data_length=0):
        """
        int, int --> bytes

        Read a reply of the expected length and ID, checking its header, checksum and error
        byte. Return only the payload.
        """
        self._check_motor_id(motor_id)

        with self._bus_lock:
            try:
                entete = self.ser.read(4)

                if len(entete) != 4:
                    raise RuntimeError(f"Motor {motor_id}: response timeout")

                if entete[:2] != b"\xff\xff":
                    raise RuntimeError("Invalid response header")

                if entete[2] != motor_id:
                    raise RuntimeError(f"Unexpected motor ID: {entete[2]}, " f"expected {motor_id}")

                n_data = entete[3]

                if n_data != data_length + 2:
                    raise RuntimeError(f"Motor {motor_id}: invalid response length")

                payload = self.ser.read(n_data)

                if len(payload) != n_data:
                    raise RuntimeError("Incomplete response")

                trame = entete + payload

                if (sum(trame[2:]) & 0xFF) != 0xFF:
                    raise RuntimeError("Invalid response checksum")

                error = payload[0]

                if error != 0:
                    faults = self.decode_error(error)

                    raise RuntimeError(f"Motor {motor_id}: " f"{', '.join(faults)}")

                return payload[1:-1]
            except Exception:
                self._communication_error()
                raise

    def read_register(self, motor_id, address, size=1):
        """
        int, int, int --> int

        Read one or two register bytes and decode them in little-endian order.
        """
        self._check_motor_id(motor_id)

        if size not in (1, 2):
            raise ValueError("Invalid register size")

        if not isinstance(address, Integral):
            raise ValueError("Invalid register address")

        if not 0 <= address <= 256 - size:
            raise ValueError("Invalid register address")

        with self._bus_lock:
            self.send_command(motor_id, 0x02, [address, size])

            data = self.receive_response(motor_id, size)

            return int.from_bytes(data, byteorder="little")

    def write_register(self, motor_id, address, value, size=1, verify=True):
        """
        int, int, int, int, bool --> None

        Write a register without touching protected addresses. Read back the value when
        verification is requested.
        """
        self._check_motor_id(motor_id)

        if size not in (1, 2):
            raise ValueError("Invalid register size")

        if not isinstance(address, Integral):
            raise ValueError("Invalid register address")

        if not 0 <= address <= 256 - size:
            raise ValueError("Invalid register address")

        if (
            not isinstance(value, Integral)
            or isinstance(value, bool)
        ):
            raise ValueError("Register value must be an integer")

        if not 0 <= value < 256 ** size:
            raise ValueError("Register value out of bounds")

        protected = {
            5, 6, 8, 18, 30, 31, 32, 33
        }

        addr_written = set(range(address, address + size))

        if addr_written & protected:
            raise ValueError("Protected register modification forbidden")

        if 40 in addr_written:
            if address != 40 or size != 1 or value not in (0, 1):
                raise ValueError("Invalid torque command")

        data = list(int(value).to_bytes(size, "little"))

        with self._bus_lock:
            try:
                resp_level = self._response_levels[motor_id]

                self.send_command(motor_id, 0x03, [address] + data)

                if resp_level == 1:
                    self.receive_response(motor_id, data_length=0)

                if verify:
                    v_read = self.read_register(motor_id, address, size)

                    if v_read != value:
                        raise RuntimeError(
                            f"Motor {motor_id}: "
                            f"register {address}, "
                            f"expected {value}, received {v_read}"
                        )
            except Exception:
                self._communication_error()
                raise

    @staticmethod
    def decode_signed(value, sign_bit=15):
        """
        int, int --> int

        Decode the sign-magnitude format used by the motor registers.
        """
        mask = 1 << sign_bit

        mag = value & (mask - 1)

        if value & mask:
            return -mag

        return mag

    def read_motor_state(self, motor_id):
        """
        int --> dict

        Read the 15-byte telemetry block starting at register 56. Convert load, voltage,
        speed and current to the existing output units.
        """
        self._check_motor_id(motor_id)

        with self._bus_lock:
            self.send_command(motor_id, 0x02, [56, 15])

            data = self.receive_response(motor_id, data_length=15)

            def read_word(index):
                """
                int --> int

                Read two little-endian bytes from the telemetry payload at the given
                offset.
                """
                return int.from_bytes(data[index:index + 2], byteorder="little")

            p = self.decode_signed(read_word(0))
            v = self.decode_signed(read_word(2))
            charge = self.decode_signed(read_word(4), 10)
            I_raw = self.decode_signed(read_word(13))

            return {
                "id": motor_id,
                "position": p,
                "speed": v,
                "speed_deg_s": v * 360 / 4096,
                "load": charge / 10,
                "voltage": data[6] / 10,
                "temperature": data[7],
                "pending_instruction": data[8],
                "error": data[9],
                "moving": bool(data[10]),
                "current": I_raw * 0.0065
            }

    def read_position(self, motor_id, message=True):
        """
        int, bool --> int

        Read the encoder position from register 56; reject values outside 0 to 4095.
        """
        p = self.read_register(motor_id, address=56, size=2)

        if not 0 <= p <= 4095:
            self.initialized = False

            raise RuntimeError(f"Motor {motor_id}: invalid position {p}")

        if message:
            print(f"[INFO] Motor {motor_id} " f"Current position = {p}")

        return p

    def initialisation(self, configure=False):
        """
        bool --> bool

        Check all six motors before writing anything. Prepare protection changes, apply
        them in a safe order if allowed, and verify the registers.
        """
        with self._bus_lock:
            self.initialized = False
            self._response_levels.clear()

            if self._communication_fault:
                raise RuntimeError("Reconnect before initialization")

            print("[INFO] Starting motor initialization")

            protections = {
                13: (1, MOTOR_PROTECTIONS["max_temperature"]),
                14: (1, round(MOTOR_PROTECTIONS["max_voltage"] * 10)),
                15: (1, round(MOTOR_PROTECTIONS["min_voltage"] * 10)),
                28: (2, MOTOR_PROTECTIONS["max_current"]),
                34: (1, MOTOR_PROTECTIONS["residual_torque"]),
                35: (1, MOTOR_PROTECTIONS["overload_delay"]),
                36: (1, MOTOR_PROTECTIONS["overload_threshold"]),
                38: (1, MOTOR_PROTECTIONS["overcurrent_delay"])
            }

            if set(MOTOR_LIMITS) != set(self.motor_ids):
                raise RuntimeError("Invalid MOTOR_LIMITS IDs")

            for m in self.motor_ids:
                lim = MOTOR_LIMITS[m]

                p_min = min(lim["min"], lim["max"])
                p_max = max(lim["min"], lim["max"])
                modulo = lim["modulo"]

                if not all(
                    isinstance(v, Integral)
                    and not isinstance(v, bool)
                    for v in (p_min, p_max, modulo)
                ):
                    raise ValueError("Invalid limit data type")

                if modulo != 4096:
                    raise RuntimeError(f"Motor {m}: invalid modulo")

                if not 0 <= p_min < p_max < modulo:
                    raise RuntimeError(f"Motor {m}: " "invalid or wrapped position limits")

            self.ser.flush()
            sleep(0.1)
            self.ser.reset_input_buffer()

            print("[INFO] Checking motor status")

            for m in self.motor_ids:
                self._check_motor_configuration(m)

            regs_by_motor = {}
            changes_by_motor = {}

            for m in self.motor_ids:
                lim = MOTOR_LIMITS[m]

                protection_mask = (self.read_register(m, 19) | MOTOR_PROTECTIONS["protection_mask"])

                p_min = min(lim["min"], lim["max"])
                p_max = max(lim["min"], lim["max"])

                settings = {
                **protections,
                    9: (2, p_min),
                    11: (2, p_max),
                    19: (1, protection_mask)
                }

                old_regs = {
                    address: self.read_register(m, address, size)
                    for address, (size, value)
                    in settings.items()
                }

                to_write = {
                    address: (size, value)
                    for address, (size, value)
                    in settings.items()
                    if old_regs[address] != value
                }

                if p_min >= old_regs[11]:
                    limit_order = [11, 9]
                else:
                    limit_order = [9, 11]

                order = (list(protections) + limit_order + [19])

                regs_by_motor[m] = settings
                changes_by_motor[m] = (to_write, order)

                for address, (size, value) in to_write.items():
                    print(
                        f"[CONFIG] Motor {m} | "
                        f"Register {address}: "
                        f"{old_regs[address]} -> {value}"
                    )

            if not configure:
                if any(to_write for to_write, _ in changes_by_motor.values()):
                    print("[WARNING] Configuration changes required")

                    print("[WARNING] Driver remains disabled")

                    return False

            for m in self.motor_ids:
                to_write, order = changes_by_motor[m]

                if to_write:
                    try:
                        self.write_register(m, 55, 0)

                        for address in order:
                            if address not in to_write:
                                continue

                            size, value = to_write[address]

                            self.write_register(m, address, value, size)

                            print(f"[OK] Motor {m} | " f"Register {address} = {value}")
                    finally:
                        if not self._communication_fault:
                            self.write_register(m, 55, 1)
                        else:
                            print(f"[CRITICAL] Motor {m}: " "EEPROM lock status unknown")
                elif self.read_register(m, 55) != 1:
                    if not configure:
                        print(f"[WARNING] Motor {m}: " "EEPROM is not locked")

                        return False

                    self.write_register(m, 55, 1)

                for address, (size, v_ref) in (regs_by_motor[m].items()):
                    v_read = self.read_register(m, address, size)

                    if v_read != v_ref:
                        raise RuntimeError(f"Motor {m}: " f"register {address} mismatch")

            print("[INFO] Performing final safety checks")

            for m in self.motor_ids:
                self._check_motor_configuration(m)

            self.initialized = True

            print("[OK] All motors initialized successfully")

            return True

    def _check_motor_configuration(self, motor_id):
        """
        int --> None

        Check ID, operating mode, resolution, response level, torque and live telemetry
        against the arm limits.
        """
        id_read = self.read_register(motor_id, 5)

        if id_read != motor_id:
            raise RuntimeError(f"Motor {motor_id}: ID mismatch")

        mode = self.read_register(motor_id, 33)

        if mode != 0:
            raise RuntimeError(f"Motor {motor_id}: invalid mode {mode}")

        res = self.read_register(motor_id, 30)

        if res != 1:
            raise RuntimeError(f"Motor {motor_id}: invalid resolution")

        resp_level = self.read_register(motor_id, 8)

        if resp_level not in (0, 1):
            raise RuntimeError(f"Motor {motor_id}: invalid response level")

        self._response_levels[motor_id] = resp_level

        torque = self.read_register(motor_id, 40)

        if torque != 0:
            if not self.allow_torque_enabled:
                raise RuntimeError(f"Motor {motor_id}: torque is enabled")

            print(f"[INFO] Motor {motor_id}: " "Torque already enabled")

        state = self.read_motor_state(motor_id)

        lim = MOTOR_LIMITS[motor_id]
        p_min = min(lim["min"], lim["max"])
        p_max = max(lim["min"], lim["max"])

        if state["pending_instruction"] != 0:
            raise RuntimeError(f"Motor {motor_id}: pending instruction")

        if state["error"] != 0:
            errors = self.decode_error(state["error"])

            raise RuntimeError(f"Motor {motor_id}: {', '.join(errors)}")

        if not p_min <= state['position'] <= p_max:
            raise RuntimeError(
                f"Motor {motor_id}: unsafe current position "
                f"{state['position']} "
                f"(allowed range: {p_min} - {p_max})"
            )

        if not 6.0 <= state["voltage"] <= 7.4:
            raise RuntimeError(f"Motor {motor_id}: unsafe voltage " f"{state['voltage']} V")

        if state["temperature"] >= 60:
            raise RuntimeError(f"Motor {motor_id}: excessive temperature")

        if abs(state["current"]) >= 2.002:
            raise RuntimeError(f"Motor {motor_id}: excessive current")

        if abs(state["load"]) >= 80:
            raise RuntimeError(f"Motor {motor_id}: excessive load")

        print(
            f"[OK] Motor {motor_id} | "
            f"Position: {state['position']} | "
            f"Voltage: {state['voltage']:.1f} V | "
            f"Temperature: {state['temperature']} C | "
            f"Current: {state['current']:.3f} A | "
            f"Load: {state['load']:.1f} %"
        )

    def move_motor(self, motor_id, position):
        """
        int, int --> None

        Send an encoder target within the calibrated limits of the selected joint.
        """
        self._check_motor_id(motor_id)

        with self._bus_lock:
            self._check_initialized()

            if (
                not isinstance(position, Integral)
                or isinstance(position, bool)
            ):
                raise ValueError("Position must be an integer")

            lim = MOTOR_LIMITS[motor_id]

            p_min = min(lim["min"], lim["max"])
            p_max = max(lim["min"], lim["max"])

            if not p_min <= position <= p_max:
                raise ValueError(
                    f"Motor {motor_id}: "
                    f"unsafe target {position}, "
                    f"allowed range [{p_min}, {p_max}]"
                )

            self.write_register(motor_id, address=42, value=position, size=2, verify=True)

    def set_torque(self, motor_id, enable):
        """
        int, bool --> None

        Enable torque only after setting the target to the measured position. Always
        attempt torque-off, even after a bus fault.
        """
        self._check_motor_id(motor_id)

        if not isinstance(enable, bool):
            raise ValueError("Enable must be a boolean")

        with self._bus_lock:
            if not enable:
                try:
                    trame = bytearray([ 0xFF, 0xFF, motor_id, 0x04, 0x03, 0x28, 0x00 ])

                    trame.append((~sum(trame[2:])) & 0xFF)

                    n_written = self.ser.write(trame)

                    if n_written != len(trame):
                        raise RuntimeError("Incomplete transmission")

                    self.ser.flush()

                    if not self._communication_fault:
                        if self._response_levels.get(motor_id) == 1:
                            self.receive_response(motor_id, 0)

                        if self.read_register(motor_id, 40) != 0:
                            raise RuntimeError("Torque disable failed")

                        print(f"[INFO] Motor {motor_id} Torque OFF")
                    else:
                        print(f"[WARNING] Motor {motor_id}: " "Torque OFF sent but not verified")
                except Exception:
                    self._communication_error()
                    raise

                return

            self._check_initialized()

            torque = self.read_register(motor_id, 40)

            if torque == 1:
                return

            if torque != 0:
                raise RuntimeError("Invalid torque state")

            p = self.read_position(motor_id, False)

            lim = MOTOR_LIMITS[motor_id]

            p_min = min(lim["min"], lim["max"])
            p_max = max(lim["min"], lim["max"])

            if not p_min <= p <= p_max:
                raise RuntimeError("Unsafe current position")

            self.move_motor(motor_id, p)

            self.write_register(motor_id, 40, 1)

            print(f"[INFO] Motor {motor_id} Torque ON")

    def convert_position(self, motor_id, virtual_position, virtual_max=4000):
        """
        int, float, float --> int

        Map a virtual position to the calibrated encoder range, including reversed joints.
        """
        self._check_motor_id(motor_id)

        if not isfinite(virtual_max) or virtual_max <= 0:
            raise ValueError("Invalid virtual maximum")

        if not isfinite(virtual_position):
            raise ValueError("Invalid virtual position")

        if not 0 <= virtual_position <= virtual_max:
            raise ValueError("Virtual position out of bounds")

        lim = MOTOR_LIMITS[motor_id]

        p_min = lim["min"]
        p_max = lim["max"]

        alpha = virtual_position / virtual_max
        p = p_min + alpha * (p_max - p_min)

        return int(p)

    def relax_all(self):
        """
        None --> None

        Broadcast torque-off, then verify register 40 on each motor separately. Preserve
        the previous fault state.
        """
        with self._bus_lock:
            was_initialized = self.initialized
            was_faulted = self._communication_fault

            self.initialized = False

            print("[INFO] Disabling all motor torques")

            trame = bytes([ 0xFF, 0xFF, 0xFE, 0x04, 0x03, 0x28, 0x00, 0xD2 ])

            try:
                n_written = self.ser.write(trame)

                if n_written != len(trame):
                    raise RuntimeError("Incomplete transmission")

                self.ser.flush()
            except Exception:
                self._communication_error()
                raise

            sleep(0.1)
            self.ser.reset_input_buffer()

            self._communication_fault = False

            failed_ids = []

            for m in self.motor_ids:
                try:
                    torque = self.read_register(m, 40)

                    if torque != 0:
                        raise RuntimeError("Torque still enabled")

                    print(f"[OK] Motor {m}: Torque OFF")
                except Exception as error:
                    failed_ids.append(m)

                    print(f"[ERROR] Motor {m}: " f"Torque state not verified: {error}")

                    sleep(0.2)
                    self.ser.reset_input_buffer()
                    self._communication_fault = False

            if failed_ids:
                self._communication_error()

                raise RuntimeError(f"Torque disable not verified for motors: {failed_ids}")

            print("[OK] All motor torques disabled")

            self.initialized = was_initialized and not was_faulted

            self._communication_fault = was_faulted

    @staticmethod
    def emergency_relax(baudrate=1_000_000):
        """
        int --> None

        Send the broadcast torque-off packet without initializing the driver. This does not
        verify the motor states.
        """
        port = find_feurt_port()

        trame = bytearray([ 0xFF, 0xFF, 0xFE, 0x04, 0x03, 0x28, 0x00 ])

        trame.append((~sum(trame[2:])) & 0xFF)

        with serial.Serial(port, baudrate=baudrate, timeout=0.1, write_timeout=0.1) as ser:
            n_written = ser.write(trame)

            if n_written != len(trame):
                raise RuntimeError("Incomplete transmission")

            ser.flush()

            print("[INFO] Broadcast torque OFF sent")
            print("[WARNING] Motor torque states not verified")

    def _send_sync_command(self, instruction, params):
        """
        int, list[int] --> None

        Send a broadcast Sync Read or Sync Write instruction with its checksum.
        """
        if instruction not in (0x82, 0x83):
            raise ValueError("Invalid synchronous instruction")

        if len(params) > 253:
            raise ValueError("Packet too large")

        with self._bus_lock:
            self._check_initialized()

            trame = bytearray([ 0xFF, 0xFF, 0xFE, len(params) + 2, instruction ])

            trame.extend(params)

            chk = (~sum(trame[2:])) & 0xFF

            trame.append(chk)

            try:
                n_written = self.ser.write(trame)

                if n_written != len(trame):
                    raise RuntimeError("Incomplete synchronous transmission")

                self.ser.flush()

                if self.command_delay > 0:
                    sleep(self.command_delay)
            except BaseException:
                self._communication_error()

                raise

    def sync_read(self, address, size, motor_ids=None):
        """
        int, int, iterable[int] | None --> dict[int, bytes]

        Read the same register block from selected motors in one request. Collect replies
        in the requested ID order.
        """
        if motor_ids is None:
            motor_ids = self.motor_ids

        motor_ids = tuple(motor_ids)

        if not motor_ids:
            raise ValueError("No motor selected")

        if (
            not isinstance(address, Integral)
            or isinstance(address, bool)
            or not isinstance(size, Integral)
            or isinstance(size, bool)
        ):
            raise ValueError("Invalid address or size")

        if not 1 <= size <= 253:
            raise ValueError("Invalid data size")

        if not 0 <= address <= 256 - size:
            raise ValueError("Invalid register address")

        for m in motor_ids:
            self._check_motor_id(m)

        if len(set(motor_ids)) != len(motor_ids):
            raise ValueError("Duplicate motor IDs")

        params = [
            int(address),
            int(size)
        ]

        params.extend(int(m) for m in motor_ids)

        with self._bus_lock:
            self._check_initialized()

            try:
                self._send_sync_command(0x82, params)

                replies = {}

                for m in motor_ids:
                    replies[m] = (self.receive_response( m, data_length=size ))

                return replies
            except BaseException:
                self._communication_error()

                raise

    def sync_write(self, address, size, values, verify=True):
        """
        int, int, dict[int, int], bool --> None

        Write target positions together after validating every joint. Sync Write has no
        acknowledgement; optionally read back the targets.
        """
        if not isinstance(values, dict):
            raise ValueError("Values must be a dictionary")

        if not values:
            raise ValueError("No motor selected")

        if not isinstance(verify, bool):
            raise ValueError("Verify must be a boolean")

        if (
            not isinstance(address, Integral)
            or isinstance(address, bool)
            or not isinstance(size, Integral)
            or isinstance(size, bool)
        ):
            raise ValueError("Invalid address or size")

        if address != 42 or size != 2:
            raise ValueError("Sync Write is restricted to target positions")

        values = values.copy()

        params = [
            int(address),
            int(size)
        ]

        with self._bus_lock:
            self._check_initialized()

            for m, value in values.items():
                self._check_motor_id(m)

                if (
                    not isinstance(value, Integral)
                    or isinstance(value, bool)
                ):
                    raise ValueError(f"Motor {m}: " "Position must be an integer")

                if not 0 <= value <= 4095:
                    raise ValueError(f"Motor {m}: " "Invalid encoder position")

                lim = MOTOR_LIMITS[m]

                p_min = min(lim["min"], lim["max"])

                p_max = max(lim["min"], lim["max"])

                if not p_min <= value <= p_max:
                    raise ValueError(
                        f"Motor {m}: "
                        f"unsafe target {value}, "
                        f"allowed range [{p_min}, {p_max}]"
                    )

                params.append(int(m))

                params.extend(int(value).to_bytes( size, byteorder="little" ))

            try:
                self._send_sync_command(0x83, params)

                if verify:
                    replies = self.sync_read(address, size, motor_ids=tuple(values))

                    for m, p_cmd in values.items():
                        p_read = int.from_bytes(replies[m], byteorder="little")

                        if p_read != p_cmd:
                            raise RuntimeError(
                                f"Motor {m}: "
                                f"register {address}, "
                                f"expected {p_cmd}, "
                                f"received {p_read}"
                            )
            except BaseException:
                self._communication_error()

                raise

    def move_all(self, positions, verify=True):
        """
        dict[int, int], bool --> None

        Send one target per motor using Sync Write; all six IDs must be present.
        """
        if not isinstance(positions, dict):
            raise ValueError("Positions must be a dictionary")

        if set(positions) != set(self.motor_ids):
            raise ValueError("Positions must contain all motor IDs")

        self.sync_write(address=42, size=2, values=positions, verify=verify)

    def read_all_positions(self, message=False):
        """
        bool --> dict[int, int]

        Read the six encoder positions with Sync Read and reject invalid encoder values.
        """
        with self._bus_lock:
            replies = self.sync_read(address=56, size=2)

            P = {}

            for m, data in replies.items():
                p = int.from_bytes(data, byteorder="little")

                if not 0 <= p <= 4095:
                    self.initialized = False

                    raise RuntimeError(f"Motor {m}: " f"invalid position {p}")

                P[m] = p

            if message:
                for m, p in P.items():
                    print(f"[INFO] Motor {m} " f"Current position = {p}")

            return P

    def read_all_motor_states(self):
        """
        None --> dict[int, dict]

        Read all six telemetry blocks in one Sync Read and keep the same fields and units
        as read_motor_state.
        """
        with self._bus_lock:
            replies = self.sync_read(address=56, size=15)

            states = {}

            for m, data in replies.items():
                def read_word(index):
                    """
                    int --> int

                    Read two little-endian bytes from the telemetry payload at the given
                    offset.
                    """
                    return int.from_bytes(data[index:index + 2], byteorder="little")

                p = self.decode_signed(read_word(0))

                v = self.decode_signed(read_word(2))

                charge = self.decode_signed(read_word(4), 10)

                I_raw = self.decode_signed(read_word(13))

                if not 0 <= p <= 4095:
                    self.initialized = False

                    raise RuntimeError(f"Motor {m}: " f"invalid position {p}")

                states[m] = {
                    "id": m,
                    "position": p,
                    "speed": v,
                    "speed_deg_s": v * 360 / 4096,
                    "load": charge / 10,
                    "voltage": data[6] / 10,
                    "temperature": data[7],
                    "pending_instruction": data[8],
                    "error": data[9],
                    "moving": bool(data[10]),
                    "current": I_raw * 0.0065
                }

            return states
