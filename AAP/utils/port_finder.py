"""
-- AAP by Barth with SO-100 arm by LEROBOT --

GitHub repestory : https://github.com/Barth1777/AAP-control

update : 09/05/2025, 07/12/2026

Find the serial port used by the FE-URT board.

"""
from serial.tools import list_ports

def list_all_ports():
    """
    None --> set[str]

    Return the device paths of the connected serial ports.
    """
    return set([port.device for port in list_ports.comports()])

def find_previous_port():
    """
    None --> str

    Find the arm port by comparing the USB connections before and after
    unplugging the board. Use the tty path on macOS.
    """
    print("leave the arm plugged in and press enter")
    input()
    before = list_all_ports()

    print("Unplug the robot arm and press Enter.")
    input()
    after = list_all_ports()

    missing = before - after

    if len(missing) == 0:
        raise RuntimeError("No missing ports. Check that you have unplugged the arm.")
    elif len(missing) > 1:
        raise RuntimeError(f"Several missing ports: {missing}")

    port = missing.pop()
    print(f"[INFO] Port detects automatically : {port}")

    if "/cu." in port:
        port = port.replace("/cu.", "/tty.")
    return port

def find_feurt_port():
    """
    None --> str

    Find the FE-URT by its usbserial device name, as used on macOS.
    """
    ports = list_ports.comports()
    for port in ports:
        if "usbserial" in port.device:
            tty = port.device.replace("/cu.", "/tty.")
            print(f"[INFO] FE-URT automatically detected on : {tty}")
            return tty
    raise RuntimeError("FE-URT not detected on USB ports.")