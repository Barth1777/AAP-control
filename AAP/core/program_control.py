"""
-- AAP by Barth with SO-100 arm by LEROBOT --

GitHub repestory : https://github.com/Barth1777/AAP-control

update : 09/05/2025, 07/12/2026

Allow AAP scripts to respond to supervisor stop requests, including while waiting for input.

"""

import os
import sys
import select

from pathlib import Path


class StopRequested(Exception):
    pass


def stop_requested():
    """
    None --> bool

    Check whether the supervisor has created the stop file.
    """
    path = os.environ.get("AAP_STOP_FILE")

    if path is None:
        return False

    return Path(path).exists()


def check_stop():
    """
    None --> None

    Raise StopRequested if the active script has been asked to stop.
    """
    if stop_requested():
        raise StopRequested()


def controlled_input(prompt=""):
    """
    str --> str

    Read a line from the terminal while checking for stop requests every 0.1 s.
    Use normal input when there is no supervisor.
    """
    check_stop()

    if os.environ.get("AAP_STOP_FILE") is None:
        return input(prompt)

    print(prompt, end="", flush=True)

    while True:
        check_stop()

        ready, _, _ = select.select([sys.stdin], [], [], 0.1)

        if ready:
            line = sys.stdin.readline()

            if not line:
                raise EOFError("Terminal input closed")

            check_stop()

            return line.rstrip("\r\n")
