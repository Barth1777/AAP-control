"""
-- AAP by Barth with SO-100 arm by LEROBOT --

GitHub repestory : https://github.com/Barth1777/AAP-control

update : 09/05/2025, 07/12/2026

Small terminal entry point for tests. Currently sends the emergency torque-off command.

"""
from feurt_driver import FEURTDriver

FEURTDriver.emergency_relax()
