"""Elfin arm: motion API over the CPS SDK, Modbus over the arm's end RS485.

Importing this package puts the vendor Elfin SDK (vendor/elfin-sdk: `from CPS import CPSClient`) on
sys.path -- the one third-party code that is not installed in .venv.
"""
import sys

from rawshan.core.paths import ELFIN_SDK_DIR

if ELFIN_SDK_DIR not in sys.path:
    sys.path.insert(0, ELFIN_SDK_DIR)
