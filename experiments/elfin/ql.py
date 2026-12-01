r"""Ручная проверка QuickLink на железе: lock, затем unlock, с замером времени.
ВНИМАНИЕ: переключает замок -- держать ответную деталь у замка.
Запуск из корня репо:
    .\.venv\Scripts\python.exe experiments\elfin\ql.py
Подробности -- docs/quicklink.md."""
import os, sys, time
from types import SimpleNamespace
import rawshan.hw.arm  # noqa: F401,E402  (puts vendor/elfin-sdk on sys.path for CPS)
from CPS import CPSClient
from rawshan.hw.arm.modbus_bridge import ModbusBridge
from rawshan.hw.tool.quicklink import QuickLink

cps = CPSClient()
print("connect:", cps.HRIF_Connect(0, "192.168.157.2", 10003))
try:
    ql = QuickLink(ModbusBridge(SimpleNamespace(cps=cps, box_id=0, rbt_id=0)))
    print("до:", ql.read_status())
    input("Держи деталь у замка и нажми Enter -> lock")
    t = time.monotonic(); ql.lock()
    print(f"lock OK за {time.monotonic()-t:.2f} c:", ql.read_status())
    input("Придерживай деталь и нажми Enter -> unlock")
    t = time.monotonic(); ql.unlock()
    print(f"unlock OK за {time.monotonic()-t:.2f} c:", ql.read_status())
finally:
    cps.HRIF_DisConnect(0)