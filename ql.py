r"""Ручная проверка QuickLink на железе: lock, затем unlock, с замером времени.
ВНИМАНИЕ: переключает замок -- держать ответную деталь у замка.
Запускать из корня репо (пути относительные):
    .\.venv\Scripts\python.exe ql.py
Подробности -- ql.md."""
import os, sys, time
from types import SimpleNamespace
sys.path.insert(0, os.path.join("vendor", "elfin-sdk"))
sys.path.insert(0, os.path.join("modules", "elfin"))
from CPS import CPSClient
from modbus_bridge import ModbusBridge
from quicklink import QuickLink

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