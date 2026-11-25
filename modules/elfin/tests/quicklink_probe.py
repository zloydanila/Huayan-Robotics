"""QuickLink probe: does the real tool changer answer through the controller's
RS485 Modbus bridge? READ-ONLY: firmware, temperature, lock and power state.

Safe: connects to the controller WITHOUT powering or enabling the arm, never moves
it, and never writes to QuickLink (no lock/unlock/power) -- the tool stays as it is.

Run from the repo root (press "Отключить" on the Rawshan page first, or stop the
server, so only one program talks to the controller):
    .\\.venv\\Scripts\\python.exe modules\\elfin\\tests\\quicklink_probe.py
    .\\.venv\\Scripts\\python.exe modules\\elfin\\tests\\quicklink_probe.py 2   # other slave id
"""
import os
import sys
from types import SimpleNamespace

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
sys.path.insert(0, os.path.join(REPO, "vendor", "elfin-sdk"))
sys.path.insert(0, os.path.join(REPO, "modules", "elfin"))
from CPS import CPSClient  # noqa: E402
from elfin_arm import ElfinError  # noqa: E402
from modbus_bridge import ModbusBridge  # noqa: E402
from quicklink import QuickLink  # noqa: E402

HOST, PORT, BOX, RBT = "192.168.157.2", 10003, 0, 0

cps = CPSClient()


def err_text(code):
    res = []
    cps.HRIF_GetErrorCodeStr(BOX, code, res)
    return res[0] if res else "?"


def check(title, fn):
    """Runs one read; prints the value or the error. Returns True if it worked."""
    try:
        value = fn()
    except ElfinError as e:
        print(f"  {title:<28} ОШИБКА: {e}")
        return False
    print(f"  {title:<28} {value}")
    return True


def main():
    slave_id = int(sys.argv[1]) if len(sys.argv) > 1 else 1
    print(f"Подключение к {HOST}:{PORT} (без включения питания руки)...")
    ret = cps.HRIF_Connect(BOX, HOST, PORT)
    if ret != 0:
        sys.exit(f"Не удалось подключиться: код {ret} ({err_text(ret)})")
    try:
        # ModbusBridge needs only these three fields of an ElfinArm -- no full ElfinArm,
        # so nothing here can power or enable the arm.
        arm = SimpleNamespace(cps=cps, box_id=BOX, rbt_id=RBT)
        ql = QuickLink(ModbusBridge(arm), slave_id=slave_id)

        print(f"\nQuickLink, Modbus slave {slave_id}, только чтение:")
        regs_ok = check("Прошивка (регистр 0x0001)", ql.get_firmware_version)
        regs_ok &= check("Температура, °C (0x0000)", ql.get_temperature_c)
        coils_ok = check("Замок закрыт (coil 0x0000)", ql.is_locked)
        coils_ok &= check("Питание есть (coil 0x0001)", ql.is_powered)

        print("\nИтог:")
        if regs_ok and coils_ok:
            print("  Связь есть: регистры и coil читаются. Можно переходить к lock/unlock (осторожно).")
        elif regs_ok:
            print("  Регистры читаются, coil -- нет: контроллер, похоже, не пересылает функцию 0x01.")
        elif coils_ok:
            print("  Coil читаются, регистры -- нет: странно, проверьте карту регистров в README QuickLink.")
        else:
            print("  Ничего не читается. Проверьте: QuickLink подключён и запитан, верный slave id")
            print("  (по умолчанию 1), Modbus на конце руки включён в настройках пульта.")
    finally:
        cps.HRIF_DisConnect(BOX)
        print("\nОтключено. Рука не двигалась, замок не переключался.")


if __name__ == "__main__":
    main()
