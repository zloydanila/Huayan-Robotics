r"""Скорость запросов к контроллеру: IK, поза, суставы. РУКА НЕ ДВИГАЕТСЯ (только расчёт и чтение).

Зачем (2026-12-18): на Windows проверка G-code шла в ~10 раз дольше, чем на Mac (13-15 мс на вызов IK
против ~1,4 мс), и поток ServoEsJ не успевал 100 точек/с. ElfinArm теперь включает TCP_NODELAY и
таймер Windows 1 мс (tune_link). Сравните два запуска:

    сервер фрезеровки ЗАКРЫТЬ (два клиента на один контроллер нельзя), из корня репо:
    Windows:  .\.venv\Scripts\python.exe -m experiments.milling.ik_rate
              set RAWSHAN_NO_NET_TUNE=1 && .\.venv\Scripts\python.exe -m experiments.milling.ik_rate
    Mac:      .venv-mac/bin/python -m experiments.milling.ik_rate
              RAWSHAN_NO_NET_TUNE=1 .venv-mac/bin/python -m experiments.milling.ik_rate

Для потока 10 мс нужно больше 100 IK/с с запасом (лучше 150+).
"""
import argparse
import statistics
import time

from rawshan.hw.arm.elfin_arm import ElfinArm


def bench(name, fn, n):
    t = []
    for _ in range(n):
        a = time.perf_counter()
        fn()
        t.append((time.perf_counter() - a) * 1000)
    t.sort()
    print(f"{name:22s} {n / (sum(t) / 1000):7.1f} в с   медиана {statistics.median(t):6.2f} мс   "
          f"p95 {t[int(.95 * (n - 1))]:6.2f} мс   max {t[-1]:6.2f} мс")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="192.168.157.2")
    ap.add_argument("-n", type=int, default=300)
    a = ap.parse_args()
    arm = ElfinArm(a.host)
    try:
        print(f"связь: {getattr(arm, 'net_tuning', '?')}")
        pose = list(arm.read_tcp_pose().as_tuple())
        seed = list(arm.read_joint_pose())
        k = [0]

        def ik():
            k[0] += 1
            p = list(pose)
            p[2] += 0.01 * (k[0] % 50)            # чуть разные точки, как в потоке
            if arm.inverse_kin(p, seed) is None:
                raise SystemExit("IK вне досягаемости -- поставьте руку в обычную рабочую позу")
        bench("IK (GetInverseKin)", ik, a.n)
        bench("поза (ReadActPos)", arm.read_tcp_pose, a.n)
        bench("суставы", arm.read_joint_pose, a.n)
    finally:
        arm.close()


if __name__ == "__main__":
    main()
