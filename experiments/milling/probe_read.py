"""One standalone, read-only F/T sample series. No drive control or calibration."""
import argparse
import ipaddress
import math
import statistics
import time


def measure(client, host, count):
    """Call once per process. CPSClient caches its connections at class level."""
    address = str(ipaddress.IPv4Address(host))
    if not 2 <= count <= 5000:
        raise ValueError("Нужно от 2 до 5000 отсчётов")
    samples, delays = [], []
    try:
        code = client.HRIF_Connect(0, address, 10003)
        if code != 0:
            raise RuntimeError(f"HRIF_Connect, код {code}")
        start = time.perf_counter()
        for i in range(count):
            result = []
            before = time.perf_counter()
            code = client.HRIF_ReadForceData(0, 0, result)
            after = time.perf_counter()
            if code != 0:
                raise RuntimeError(f"HRIF_ReadForceData, отсчёт {i+1}, код {code}")
            row = tuple(map(float, result))
            if len(row) != 6 or not all(map(math.isfinite, row)):
                raise ValueError(f"Некорректный ответ F/T на отсчёте {i+1}")
            samples.append(row)
            delays.append((after - before)*1000)
    finally:
        closed = client.HRIF_DisConnect(0)
    if closed != 0:
        raise RuntimeError(f"HRIF_DisConnect, код {closed}")

    p95 = sorted(delays)[math.ceil(.95*count)-1]
    print(f"{count} ответов, {count/(after-start):.1f} запросов/с")
    print(f"Время вызова, мс   медиана {statistics.median(delays):.3f}   "
          f"P95 {p95:.3f}   максимум {max(delays):.3f}")
    print("Ось     Среднее         СКО      Размах    Единицы")
    for axis, values in zip(("Fx", "Fy", "Fz", "Mx", "My", "Mz"), zip(*samples)):
        unit = "Н" if axis.startswith("F") else "Н·м"
        print(f"{axis}  {statistics.fmean(values):11.5f} {statistics.pstdev(values):11.5f} "
              f"{max(values)-min(values):11.5f}    {unit}")
    print("Это статистика запросов и сырых показаний. Допуск касания не определяется.")


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Чтение F/T на неподвижной руке. Остановите Mill и другие клиенты.",
        allow_abbrev=False)
    parser.add_argument("--host", required=True, help="IPv4 контроллера, порт 10003")
    parser.add_argument("--count", type=int, default=200, help="2–5000 отсчётов, обычно 200")
    args = parser.parse_args(argv)
    import rawshan.hw.arm  # noqa: F401  Adds the packaged CPS SDK to sys.path.
    from CPS import CPSClient
    try:
        measure(CPSClient(), args.host, args.count)
    except (ValueError, RuntimeError, OSError) as exc:
        parser.exit(1, f"Замер прерван. {exc}\n")


if __name__ == "__main__":
    main()
