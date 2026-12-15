"""Single-user Unix socket. Relay fixed-size captures, never accept paths or SDK settings."""
import os
from pathlib import Path
import socket
import struct
import subprocess
import sys

path = Path(f"/private/tmp/rawshan-ferret-{os.getuid()}.sock")
if os.getuid() == 0:
    sys.exit("Запускайте сервис обычным пользователем")
if path.exists():
    with socket.socket(socket.AF_UNIX) as probe:
        try:
            probe.connect(str(path))
        except ConnectionRefusedError:
            path.unlink()
        else:
            sys.exit("Сервис Ferret уже запущен")
os.umask(0o077)
source = Path(__file__).with_name("ferret_usb.py").read_text()
with socket.socket(socket.AF_UNIX) as server:
    server.bind(str(path))
    try:
        server.listen(1)
        server.settimeout(1800)
        with subprocess.Popen(["/usr/bin/sudo","-k","-H","--",sys.executable,"-I","-B","-u","-c",source],
                              cwd="/", stdin=subprocess.PIPE, stdout=subprocess.PIPE) as worker:
            try:
                if worker.stdout.read(9) != struct.pack("<cIf", b"R", 0, 1.):
                    sys.exit("Не удалось запустить процесс USB")
                print("Ferret · ожидаю запросы фрезеровщика. Для выхода Ctrl+C.")
                while worker.poll() is None:
                    conn, _ = server.accept()
                    with conn:
                        conn.settimeout(2)
                        try:
                            mode = conn.recv(1)
                            if mode not in (b"C", b"D", b"P"):
                                continue
                        except OSError:
                            continue
                        worker.stdin.write(mode)
                        worker.stdin.flush()
                        while True:
                            head = worker.stdout.read(9)
                            if len(head) != 9:
                                raise RuntimeError("Процесс Ferret завершился")
                            tag, size, _ = struct.unpack("<cIf", head)
                            if size > 2048000:
                                raise RuntimeError("Ошибка протокола Ferret")
                            body = worker.stdout.read(size)
                            try:
                                conn.sendall(head + body)
                            except OSError:
                                pass  # Drain the entire cancelled shot before a new request.
                            if tag in (b"E",b"F"):
                                if tag == b"E":
                                    print(body.decode(errors="replace"))
                                break
            finally:
                worker.stdin.close()
    except (TimeoutError, KeyboardInterrupt):
        print("Сервис Ferret остановлен")
    finally:
        path.unlink(missing_ok=True)
