"""Loopback-only desktop entry points. Set simulation paths before importing Rawshan."""
import argparse
import os
import socket
import threading
import time
import webbrowser
from urllib.request import urlopen

PROFILES = {
    "mill": (8100, "/mill/", ""),
    "plaster": (8110, "/ui/", ""),
    "paint": (8120, "/ui/", ""),
    "paint-sim": (8130, "/rawshan/paint/", "hood"),
    "plaster-sim": (8140, "/rawshan/plaster/", "wall"),
}
HOST = "127.0.0.1"


def busy(port):
    with socket.socket() as sock:
        sock.settimeout(.3)
        return sock.connect_ex((HOST, port)) == 0


def build(name):
    _, _, scene = PROFILES[name]
    if scene:
        os.environ["RAWSHAN_SIM"] = scene
    elif os.environ.get("RAWSHAN_SIM"):
        raise SystemExit("Для оборудования откройте новое окно без RAWSHAN_SIM.")
    if name == "mill":
        from apps.mill.server import create_app
        return create_app()
    from apps.web.server import create_app, CONTROLLER_HOST
    if scene:
        return create_app("localhost", sim=scene, with_robot=False)
    return create_app(CONTROLLER_HOST, only_process=name)


def open_ready(url):
    for _ in range(120):
        try:
            with urlopen(url, timeout=1):
                webbrowser.open(url)
                return
        except OSError:
            time.sleep(.5)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("profile", choices=PROFILES)
    parser.add_argument("--no-browser", action="store_true")
    args = parser.parse_args()
    port, page, scene = PROFILES[args.profile]
    url = f"http://{HOST}:{port}{page}"
    print("СИМУЛЯТОР" if scene else "ОБОРУДОВАНИЕ", args.profile, url, flush=True)
    if busy(port):
        print("Порт уже занят. Проверьте открытый экземпляр программы.")
        if args.profile == "mill":
            print("Новый сервер фрезеровщика не запущен. git pull не обновляет работающий процесс. "
                  "После полной остановки оборудования закройте прежний сервер и запустите Mill.cmd заново.")
        if not args.no_browser:
            webbrowser.open(url)
        return
    if not scene:
        for other in (8000, 8100, 8110, 8120):
            if other != port and busy(other):
                raise SystemExit(f"Остановите сервер на порту {other} перед запуском другой панели.")
    import uvicorn
    app = build(args.profile)
    if not args.no_browser:
        threading.Thread(target=open_ready, args=(url,), daemon=True).start()
    uvicorn.run(app, host=HOST, port=port, log_level="warning")


if __name__ == "__main__":
    main()
