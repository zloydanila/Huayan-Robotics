"""One local IR/depth preview using the milling capture path. No robot or image files."""
import threading

import numpy as np

from rawshan.processes.milling.surface_camera import capture


def main():
    print("Тест Ferret без робота, UCS и записи снимков. Закройте другие программы съёмки.")
    print("Держите камеру неподвижно. Собираю ИК и глубину…", flush=True)
    try:
        import cv2
        shot = capture(None, None, threading.Event(), raw=True)
        print(shot.info)
        if shot.blocked:
            print("Только предпросмотр.", shot.blocked)
        else:
            print("ИК и глубина получены. Точность и привязка UCS ещё не проверены.")
        preview = cv2.imdecode(np.frombuffer(shot.jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
        title = "Ferret | IR + depth | Esc"
        cv2.namedWindow(title, cv2.WINDOW_NORMAL)
        cv2.imshow(title, preview)
        cv2.resizeWindow(title, 960, 600)
        print("Для выхода нажмите Esc в окне снимка.")
        while cv2.getWindowProperty(title, cv2.WND_PROP_VISIBLE) >= 1:
            if cv2.waitKey(100) == 27:
                break
        cv2.destroyAllWindows()
        return int(bool(shot.blocked))
    except Exception as exc:
        print(f"Проверка Ferret прервана. {exc}")
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
