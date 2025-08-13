import cv2
import os
import glob
import re
import platform
from datetime import datetime
import sys

# приглушаем логи
try:
    cv2.utils.logging.setLogLevel(cv2.utils.logging.LOG_LEVEL_ERROR)
except:
    cv2.setLogLevel(0)

def list_cameras():
    system = platform.system()
    cams = []
    if system == 'Linux':
        # сразу берём все /dev/videoN
        devices = glob.glob('/dev/video*')
        for d in devices:
            m = re.search(r'(\d+)$', d)
            if m:
                cams.append(int(m.group(1)))
        cams = sorted(set(cams))
    elif system == 'Windows':
        # обходим только 0–4 и используем DirectShow
        for i in range(5):
            cap = cv2.VideoCapture(i, cv2.CAP_DSHOW)
            if cap.isOpened():
                cams.append(i)
                cap.release()
    elif system == 'Darwin':  # macOS
        # AVFoundation быстрее, но обычно 0–2 камеры
        for i in range(3):
            cap = cv2.VideoCapture(i, cv2.CAP_AVFOUNDATION)
            if cap.isOpened():
                cams.append(i)
                cap.release()
    else:
        # неизвестная ОС — минимальный fallback
        for i in range(3):
            cap = cv2.VideoCapture(i)
            if cap.isOpened():
                cams.append(i)
                cap.release()
    return cams

def choose_camera(cams):
    print("Найдены камеры:")
    for idx, cam in enumerate(cams):
        print(f"  [{idx}] — устройство /dev/video{cam}" if platform.system()=='Linux'
              else f"  [{idx}] — camera index {cam}")
    while True:
        s = input(f"Выберите номер (0–{len(cams)-1}): ").strip()
        if s.isdigit():
            sel = int(s)
            if 0 <= sel < len(cams):
                return cams[sel]
        print("Неправильно, введите цифру из списка.")

def main():
    cams = list_cameras()
    if not cams:
        print("Камеры не найдены.", file=sys.stderr)
        return

    cam_idx = choose_camera(cams)
    print(f"Используем устройство {cam_idx}")

    out_dir = 'calib_images'
    os.makedirs(out_dir, exist_ok=True)

    cap = cv2.VideoCapture(cam_idx)
    if not cap.isOpened():
        print("Не открывается камера.", file=sys.stderr)
        return

    print("Нажмите 'c' — сохранить, 'q' — выйти.")
    while True:
        ret, frame = cap.read()
        if not ret:
            print("Потеря кадра.", file=sys.stderr)
            break
        cv2.imshow('Webcam', frame)
        k = cv2.waitKey(1) & 0xFF
        if k == ord('c'):
            ts = datetime.now().strftime('%Y%m%d_%H%M%S')
            fn = os.path.join(out_dir, f'img_{ts}.png')
            cv2.imwrite(fn, frame)
            print("Saved:", fn)
        elif k == ord('q'):
            break

    cap.release()
    cv2.destroyAllWindows()

if __name__=='__main__':
    main()
