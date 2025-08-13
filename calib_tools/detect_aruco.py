#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import cv2
import numpy as np

def load_calibration(path='calib_params.npz'):
    """Загружает camera_matrix и dist_coeffs из .npz"""
    with np.load(path) as X:
        return X['camera_matrix'], X['dist_coeffs']

def setup_aruco(dict_id=cv2.aruco.DICT_4X4_50):
    """Создаёт словарь и параметры детектора ArUco с учётом разных версий OpenCV."""
    aruco_dict = cv2.aruco.getPredefinedDictionary(dict_id)
    try:
        parameters = cv2.aruco.DetectorParameters_create()
    except AttributeError:
        parameters = cv2.aruco.DetectorParameters()
    return aruco_dict, parameters

def detect_and_draw(frame, aruco_dict, parameters, cam_mtx, dist, marker_len):
    """Находит ArUco‑маркеры, оценивает их позу, рисует рамки, оси и выводит координаты."""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    corners, ids, _ = cv2.aruco.detectMarkers(gray, aruco_dict, parameters=parameters)

    if ids is not None:
        cv2.aruco.drawDetectedMarkers(frame, corners, ids)
        rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(corners, marker_len, cam_mtx, dist)

        for corners_i, rvec, tvec, mid in zip(corners, rvecs, tvecs, ids.flatten()):
            # Рисуем оси с fallback для разных версий OpenCV
            try:
                cv2.aruco.drawAxis(frame, cam_mtx, dist, rvec, tvec, marker_len * 0.5)
            except AttributeError:
                try:
                    cv2.drawFrameAxes(frame, cam_mtx, dist, rvec, tvec, marker_len * 0.5)
                except AttributeError:
                    # ручная отрисовка осей
                    axis_pts = np.float32([[marker_len,0,0],[0,marker_len,0],[0,0,marker_len]]).reshape(-1,3)
                    imgpts, _ = cv2.projectPoints(axis_pts, rvec, tvec, cam_mtx, dist)
                    origin = tuple(corners_i[0][0].astype(int))
                    # X — красный, Y — зелёный, Z — синий
                    cv2.line(frame, origin, tuple(imgpts[0].ravel().astype(int)), (0,0,255), 2)
                    cv2.line(frame, origin, tuple(imgpts[1].ravel().astype(int)), (0,255,0), 2)
                    cv2.line(frame, origin, tuple(imgpts[2].ravel().astype(int)), (255,0,0), 2)

            # Вывод координат в консоль
            tx, ty, tz = tvec[0]
            print(f"ID={mid} | t = [{tx:.3f}, {ty:.3f}, {tz:.3f}] m")

            # Подпись координат на изображении
            corner = corners_i[0][0].astype(int)
            label = f"ID:{mid} x={tx:.2f} y={ty:.2f} z={tz:.2f}"
            cv2.putText(frame, label, (corner[0], corner[1]-10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255,0,0), 2)
    return frame

def main():
    # Параметры
    MARKER_LENGTH = 0.05  # длина стороны маркера в метрах

    # Загрузка калибровочных коэффициентов
    cam_mtx, dist = load_calibration('calib_params.npz')

    # Настройка ArUco
    aruco_dict, parameters = setup_aruco(cv2.aruco.DICT_4X4_50)

    # Открываем видеопоток
    cap = cv2.VideoCapture(1)
    if not cap.isOpened():
        print("ERROR: не удалось открыть камеру")
        return

    img_counter = 0

    while True:
        ret, frame = cap.read()
        if not ret:
            print("Ошибка чтения кадра")
            break

        out = detect_and_draw(frame, aruco_dict, parameters, cam_mtx, dist, MARKER_LENGTH)
        cv2.imshow('ArUco Detection', out)

        key = cv2.waitKey(1) & 0xFF
        if key == ord('p'):
            img_name = f"capture_{img_counter:03d}.png"
            cv2.imwrite(img_name, out)
            print(f"[INFO] Сохранено фото: {img_name}")
            img_counter += 1
        elif key == 27:  # ESC
            break

    cap.release()
    cv2.destroyAllWindows()

if __name__ == '__main__':
    main()
