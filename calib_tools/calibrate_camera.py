#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import cv2
import numpy as np
import glob
import os


def collect_calibration_points(images_glob, pattern_size, square_size):
    """
    Ищет на изображениях углы шахматной доски и собирает соответствия
    3D-точек (obj_points) и 2D-точек (img_points).
    """
    # 1) Подготовка эталонных 3D точек (0,0,0), (1,0,0), ... в метрах
    objp = np.zeros((pattern_size[1] * pattern_size[0], 3), np.float32)
    objp[:, :2] = np.indices((pattern_size[0], pattern_size[1])).T.reshape(-1, 2)
    objp *= square_size  # переводим в метры (или в единицы, удобные вам)

    obj_points = []  # 3D точки в мире
    img_points = []  # 2D точки на изображении

    image_files = glob.glob(images_glob)
    if not image_files:
        raise FileNotFoundError(f"Не найдено ни одного файла по шаблону {images_glob}")

    for fname in sorted(image_files):
        img = cv2.imread(fname)
        if img is None:
            print(f"[WARN] Не удалось загрузить {fname}, пропускаем.")
            continue

        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)

        # 2) Находим углы
        ret, corners = cv2.findChessboardCorners(gray, pattern_size, None)
        if not ret:
            print(f"[WARN] Углы не найдены на изображении {fname}")
            continue

        # 3) Подшлифовка координат до субпиксельной точности
        term = (cv2.TermCriteria_EPS + cv2.TermCriteria_MAX_ITER, 30, 0.001)
        corners2 = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), term)

        # Сохраняем
        obj_points.append(objp)
        img_points.append(corners2)

        # (Опционально) рисуем и сохраняем результат для проверки
        vis = cv2.drawChessboardCorners(img.copy(), pattern_size, corners2, ret)
        out_name = os.path.join("output", os.path.basename(fname))
        os.makedirs("output", exist_ok=True)
        cv2.imwrite(out_name, vis)

    print(f"Найдено {len(obj_points)} удачных кадров для калибровки.")
    return obj_points, img_points, gray.shape[::-1]


def calibrate_camera(obj_points, img_points, image_size):
    """
    Калибрует камеру: возвращает матрицу камеры, коэффициенты дисторсии,
    а также векторы поворота/переноса для каждого кадра.
    """
    ret, camera_matrix, dist_coeffs, rvecs, tvecs = cv2.calibrateCamera(
        obj_points, img_points, image_size, None, None)
    print(f"RMS ошибка калибровки: {ret:.4f}")
    return camera_matrix, dist_coeffs, rvecs, tvecs


def save_coeffs(fname, camera_matrix, dist_coeffs, rvecs, tvecs):
    """Сохраняет параметры в файл .npz"""
    np.savez(fname,
             camera_matrix=camera_matrix,
             dist_coeffs=dist_coeffs,
             rvecs=rvecs,
             tvecs=tvecs)
    print(f"Коэффициенты сохранены в {fname}")


def load_coeffs(fname):
    """Загружает параметры из .npz"""
    with np.load(fname) as X:
        return X['camera_matrix'], X['dist_coeffs'], X['rvecs'], X['tvecs']


def undistort_example(camera_matrix, dist_coeffs, image_path):
    """Показывает пример исправления искажений для одного кадра"""
    img = cv2.imread(image_path)
    h, w = img.shape[:2]
    newcameramtx, roi = cv2.getOptimalNewCameraMatrix(
        camera_matrix, dist_coeffs, (w, h), 1, (w, h))
    # исправляем дисторсию
    dst = cv2.undistort(img, camera_matrix, dist_coeffs, None, newcameramtx)
    # обрезаем лишнее
    x, y, w, h = roi
    dst = dst[y:y + h, x:x + w]
    cv2.imshow('Undistorted', dst)
    cv2.waitKey(0)
    cv2.destroyAllWindows()


if __name__ == "__main__":
    # Параметры:
    # - glob для ваших фото: например "calib_images/*.jpg"
    # - размер узора: (columns, rows) — число внутренних углов
    # - размер клетки в метрах (или любых единицах)
    IMAGES_GLOB = "calib_images/*.png"
    PATTERN_SIZE = (9, 6)  # 9 углов по ширине, 6 по высоте
    SQUARE_SIZE = 0.024  # 24 мм = 0.024 м

    # 1) Собирать точки
    obj_pts, img_pts, img_size = collect_calibration_points(
        IMAGES_GLOB, PATTERN_SIZE, SQUARE_SIZE)

    # 2) Калибровка
    cam_mtx, dist, rvecs, tvecs = calibrate_camera(obj_pts, img_pts, img_size)

    # 3) Сохранить результаты
    save_coeffs("calib_params.npz", cam_mtx, dist, rvecs, tvecs)

    # 4) (Опционально) посмотреть пример
    # undistort_example(cam_mtx, dist, "calib_images/example.jpg")
