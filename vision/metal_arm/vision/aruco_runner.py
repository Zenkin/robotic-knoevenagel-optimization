
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Tuple
from loguru import logger
import cv2
import numpy as np
import os
import time


# --- Calibration loader -------------------------------------------------------
def _load_opencv_yaml(yaml_path: str) -> Tuple[np.ndarray, np.ndarray]:
    """
    Load camera intrinsics from OpenCV YAML produced by cv::FileStorage.
    Expected keys: K (3x3) and D (1x5 or 1x8).
    """
    fs = cv2.FileStorage(yaml_path, cv2.FILE_STORAGE_READ)
    if not fs.isOpened():
        raise FileNotFoundError(f"Cannot open calibration file: {yaml_path}")
    camera_matrix = fs.getNode("K").mat()
    dist_coeffs = fs.getNode("D").mat()
    fs.release()
    if camera_matrix is None or dist_coeffs is None:
        raise ValueError("Calibration YAML must contain nodes 'K' and 'D'.")
    return camera_matrix, dist_coeffs


# --- ArUco helpers ------------------------------------------------------------
def _get_dictionary(name: str):
    if not hasattr(cv2, "aruco"):
        raise RuntimeError("OpenCV ArUco module not available. Install opencv-contrib-python.")
    dict_id = getattr(cv2.aruco, name, None)
    if dict_id is None:
        raise RuntimeError(f"Unknown ArUco dictionary: {name}")
    if hasattr(cv2.aruco, "getPredefinedDictionary"):
        return cv2.aruco.getPredefinedDictionary(dict_id)
    if hasattr(cv2.aruco, "Dictionary_get"):
        return cv2.aruco.Dictionary_get(dict_id)
    raise RuntimeError("Neither getPredefinedDictionary nor Dictionary_get is available in cv2.aruco.")


def _create_detector_params():
    if hasattr(cv2.aruco, "DetectorParameters"):
        return cv2.aruco.DetectorParameters()
    if hasattr(cv2.aruco, "DetectorParameters_create"):
        return cv2.aruco.DetectorParameters_create()
    raise RuntimeError("Cannot create ArUco DetectorParameters.")


def _detect_markers(gray, dictionary, params):
    if hasattr(cv2.aruco, "ArucoDetector"):
        detector = cv2.aruco.ArucoDetector(dictionary, params)
        return detector.detectMarkers(gray)
    # Legacy path
    return cv2.aruco.detectMarkers(gray, dictionary, parameters=params)


def _estimate_poses(corners, marker_length_m, camera_matrix, dist_coeffs):
    """
    Returns (rvecs, tvecs) for each detected marker.
    Tries cv2.aruco.estimatePoseSingleMarkers if available; otherwise uses cv2.solvePnP.
    """
    if corners is None or len(corners) == 0:
        return None, None

    # New/legacy helper if present
    if hasattr(cv2.aruco, "estimatePoseSingleMarkers"):
        rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(corners, marker_length_m, camera_matrix, dist_coeffs)
        return rvecs, tvecs

    # Fallback: per-marker solvePnP with IPPE_SQUARE if available
    half = marker_length_m / 2.0
    # Object points: square in Z=0, origin at center
    objp = np.array([
        [-half,  half, 0.0],  # TL
        [ half,  half, 0.0],  # TR
        [ half, -half, 0.0],  # BR
        [-half, -half, 0.0],  # BL
    ], dtype=np.float32)

    method = getattr(cv2, "SOLVEPNP_IPPE_SQUARE", None)
    if method is None:
        method = cv2.SOLVEPNP_ITERATIVE

    rvecs_list, tvecs_list = [], []
    for c in corners:
        img_pts = c.reshape(-1, 2).astype(np.float32)
        ok, rvec, tvec = cv2.solvePnP(objp, img_pts, camera_matrix, dist_coeffs, flags=method)
        if not ok and method != cv2.SOLVEPNP_ITERATIVE:
            ok, rvec, tvec = cv2.solvePnP(objp, img_pts, camera_matrix, dist_coeffs, flags=cv2.SOLVEPNP_ITERATIVE)
        if ok:
            rvecs_list.append(rvec.reshape(1, 3))
            tvecs_list.append(tvec.reshape(1, 3))
        else:
            # placeholders keep indexing aligned
            rvecs_list.append(np.zeros((1, 3), dtype=np.float32))
            tvecs_list.append(np.zeros((1, 3), dtype=np.float32))

    return np.vstack(rvecs_list), np.vstack(tvecs_list)


def _rvec_to_euler_xyz(rvec: np.ndarray):
    """Convert Rodrigues rvec (3,) to XYZ Euler angles in degrees."""
    R, _ = cv2.Rodrigues(rvec.reshape(3, 1))
    sy = np.sqrt(R[0, 0] * R[0, 0] + R[1, 0] * R[1, 0])
    singular = sy < 1e-6
    if not singular:
        x = np.arctan2(R[2, 1], R[2, 2])
        y = np.arctan2(-R[2, 0], sy)
        z = np.arctan2(R[1, 0], R[0, 0])
    else:
        x = np.arctan2(-R[1, 2], R[1, 1])
        y = np.arctan2(-R[2, 0], sy)
        z = 0.0
    return np.degrees([x, y, z]).tolist()


# --- Config -------------------------------------------------------------------
@dataclass
class ArucoConfig:
    dictionary_name: str = "DICT_4X4_50"
    marker_length_m: float = float(os.getenv("ARUCO_MARKER_M", "0.03"))
    calib_yaml: str = os.getenv("ARUCO_CALIB_YAML", "metal_arm/assets/calibration_chessboardDEXP1080.yaml")
    axis_scale: float = float(os.getenv("ARUCO_AXIS_SCALE", "0.5"))  # fraction of marker side for axis length
    hold_sec: float = float(os.getenv("ARUCO_HOLD_SEC", "1.0"))      # keep last pose when lost


# --- Runner -------------------------------------------------------------------
class ArucoRunner:
    """
    Simple camera loop that detects ArUco, draws axes and overlays coordinates.
    Press ESC to exit.
    """
    def __init__(self, camera_index: int = 0, dictionary: str = "DICT_4X4_50", marker_length_m: Optional[float] = None):
        self.camera_index = camera_index
        self.cfg = ArucoConfig(dictionary_name=dictionary)
        if marker_length_m is not None:
            self.cfg.marker_length_m = marker_length_m

        self._dict = _get_dictionary(self.cfg.dictionary_name)
        self._params = _create_detector_params()
        # pose cache: id -> (rvec(3,), tvec(3,), timestamp)
        self._pose_cache: dict[int, tuple[np.ndarray, np.ndarray, float]] = {}

        # Load intrinsics
        try:
            self._K, self._D = _load_opencv_yaml(self.cfg.calib_yaml)
            logger.info("Calibration loaded: {} | K shape {}, D shape {}", self.cfg.calib_yaml, self._K.shape, self._D.shape)
        except Exception as e:
            logger.warning("Calibration not loaded ({}). Will run without pose/axes.", e)
            self._K, self._D = None, None

    def start(self):
        cap = cv2.VideoCapture(self.camera_index)
        if not cap.isOpened():
            raise RuntimeError("cv2.VideoCapture not opened")

        logger.info("Camera: started (index {})", self.camera_index)
        try:
            while True:
                ok, frame = cap.read()
                if not ok or frame is None:
                    continue

                vis = frame.copy()
                gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

                corners, ids, _ = _detect_markers(gray, self._dict, self._params)
                if ids is not None and len(ids) > 0:
                    cv2.aruco.drawDetectedMarkers(vis, corners, ids)

                    # If calibration is available, estimate pose and draw axes + overlay text
                    if self._K is not None and self._D is not None:
                        rvecs, tvecs = _estimate_poses(corners, self.cfg.marker_length_m, self._K, self._D)
                        if rvecs is not None and tvecs is not None:
                            # cache latest poses
                            for i, mid in enumerate(ids.flatten().tolist()):
                                rvec_i = rvecs[i].reshape(3)
                                tvec_i = tvecs[i].reshape(3)
                                self._pose_cache[mid] = (rvec_i.copy(), tvec_i.copy(), time.time())

                            # draw per marker
                            for i, mid in enumerate(ids.flatten().tolist()):
                                rvec = rvecs[i].reshape(3)
                                tvec = tvecs[i].reshape(3)

                                # axis length decoupled from real marker size
                                axis_len = max(1e-3, self.cfg.marker_length_m * self.cfg.axis_scale)
                                # project axis endpoints to check if inside frame
                                axis_obj = np.float32([[0, 0, 0], [axis_len, 0, 0], [0, axis_len, 0], [0, 0, axis_len]])
                                imgpts, _ = cv2.projectPoints(axis_obj, rvec.reshape(3, 1), tvec.reshape(3, 1), self._K, self._D)
                                imgpts = imgpts.reshape(-1, 2)
                                H, W = vis.shape[:2]
                                inside = np.all(
                                    (imgpts[:, 0] >= 0) & (imgpts[:, 0] < W) &
                                    (imgpts[:, 1] >= 0) & (imgpts[:, 1] < H)
                                )
                                if inside:
                                    try:
                                        cv2.drawFrameAxes(vis, self._K, self._D, rvec, tvec, axis_len)
                                    except Exception:
                                        cv2.drawFrameAxes(vis, self._K, self._D, rvec.reshape(3, 1), tvec.reshape(3, 1), axis_len)

                                # text overlays
                                ex, ey, ez = _rvec_to_euler_xyz(rvec)
                                c = corners[i].reshape(-1, 2).mean(axis=0).astype(int)
                                x, y = int(c[0]), int(c[1])
                                txt1 = f"id {mid} | x:{tvec[0]:.3f} y:{tvec[1]:.3f} z:{tvec[2]:.3f} m"
                                txt2 = f"roll:{ex:.1f} pitch:{ey:.1f} yaw:{ez:.1f} deg"
                                cv2.putText(vis, txt1, (x - 100, y - 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3, cv2.LINE_AA)
                                cv2.putText(vis, txt1, (x - 100, y - 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
                                cv2.putText(vis, txt2, (x - 100, y + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3, cv2.LINE_AA)
                                cv2.putText(vis, txt2, (x - 100, y + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
                else:
                    # No detections this frame: draw the most recent cached pose if still fresh
                    hold = float(getattr(self.cfg, "hold_sec", 1.0))
                    if self._pose_cache and self._K is not None and self._D is not None:
                        # pick the most recent by timestamp
                        mid_last, (rvec_last, tvec_last, ts) = max(self._pose_cache.items(), key=lambda kv: kv[1][2])
                        if time.time() - ts <= hold:
                            axis_len = max(1e-3, self.cfg.marker_length_m * self.cfg.axis_scale)
                            axis_obj = np.float32([[0, 0, 0], [axis_len, 0, 0], [0, axis_len, 0], [0, 0, axis_len]])
                            imgpts, _ = cv2.projectPoints(axis_obj, rvec_last.reshape(3, 1), tvec_last.reshape(3, 1), self._K, self._D)
                            imgpts = imgpts.reshape(-1, 2)
                            H, W = vis.shape[:2]
                            inside = np.all(
                                (imgpts[:, 0] >= 0) & (imgpts[:, 0] < W) &
                                (imgpts[:, 1] >= 0) & (imgpts[:, 1] < H)
                            )
                            if inside:
                                try:
                                    cv2.drawFrameAxes(vis, self._K, self._D, rvec_last, tvec_last, axis_len)
                                except Exception:
                                    cv2.drawFrameAxes(vis, self._K, self._D, rvec_last.reshape(3, 1), tvec_last.reshape(3, 1), axis_len)
                            # text near projected origin
                            origin_img, _ = cv2.projectPoints(np.float32([[0, 0, 0]]), rvec_last.reshape(3, 1), tvec_last.reshape(3, 1), self._K, self._D)
                            ox, oy = origin_img.reshape(2).astype(int)
                            ex, ey, ez = _rvec_to_euler_xyz(rvec_last)
                            txt1 = f"id {mid_last} | x:{tvec_last[0]:.3f} y:{tvec_last[1]:.3f} z:{tvec_last[2]:.3f} m"
                            txt2 = f"roll:{ex:.1f} pitch:{ey:.1f} yaw:{ez:.1f} deg (hold)"
                            ox = int(np.clip(ox - 100, 0, W - 1)); oy = int(np.clip(oy - 20, 0, H - 1))
                            cv2.putText(vis, txt1, (ox, oy), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3, cv2.LINE_AA)
                            cv2.putText(vis, txt1, (ox, oy), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1, cv2.LINE_AA)
                            cv2.putText(vis, txt2, (ox, oy + 25), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3, cv2.LINE_AA)
                            cv2.putText(vis, txt2, (ox, oy + 25), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1, cv2.LINE_AA)

                cv2.imshow("Aruco", vis)
                if cv2.waitKey(1) & 0xFF == 27:  # ESC
                    break
        finally:
            cap.release()
            try:
                cv2.destroyAllWindows()
            except Exception:
                pass
            logger.info("Camera: stopped")
