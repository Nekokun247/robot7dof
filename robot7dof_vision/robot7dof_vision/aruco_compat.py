"""ArUco dùng được với cả OpenCV 4.6 (python3-opencv của Ubuntu 24.04) và OpenCV >= 4.7.

OpenCV 4.7 đổi API của aruco (ArucoDetector, generateImageMarker). Gói này chỉ dùng
phần chung: phát hiện marker + tự tính tọa độ góc, nên không phụ thuộc API Board/ChArUco.
"""
import cv2
import numpy as np


def get_dictionary(name: str = "DICT_4X4_50"):
    did = getattr(cv2.aruco, name)
    if hasattr(cv2.aruco, "getPredefinedDictionary"):
        return cv2.aruco.getPredefinedDictionary(did)
    return cv2.aruco.Dictionary_get(did)  # OpenCV cũ


def marker_image(dictionary, marker_id: int, side_px: int) -> np.ndarray:
    if hasattr(cv2.aruco, "generateImageMarker"):
        return cv2.aruco.generateImageMarker(dictionary, marker_id, side_px)
    return cv2.aruco.drawMarker(dictionary, marker_id, side_px)


class MarkerDetector:
    """detect(gray) -> {id: (4, 2) float64 góc TL, TR, BR, BL theo pixel}."""

    def __init__(self, dict_name: str = "DICT_4X4_50"):
        self.dictionary = get_dictionary(dict_name)
        if hasattr(cv2.aruco, "ArucoDetector"):
            params = cv2.aruco.DetectorParameters()
        else:
            params = cv2.aruco.DetectorParameters_create()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        params.cornerRefinementWinSize = 5
        params.cornerRefinementMaxIterations = 50
        params.cornerRefinementMinAccuracy = 0.01
        self.params = params
        if hasattr(cv2.aruco, "ArucoDetector"):
            self._det = cv2.aruco.ArucoDetector(self.dictionary, params)
        else:
            self._det = None

    def detect(self, gray: np.ndarray) -> dict:
        if gray.ndim == 3:
            gray = cv2.cvtColor(gray, cv2.COLOR_BGR2GRAY)
        if self._det is not None:
            corners, ids, _ = self._det.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(gray, self.dictionary, parameters=self.params)
        out = {}
        if ids is None:
            return out
        for c, i in zip(corners, ids.flatten()):
            out[int(i)] = np.asarray(c, dtype=np.float64).reshape(4, 2)
        return out
