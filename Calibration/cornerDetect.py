import cv2
import numpy as np

def detect_corners_sb(img, pattern_size, subpix=True, gray_orig=None):
    if len(img.shape) == 3:
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    else:
        gray = img.copy()
    ret, corners = cv2.findChessboardCornersSB(
        gray, pattern_size,
        cv2.CALIB_CB_EXHAUSTIVE + cv2.CALIB_CB_NORMALIZE_IMAGE)
    if not ret:
        return None
    corners = corners.reshape(-1, 1, 2).astype(np.float32)
    if subpix:
        if gray_orig is None:
            gray_orig = gray
        criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 10, 0.001)
        cv2.cornerSubPix(gray_orig, corners, (5,5), (-1,-1), criteria)
    return corners

def detect_corners_robust(img, pattern_size, subpix=True, gray_orig=None, debug=False):
    """
    鲁棒检测：尝试多种二值化方法 + 开运算 + SB 检测器。
    首先尝试大津法，然后固定阈值128，最后自适应等方法。
    """
    if len(img.shape) == 3:
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    else:
        gray = img.copy()

    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (11, 11))

    # 定义二值化方法列表（按优先级）
    strategies = [
        ("Otsu", lambda g: cv2.threshold(g, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)[1]),
        ("Fixed 128", lambda g: cv2.threshold(g, 128, 255, cv2.THRESH_BINARY)[1]),
        ("Adapt Mean", lambda g: cv2.adaptiveThreshold(g, 255, cv2.ADAPTIVE_THRESH_MEAN_C, cv2.THRESH_BINARY, 71, 5)),
        ("Adapt Gauss", lambda g: cv2.adaptiveThreshold(g, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C, cv2.THRESH_BINARY, 71, 5)),
        ("Fixed 100", lambda g: cv2.threshold(g, 100, 255, cv2.THRESH_BINARY)[1]),
        ("Otsu INV", lambda g: cv2.threshold(g, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)[1]),
    ]

    for name, func in strategies:
        binary = func(gray)
        opened = cv2.morphologyEx(binary, cv2.MORPH_OPEN, kernel)

        if debug:
            cv2.imshow(f"Debug: {name} Binary", binary)
            cv2.moveWindow(f"Debug: {name} Binary", 50, 50)
            cv2.imshow(f"Debug: {name} Opened", opened)
            cv2.moveWindow(f"Debug: {name} Opened", 50, 300)
            cv2.waitKey(300)

        ret, corners = cv2.findChessboardCornersSB(
            opened, pattern_size,
            cv2.CALIB_CB_EXHAUSTIVE + cv2.CALIB_CB_NORMALIZE_IMAGE)
        if ret:
            if debug:
                print(f"✅ Robust method success: {name}")
                cv2.destroyAllWindows()
            corners = corners.reshape(-1, 1, 2).astype(np.float32)
            if subpix:
                if gray_orig is None:
                    gray_orig = gray
                criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 10, 0.001)
                cv2.cornerSubPix(gray_orig, corners, (5,5), (-1,-1), criteria)
            return corners
        else:
            if debug:
                cv2.destroyAllWindows()

    return None

def detect_corners_auto(img, pattern_size, subpix=True):
    corners = detect_corners_sb(img, pattern_size, subpix=False)
    if corners is not None:
        if subpix:
            if len(img.shape) == 3:
                gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
            else:
                gray = img
            criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 10, 0.001)
            cv2.cornerSubPix(gray, corners, (5,5), (-1,-1), criteria)
        return corners
    else:
        return detect_corners_robust(img, pattern_size, subpix)