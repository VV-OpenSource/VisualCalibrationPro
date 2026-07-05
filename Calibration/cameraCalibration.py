import cv2
import numpy as np
import glob
import os
import re
from cornerDetect import detect_corners_sb, detect_corners_robust, detect_corners_auto
import tkinter as tk


class CameraCalibrator:
    def __init__(self, pattern_size=(8,5), square_size=5.0, detection_method='auto'):
        self.pattern_size = pattern_size
        self.square_size = square_size
        self.detection_method = detection_method

        self.objp = np.zeros((pattern_size[0]*pattern_size[1], 3), np.float32)
        self.objp[:,:2] = -np.mgrid[0:pattern_size[0], 0:pattern_size[1]].T.reshape(-1,2)
        self.objp *= square_size

        self.objpoints = []
        self.imgpoints = []
        self.image_size = None
        self.used_images = []

        self.camera_matrix = None
        self.dist_coeffs = None
        self.rvecs = None
        self.tvecs = None
        self.reproj_errors = None
        self.mean_error = None

        self.root = tk.Tk()
        self.screen_width = self.root.winfo_screenwidth()
        self.screen_height = self.root.winfo_screenheight()
        self.root.withdraw()

        self.win_pos = None

    def detect_corners(self, image_paths, subpix=True, show=True):
        failed_images = []
        for fname in image_paths:
            img = cv2.imread(fname)
            if img is None:
                print(f"[SKIP] Cannot read: {fname}")
                failed_images.append(fname)
                continue

            gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
            if self.image_size is None:
                self.image_size = (gray.shape[1], gray.shape[0])
                print(f"Image size: {self.image_size[0]} x {self.image_size[1]}")

            if self.detection_method == 'sb':
                corners = detect_corners_sb(img, self.pattern_size, subpix=subpix)
            elif self.detection_method == 'robust':
                corners = detect_corners_robust(img, self.pattern_size, subpix=subpix)
            else:
                corners = detect_corners_auto(img, self.pattern_size, subpix=subpix)

            if corners is not None:
                self.objpoints.append(self.objp)
                self.imgpoints.append(corners)
                self.used_images.append(fname)
                status = "OK"
            else:
                failed_images.append(fname)
                status = "FAIL"

            print(f"[{status}] {os.path.basename(fname)}")

            if show:
                disp = img.copy()
                if corners is not None:
                    cv2.drawChessboardCorners(disp, self.pattern_size, corners, True)
                    cv2.putText(disp, f"{status} - any key", (10,30),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0,255,0), 2)
                else:
                    cv2.putText(disp, f"{status} - any key", (10,30),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0,0,255), 2)

                win_name = os.path.basename(fname)
                h_img, w_img = disp.shape[:2]

                if self.win_pos is None:
                    pos_x = max(0, (self.screen_width - w_img) // 2)
                    pos_y = max(0, (self.screen_height - h_img) // 2)
                else:
                    pos_x, pos_y = self.win_pos

                cv2.namedWindow(win_name, cv2.WINDOW_NORMAL)
                cv2.resizeWindow(win_name, w_img, h_img)
                cv2.moveWindow(win_name, pos_x, pos_y)
                cv2.imshow(win_name, disp)

                key = cv2.waitKey(0) & 0xFF

                ptr_x = self.root.winfo_pointerx()
                ptr_y = self.root.winfo_pointery()
                self.win_pos = (max(0, ptr_x - w_img // 2), max(0, ptr_y - h_img // 2))

                cv2.destroyWindow(win_name)
                if key == 27:
                    show = False
                    print("Visualization aborted.")

        cv2.destroyAllWindows()
        print(f"[Success] : {len(self.objpoints)}, Failed: {len(failed_images)}")
        return failed_images

    def calibrate(self):
        if len(self.objpoints) < 5:
            raise RuntimeError("Need at least 5 images.")
        flags = cv2.CALIB_FIX_K4 | cv2.CALIB_FIX_K5
        ret, mtx, dist, rvecs, tvecs = cv2.calibrateCamera(
            self.objpoints, self.imgpoints, self.image_size, None, None, flags=flags)
        self.camera_matrix = mtx
        self.dist_coeffs = dist
        self.rvecs = rvecs
        self.tvecs = tvecs

        self.reproj_errors = []
        for i in range(len(self.objpoints)):
            proj, _ = cv2.projectPoints(self.objpoints[i], rvecs[i], tvecs[i], mtx, dist)
            err = cv2.norm(self.imgpoints[i], proj, cv2.NORM_L2) / len(proj)
            self.reproj_errors.append(err)
        self.mean_error = np.mean(self.reproj_errors)

        print("\n========== Calibration Results ==========")
        print(f"Intrinsic Matrix:\n{mtx}")
        print(f"Distortion Coeffs:\n{dist.ravel()}")
        print(f"Mean Reprojection Error: {self.mean_error:.4f} pixels")
        return mtx, dist

    def calibrate_two_steps(self):
        """两步标定：先自由标定，再固定内参仅优化外参与畸变"""
        if len(self.objpoints) < 5:
            raise RuntimeError("Need at least 5 images.")

        # 第一步：完全自由标定（同原来 calibrate）
        flags1 = cv2.CALIB_FIX_K4 | cv2.CALIB_FIX_K5
        ret1, mtx1, dist1, rvecs1, tvecs1 = cv2.calibrateCamera(
            self.objpoints, self.imgpoints, self.image_size, None, None, flags=flags1)

        # 第二步：固定内参，仅优化外参和畸变
        flags2 = cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_INTRINSIC | cv2.CALIB_FIX_K4 | cv2.CALIB_FIX_K5
        # 使用上一步的内参作为初始值，并固定
        ret2, mtx2, dist2, rvecs2, tvecs2 = cv2.calibrateCamera(
            self.objpoints, self.imgpoints, self.image_size, mtx1, dist1, flags=flags2)

        self.camera_matrix = mtx2
        self.dist_coeffs = dist2
        self.rvecs = rvecs2
        self.tvecs = tvecs2

        # 计算重投影误差
        self.reproj_errors = []
        for i in range(len(self.objpoints)):
            proj, _ = cv2.projectPoints(self.objpoints[i], rvecs2[i], tvecs2[i], mtx2, dist2)
            err = cv2.norm(self.imgpoints[i], proj, cv2.NORM_L2) / len(proj)
            self.reproj_errors.append(err)
        self.mean_error = np.mean(self.reproj_errors)

        print("\n========== Calibration Results (Two-step) ==========")
        print(f"Intrinsic Matrix:\n{mtx2}")
        print(f"Distortion Coeffs:\n{dist2.ravel()}")
        print(f"Mean Reprojection Error: {self.mean_error:.4f} pixels")
        return mtx2, dist2

    def get_camera_params(self):
        """
        返回手眼标定与激光平面标定所需的全部相机参数。
        包含：
            - 'R': (3,3,N) 相机->世界的旋转矩阵
            - 'T': (N,3) 平移向量 (单位：毫米)
            - 'K': (3,3) 内参矩阵
            - 'dist': (5,) 畸变系数
            - 'reproj_points': (N, 40, 2) 重投影角点图像坐标
            - 'objpoints': 世界点列表 (每个 (40,3))
            - 'imgpoints': 图像角点列表 (每个 (40,1,2))
        """
        if self.rvecs is None or self.tvecs is None:
            raise RuntimeError("请先运行 calibrate() 进行标定。")

        # 旋转矩阵：相机->世界
        R_matrices = []
        for rvec in self.rvecs:
            R_w2c, _ = cv2.Rodrigues(rvec)
            R_c2w = R_w2c.T
            R_matrices.append(R_c2w)

        # 平移向量 (世界原点在相机坐标系，mm)
        T_vectors = []
        for tvec in self.tvecs:
            T_vectors.append(tvec.ravel().reshape(1, 3))  # 单位与 square_size 一致，此时为 mm

        # 计算重投影点
        reproj_points = []
        for objp, rvec, tvec in zip(self.objpoints, self.rvecs, self.tvecs):
            pts, _ = cv2.projectPoints(objp, rvec, tvec, self.camera_matrix, self.dist_coeffs)
            reproj_points.append(pts.reshape(-1, 2))
        reproj_points = np.array(reproj_points)  # (N, 40, 2)

        cameraParams = {
            'R': np.stack(R_matrices, axis=2),   # (3,3,N)
            'T': np.vstack(T_vectors),           # (N,3) mm
            'K': self.camera_matrix,
            'dist': self.dist_coeffs.flatten(),
            'reproj_points': reproj_points,
            'objpoints': self.objpoints,
            'imgpoints': self.imgpoints
        }
        return cameraParams

    def plot_reprojection_errors(self):
        import matplotlib.pyplot as plt
        if self.reproj_errors is None: return
        plt.bar(range(1, len(self.reproj_errors)+1), self.reproj_errors, color='b', alpha=0.7)
        plt.axhline(y=self.mean_error, color='r', linestyle='--', label=f'Mean: {self.mean_error:.4f}')
        plt.xlabel('Image Index'); plt.ylabel('Reprojection Error (pixels)')
        plt.title('Reprojection Error per Image'); plt.legend(); plt.grid(axis='y', linestyle=':')
        plt.tight_layout(); plt.show()

    def show_pattern_centric(self):
        """Pattern-centric 3D 可视化 (原点左上角)"""
        import matplotlib.pyplot as plt
        from mpl_toolkits.mplot3d import Axes3D

        if self.rvecs is None or self.tvecs is None:
            print("请先运行 calibrate()。")
            return

        fig = plt.figure(figsize=(10, 8))
        ax = fig.add_subplot(111, projection='3d')

        cols, rows = self.pattern_size
        s = self.square_size

        board_corners = np.array([
            [0, 0, 0],
            [(cols-1)*s, 0, 0],
            [(cols-1)*s, (rows-1)*s, 0],
            [0, (rows-1)*s, 0]
        ])
        for i in range(4):
            j = (i+1) % 4
            ax.plot([board_corners[i,0], board_corners[j,0]],
                    [board_corners[i,1], board_corners[j,1]],
                    [board_corners[i,2], board_corners[j,2]], 'k-', linewidth=1)

        for i, (rvec, tvec) in enumerate(zip(self.rvecs, self.tvecs)):
            R_w2c, _ = cv2.Rodrigues(rvec)
            C = -R_w2c.T @ tvec   # 相机中心在世界坐标系下的位置
            ax.scatter(C[0,0], C[1,0], C[2,0], c='red', marker='^', s=40)
            ax.text(C[0,0], C[1,0], C[2,0], f'{i+1}', color='red', fontsize=9)

        ax.scatter(0, 0, 0, c='blue', marker='o', s=60, label='Origin (top-left)')
        ax.set_xlabel('X (cm)'); ax.set_ylabel('Y (cm)'); ax.set_zlabel('Z (cm)')
        max_range = np.array([ax.get_xlim()[1]-ax.get_xlim()[0],
                              ax.get_ylim()[1]-ax.get_ylim()[0],
                              ax.get_zlim()[1]-ax.get_zlim()[0]]).max() / 2.0
        mid_x = (ax.get_xlim()[0]+ax.get_xlim()[1]) / 2
        mid_y = (ax.get_ylim()[0]+ax.get_ylim()[1]) / 2
        mid_z = (ax.get_zlim()[0]+ax.get_zlim()[1]) / 2
        ax.set_xlim(mid_x - max_range, mid_x + max_range)
        ax.set_ylim(mid_y - max_range, mid_y + max_range)
        ax.set_zlim(mid_z - max_range, mid_z + max_range)
        ax.view_init(elev=20., azim=-35.)
        ax.legend(); ax.set_title('Pattern-Centric View')
        plt.tight_layout(); plt.show()

    def show_undistort_example(self, index=0):
        if self.camera_matrix is None or index >= len(self.used_images): return
        img = cv2.imread(self.used_images[index])
        h, w = img.shape[:2]
        new_mtx, roi = cv2.getOptimalNewCameraMatrix(self.camera_matrix, self.dist_coeffs, (w,h), 1, (w,h))
        dst = cv2.undistort(img, self.camera_matrix, self.dist_coeffs, None, new_mtx)
        x, y, w_r, h_r = roi
        dst_cropped = dst[y:y+h_r, x:x+w_r]
        import matplotlib.pyplot as plt
        plt.figure(figsize=(12,5))
        plt.subplot(1,2,1); plt.imshow(cv2.cvtColor(img, cv2.COLOR_BGR2RGB)); plt.title('Original')
        plt.subplot(1,2,2); plt.imshow(cv2.cvtColor(dst_cropped, cv2.COLOR_BGR2RGB)); plt.title('Undistorted')
        plt.tight_layout(); plt.show()

    def save_results(self, filename='camera_calib.npz'):
        if self.camera_matrix is None: return
        np.savez(filename, camera_matrix=self.camera_matrix, dist_coeffs=self.dist_coeffs,
                 image_size=self.image_size, mean_error=self.mean_error, reproj_errors=self.reproj_errors)
        print(f"Saved to {filename}")


def natural_sort_key(s):
    return [int(c) if c.isdigit() else c.lower() for c in re.split('([0-9]+)', os.path.basename(s))]

def main():
    pattern_size = (8, 5)
    square_size = 5.0   # cm
    image_dir = "/home/vv/workspaces/VisualCalibrationPro/1.IMG/20190505/C"

    calibrator = CameraCalibrator(pattern_size, square_size, detection_method='auto')
    image_paths = sorted(glob.glob(os.path.join(image_dir, "*.jpg")) +
                         glob.glob(os.path.join(image_dir, "*.png")), key=natural_sort_key)
    print(f"Found {len(image_paths)} images.")

    calibrator.detect_corners(image_paths, subpix=True, show=True)

    if len(calibrator.objpoints) < 5:
        print("Not enough valid images.")
        return

    calibrator.calibrate()
    calibrator.plot_reprojection_errors()
    calibrator.show_pattern_centric()
    calibrator.show_undistort_example(index=0)

    # 获取手眼标定所需的外参数据
    cameraParams = calibrator.get_camera_params()
    print("\nCameraParams for hand-eye calibration:")
    print("R shape:", cameraParams['R'].shape)
    print("T shape:", cameraParams['T'].shape)

    calibrator.save_results()


if __name__ == "__main__":
    main()