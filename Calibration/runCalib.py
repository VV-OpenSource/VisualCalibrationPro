import numpy as np
import cv2
import glob
import os
import re
from cameraCalibration import CameraCalibrator
from eyeInHandCalibration import HandEyeCalibrator
from laserPlaneCalibration import LaserPlaneCalibrator
import scipy.io as sio

# ---------- 辅助函数：生成齐次变换矩阵 ----------
def rot_x(theta_deg):
    theta = np.deg2rad(theta_deg)
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[1, 0, 0, 0],
                     [0, c, -s, 0],
                     [0, s, c, 0],
                     [0, 0, 0, 1]])

def rot_y(theta_deg):
    theta = np.deg2rad(theta_deg)
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[c, 0, s, 0],
                     [0, 1, 0, 0],
                     [-s, 0, c, 0],
                     [0, 0, 0, 1]])

def rot_z(theta_deg):
    theta = np.deg2rad(theta_deg)
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[c, -s, 0, 0],
                     [s, c, 0, 0],
                     [0, 0, 1, 0],
                     [0, 0, 0, 1]])

def trans(x, y, z):
    return np.array([[1, 0, 0, x],
                     [0, 1, 0, y],
                     [0, 0, 1, z],
                     [0, 0, 0, 1]])

# ---------- 构造机器人末端位姿（20个） ----------
def create_REs():
    """返回 REs 列表，每个元素为 4x4 齐次矩阵"""
    REs = []
    # RE1
    REs.append(trans(0.9638, -0.0278, 0.6189) @ rot_z(179.1) @ rot_y(36.0) @ rot_x(-179.0))
    # RE2   
    REs.append(trans(0.9619, -0.0113, 0.6118) @ rot_z(-156.3) @ rot_y(33.1) @ rot_x(-162.0))
    # RE3
    REs.append(trans(0.9556, 0.0050, 0.6039) @ rot_z(-138.8) @ rot_y(26.9) @ rot_x(-151.6))
    # RE4
    REs.append(trans(0.9412, -0.0060, 0.5954) @ rot_z(-123.0) @ rot_y(22.8) @ rot_x(-145.9))
    # RE5
    REs.append(trans(0.9350, -0.0170, 0.5871) @ rot_z(-123.4) @ rot_y(23.0) @ rot_x(-143.5))
    # RE6
    REs.append(trans(0.9290, -0.0299, 0.5757) @ rot_z(-116.8) @ rot_y(21.5) @ rot_x(-140.5))
    # RE7
    REs.append(trans(0.9159, -0.0390, 0.5653) @ rot_z(-123.5) @ rot_y(29.8) @ rot_x(-143.4))
    # RE8
    REs.append(trans(0.9099, -0.0490, 0.5597) @ rot_z(-128.1) @ rot_y(34.7) @ rot_x(-146.5))
    # RE9
    REs.append(trans(0.9097, -0.0709, 0.5557) @ rot_z(-132.1) @ rot_y(38.8) @ rot_x(-150.4))
    # RE10
    REs.append(trans(0.9103, -0.0797, 0.5632) @ rot_z(-130.4) @ rot_y(39.5) @ rot_x(-151.3))
    # RE11
    REs.append(trans(1.0568, -0.0427, 0.6667) @ rot_z(164.2) @ rot_y(22.8) @ rot_x(171.9))
    # RE12
    REs.append(trans(1.0696, -0.0575, 0.6717) @ rot_z(149.3) @ rot_y(16.4) @ rot_x(165.2))
    # RE13
    REs.append(trans(1.0783, -0.0874, 0.6751) @ rot_z(138.7) @ rot_y(10.4) @ rot_x(160.2))
    # RE14
    REs.append(trans(1.1014, -0.1063, 0.6824) @ rot_z(-140.8) @ rot_y(18.5) @ rot_x(-175.9))
    # RE15
    REs.append(trans(1.0741, -0.1318, 0.6675) @ rot_z(-141.7) @ rot_y(23.7) @ rot_x(-177.0))
    # RE16
    REs.append(trans(1.0503, -0.1337, 0.6531) @ rot_z(-138.9) @ rot_y(26.3) @ rot_x(-173.3))
    # RE17
    REs.append(trans(1.0252, -0.0466, 0.6530) @ rot_z(150.3) @ rot_y(23.1) @ rot_x(163.5))
    # RE18
    REs.append(trans(0.9705, -0.0365, 0.6167) @ rot_z(136.2) @ rot_y(27.4) @ rot_x(154.0))
    # RE19
    REs.append(trans(0.9625, -0.0405, 0.6102) @ rot_z(125.4) @ rot_y(23.6) @ rot_x(147.9))
    # RE20
    REs.append(trans(0.9457, -0.0277, 0.5934) @ rot_z(117.3) @ rot_y(21.9) @ rot_x(142.8))
    return REs

# ---------- 主程序 ----------
def main():
    # 1. 相机标定参数
    pattern_size = (8, 5)               # 内角点数
    square_size = 5.0                   # 格子尺寸 (cm)
    image_dir = "/home/vv/workspaces/VisualCalibrationPro/1.IMG/20190505/C"
    detection_method = 'auto'           # 使用自动检测（先 SB 后鲁棒）

    # 2. 准备图像路径（自然排序，确保与末端位姿一一对应）
    def natural_sort_key(s):
        return [int(c) if c.isdigit() else c.lower() for c in re.split('([0-9]+)', os.path.basename(s))]
    image_paths = sorted(glob.glob(os.path.join(image_dir, "*.jpg")) +
                         glob.glob(os.path.join(image_dir, "*.png")), key=natural_sort_key)
    print(f"找到 {len(image_paths)} 张图像")

    # 3. 相机标定
    calibrator = CameraCalibrator(pattern_size, square_size, detection_method)
    calibrator.detect_corners(image_paths, subpix=True, show=False)   # 可视化，按任意键继续

    if len(calibrator.objpoints) < 5:
        print("有效图像不足，退出。")
        return

    calibrator.calibrate()
    # calibrator.plot_reprojection_errors()
    # calibrator.show_pattern_centric()
    # calibrator.save_results('camera_calib.npz')

    # # 4. 获取手眼标定所需的外参（旋转矩阵 (3,3,N) 和平移向量 (N,3) 单位 mm）
    cameraParams = calibrator.get_camera_params()
    # print("\n===== 第一帧外参 (OpenCV) =====")
    # print("R_cam2world:")
    # print(cameraParams['R'][:, :, 0])
    # print("T (mm):")
    # print(cameraParams['T'][0, :])
    # # 2. 加载 MATLAB 相机外参
    data = sio.loadmat('/home/vv/workspaces/VisualCalibrationPro/camera_extrinsics.mat')
    R_matlab = data['R']   # 形状 (3,3,N)
    T_matlab = data['T']   # 形状 (N,3)
    
    # # 注意：确保 R 是相机→世界。若 MATLAB 中是世界→相机，则需 R = R.T
    # # 但经过我们之前分析，MATLAB 的 RotationMatrices 就是相机→世界。
    # cameraParams = {
    #     'R': R_matlab,
    #     'T': T_matlab
    # }

    # 5. 准备机器人末端位姿
    REs = create_REs()
    if len(REs) != len(image_paths):
        print("警告：末端位姿数量与图像数量不一致！")
        return

    # 6. 手眼标定
    print("\n开始手眼标定...")
    he_calib = HandEyeCalibrator(cameraParams, REs, img_num=len(image_paths), calib_num=len(image_paths))
    HandEye = he_calib.calibrate(False)

    print("\n========== 手眼标定结果 ==========")
    print("手眼矩阵 (4x4):")
    np.set_printoptions(precision=6, suppress=True)
    print(HandEye)

    # print(f"\n相机转轴角度序列 (弧度):\n{he_calib.theta_r[:5]} ... (显示前5个)")
    # print(f"末端转轴角度序列 (弧度):\n{he_calib.theta_l[:5]} ... (显示前5个)")
    # print(f"角度误差 (度):\n{he_calib.Angle[:5]} ... (显示前5个)")
    
    calib = LaserPlaneCalibrator(cameraParams, pattern_size=(8,5), square_size=5.0)
    calib.calibrate(image_paths, R_matlab, T_matlab, show=False)

if __name__ == "__main__":
    main()