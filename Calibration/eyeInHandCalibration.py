import numpy as np

class HandEyeCalibrator:
    """
    手眼标定类
    输入：
        cameraParams : dict, 含 'R' (3x3xN) 和 'T' (Nx3)，
                       R 是 相机 → 世界 的旋转矩阵，T 是世界原点在相机坐标系下的坐标 (mm)
        REs          : list of 4x4 ndarray，机器人末端齐次位姿矩阵 (N 个)
        img_num      : 图像数量
        calib_num    : 循环标定次数
    """
    def __init__(self, cameraParams, REs, img_num=20, calib_num=20):
        self.R_cam = cameraParams['R']          # (3,3,N) 相机 → 世界
        self.T_cam = cameraParams['T']          # (N,3) 单位 mm
        self.REs = REs
        self.img_num = img_num
        self.calib_num = calib_num

        self.HandEye = None     # 4x4 平均手眼矩阵
        self.theta_r = None     # 相机转轴角度序列 (弧度)
        self.theta_l = None     # 末端转轴角度序列 (弧度)
        self.Angle = None       # 角度差 (度)

    @staticmethod
    def _inv_rot(R):
        """从旋转矩阵提取旋转轴(单位向量)和旋转角(弧度)"""
        m = np.sqrt((R[2,1] - R[1,2])**2 +
                    (R[0,2] - R[2,0])**2 +
                    (R[1,0] - R[0,1])**2)
        n = R[0,0] + R[1,1] + R[2,2] - 1
        theta = np.arctan2(m, n)
        if np.abs(theta) < 1e-10:
            f = np.zeros((3, 1))
        else:
            fx = (R[2,1] - R[1,2]) / (2 * np.sin(theta))
            fy = (R[0,2] - R[2,0]) / (2 * np.sin(theta))
            fz = (R[1,0] - R[0,1]) / (2 * np.sin(theta))
            f = np.array([[fx], [fy], [fz]])
        return f, theta

    @staticmethod
    def _order_he(img_num, he_num):
        """生成循环顺序矩阵 (he_num, img_num)，每行是 1..img_num 的循环排列"""
        order = np.zeros((he_num, img_num), dtype=int)
        for num_i in range(he_num):
            number = num_i
            for num_j in range(img_num):
                number += 1
                if number > img_num:
                    number = 1
                order[num_i, num_j] = number
        return order

    def calibrate(self, debug=False):
        """
        执行手眼标定，若 debug=True 则打印中间矩阵和转轴信息。
        """
        R_cam = self.R_cam
        T_cam = self.T_cam
        REs = self.REs
        img_num = self.img_num
        calib_num = self.calib_num

        order_all = self._order_he(img_num, calib_num)

        HE_list = []
        theta_r_all = []
        theta_l_all = []

        for order_num in range(calib_num):
            order = order_all[order_num] - 1   # 0-based

            kl = None   # 末端转轴 (3 x 3*(img_num-2))
            kr = None   # 相机转轴 (3 x 3*(img_num-2))
            theta_r = []
            theta_l = []

            # 1. 求转轴
            for i in range(img_num - 2):
                idx1, idx2, idx3 = order[i], order[i+1], order[i+2]

                # --- 相机转轴 (修正：使用世界→相机的旋转矩阵) ---
                Rr1 = R_cam[:, :, idx1]      # 相机 → 世界
                Tr1 = T_cam[idx1, :]          # mm
                R_w2c1 = Rr1.T                # 世界 → 相机  （与 MATLAB 一致）
                H1 = np.block([[R_w2c1, (Tr1 / 1000.0).reshape(3,1)], [0,0,0,1]])

                Rr2 = R_cam[:, :, idx2]
                Tr2 = T_cam[idx2, :]
                R_w2c2 = Rr2.T
                H2 = np.block([[R_w2c2, (Tr2 / 1000.0).reshape(3,1)], [0,0,0,1]])

                Rr3 = R_cam[:, :, idx3]
                Tr3 = T_cam[idx3, :]
                R_w2c3 = Rr3.T
                H3 = np.block([[R_w2c3, (Tr3 / 1000.0).reshape(3,1)], [0,0,0,1]])

                # 相机运动: H1 * inv(H2)  (与 MATLAB 的 H1/H2 等价)
                Rrt1 = H1 @ np.linalg.inv(H2)
                Rrt2 = H2 @ np.linalg.inv(H3)

                fr1, thetar1 = self._inv_rot(Rrt1[:3, :3])
                fr2, thetar2 = self._inv_rot(Rrt2[:3, :3])
                fr3 = np.cross(fr1.flatten(), fr2.flatten()).reshape(3,1)

                if kr is None:
                    kr = np.hstack([fr1, fr2, fr3])
                else:
                    kr = np.hstack([kr, fr1, fr2, fr3])
                theta_r.extend([thetar1, thetar2])

                # --- 末端转轴 (不变) ---
                Re1 = REs[idx1]
                Re2 = REs[idx2]
                Re3 = REs[idx3]

                Ret1 = np.linalg.inv(Re1) @ Re2
                Ret2 = np.linalg.inv(Re2) @ Re3
                Rlt1 = Ret1[:3, :3]
                Rlt2 = Ret2[:3, :3]

                fl1, thetal1 = self._inv_rot(Rlt1)
                fl2, thetal2 = self._inv_rot(Rlt2)
                fl3 = np.cross(fl1.flatten(), fl2.flatten()).reshape(3,1)

                if kl is None:
                    kl = np.hstack([fl1, fl2, fl3])
                else:
                    kl = np.hstack([kl, fl1, fl2, fl3])
                theta_l.extend([thetal1, thetal2])

                if debug:
                    print(f'\n图像 {idx1+1}-{idx2+1}-{idx3+1}:')
                    # print('  Rrt1 (相机运动):\n', Rrt1[:3,:3])
                    # print('  Rrt2:\n', Rrt2[:3,:3])
                    # print('  Ret1 (末端运动):\n', Ret1[:3,:3])
                    # print('  Ret2:\n', Ret2[:3,:3])
                    print(f'  相机转轴角度: {thetar1:.4f} rad ({np.rad2deg(thetar1):.2f}°), '
                          f'{thetar2:.4f} rad ({np.rad2deg(thetar2):.2f}°)')
                    print(f'  末端转轴角度: {thetal1:.4f} rad ({np.rad2deg(thetal1):.2f}°), '
                          f'{thetal2:.4f} rad ({np.rad2deg(thetal2):.2f}°)')
                    print(f'  相机转轴向量: {fr1.ravel()}, {fr2.ravel()}')
                    print(f'  末端转轴向量: {fl1.ravel()}, {fl2.ravel()}')

            # 2. 求旋转关系
            Rm = kl @ np.linalg.pinv(kr)

            # 3. 求平移关系
            Prs = None
            Pls = None
            for i in range(img_num - 1):
                idx1, idx2 = order[i], order[i+1]

                # 末端
                Re1 = REs[idx1]
                Re2 = REs[idx2]
                Ret = np.linalg.inv(Re1) @ Re2
                Pli = Ret[:3, 3]
                Rli = Ret[:3, :3]

                # 相机 (同样使用世界→相机的变换)
                Rr1 = R_cam[:, :, idx1]
                Tr1 = T_cam[idx1, :]
                R_w2c1 = Rr1.T
                H1 = np.block([[R_w2c1, (Tr1 / 1000.0).reshape(3,1)], [0,0,0,1]])

                Rr2 = R_cam[:, :, idx2]
                Tr2 = T_cam[idx2, :]
                R_w2c2 = Rr2.T
                H2 = np.block([[R_w2c2, (Tr2 / 1000.0).reshape(3,1)], [0,0,0,1]])

                Hlt = H1 @ np.linalg.inv(H2)
                Pri = Hlt[:3, 3]

                Pr = Pli.reshape(3,1) - Rm @ Pri.reshape(3,1)
                Pl = np.eye(3) - Rli

                if Prs is None:
                    Prs = Pr
                    Pls = Pl
                else:
                    Prs = np.vstack([Prs, Pr])
                    Pls = np.vstack([Pls, Pl])

            Pm = np.linalg.pinv(Pls) @ Prs
            H_E = np.block([[Rm, Pm.reshape(3,1)],
                            [0, 0, 0, 1]])
            HE_list.append(H_E.flatten())

            theta_r_all.extend(theta_r)
            theta_l_all.extend(theta_l)

        # 平均手眼矩阵
        HE_stack = np.array(HE_list)
        HE_mean = np.mean(HE_stack, axis=0).reshape(4,4)
        self.HandEye = HE_mean

        self.theta_r = np.array(theta_r_all)
        self.theta_l = np.array(theta_l_all)
        self.Angle = (self.theta_r - self.theta_l) * 180.0 / np.pi

        return self.HandEye