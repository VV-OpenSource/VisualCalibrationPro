import cv2
import numpy as np

class LaserPlaneCalibrator:
    def __init__(self, camera_params, pattern_size=(8,5), square_size=5.0):
        """
        pattern_size: 棋盘格内角点 (列数, 行数) ，例如 (8,5) 或 (5,8)
        square_size: 格子物理尺寸，单位：毫米
        """
        self.cols_matlab = 5
        self.rows_matlab = 8
        self.square_size = square_size / 1000.0   # mm → m

        # 保存原始参数
        self.R = camera_params['R']
        self.T = camera_params['T']
        self.K = camera_params['K']
        self.dist = camera_params.get('dist', np.zeros(5))
        self.reproj_points = camera_params['reproj_points']  # (N, 40, 2)
        self.a, self.b, self.c = None, None, None
        self.mean_error = None

    def lineEqua(self, p1, p2, p3, p4):
        k1 = (p2[1] - p1[1]) / (p2[0] - p1[0])
        b1 = (p2[0]*p1[1] - p1[0]*p2[1]) / (p2[0] - p1[0])
        k2 = (p3[1] - p2[1]) / (p3[0] - p2[0])
        b2 = (p3[0]*p2[1] - p2[0]*p3[1]) / (p3[0] - p2[0])
        k3 = (p4[1] - p3[1]) / (p4[0] - p3[0])
        b3 = (p4[0]*p3[1] - p3[0]*p4[1]) / (p4[0] - p3[0])
        k4 = (p4[1] - p1[1]) / (p4[0] - p1[0])
        b4 = (p4[0]*p1[1] - p1[0]*p4[1]) / (p4[0] - p1[0])
        return k1, b1, k2, b2, k3, b3, k4, b4

    def pixAugment(self, p, c1, c2, c3, cl1, cl2, cl3, lq, charter):
        l_q1 = np.sqrt((c1[0]-p[0])**2 + (c1[1]-p[1])**2)
        l_q2 = np.sqrt((c2[0]-p[0])**2 + (c2[1]-p[1])**2)
        l_q3 = np.sqrt((c3[0]-p[0])**2 + (c3[1]-p[1])**2)

        if charter == 's':
            A = np.array([[l_q1, 0.005],
                          [l_q2, 0.010],
                          [l_q3, 0.015]])
            B = np.ones((3, 1))
            t = np.linalg.pinv(A) @ B
            lqr = 1/t[1] - t[0]*lq/t[1]
        else:  # 'l'
            l_qc1 = np.sqrt((cl1[0]-p[0])**2 + (cl1[1]-p[1])**2)
            l_qc2 = np.sqrt((cl2[0]-p[0])**2 + (cl2[1]-p[1])**2)
            l_qc3 = np.sqrt((cl3[0]-p[0])**2 + (cl3[1]-p[1])**2)
            A = np.array([[l_q1, 0.010],
                          [l_q2, 0.020],
                          [l_q3, 0.030],
                          [l_qc1, 0.005],
                          [l_qc2, 0.015],
                          [l_qc3, 0.025]])
            B = np.ones((6, 1))
            t = np.linalg.pinv(A) @ B
            lqr = 1/t[1] - t[0]*lq/t[1]
        return float(lqr)

    def inpolygon(self, x, y, xv, yv, i):
        pts = np.vstack([xv, yv]).T.astype(np.float32)
        dist = cv2.pointPolygonTest(pts, (x, y), True)
        # print("[{}] dist:{}".format(i, dist))
        return dist > -1e1   # 允许接近边界的点

    def solveLaserIntesectingPoints(self, src, corners, i, show=False):
        # 提取激光条纹
        G = src[:, :, 1].astype(np.uint8)
        img_G = (G == 255).astype(np.uint8)
        kernel = np.ones((3,3), np.uint8)
        img_G = cv2.dilate(img_G, kernel)

        y_idx, x_idx = np.where(img_G == 1)
        if len(x_idx) < 2:
            return None, None, None, None, None
        l_eq = np.polyfit(x_idx, y_idx, 1)
        laser_l_eq = l_eq
        klaser, blaser = l_eq[0], l_eq[1]
        h, w = img_G.shape
        x0, y0 = 0, blaser
        xn, yn = w, klaser * w + blaser

        # 硬编码索引（基于 5列8行 的棋盘格）
        # print("Corners shape: ", corners.shape)
        pts = corners
        
        # tmp = src.copy()
        # # 逐个高亮显示当前角点及其编号
        # for idx, pt in enumerate(pts):
        #     cv2.circle(tmp, (int(pt[0]), int(pt[1])), 8, (0, 0, 255), -1)
        #     cv2.putText(tmp, f'{idx}', (int(pt[0])+10, int(pt[1])-10), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
        #     cv2.imshow('Corner Order', tmp)
        #     # cv2.waitKey(0)
        
        p1  = pts[39]
        aa1 = pts[31]; 
        aa2 = pts[23]; 
        aa3 = pts[15]
        p2  = pts[7]
        bb01 = pts[6];  
        bb1  = pts[5]; 
        bb02 = pts[4]; 
        bb2  = pts[3]; 
        bb03 = pts[2]; 
        bb3  = pts[1]
        p4  = pts[32]
        cc1 = pts[24]; 
        cc2 = pts[16]; 
        cc3 = pts[8]
        p3  = pts[0]
        dd01 = pts[38]; 
        dd1  = pts[37]; 
        dd02 = pts[36]; 
        dd2  = pts[35]; 
        dd03 = pts[34]; 
        dd3  = pts[33]

        # 四条边方程
        k1, b1, k2, b2, k3, b3, k4, b4 = self.lineEqua(p1, p2, p3, p4)

        # 矩形区域
        xv = np.array([p1[0], p2[0], p3[0], p4[0], p1[0]])
        yv = np.array([p1[1], p2[1], p3[1], p4[1], p1[1]])

        q1 = np.array([0.0, 0.0])
        q2 = np.array([0.0, 0.0])

        def changed(p):
            return not np.allclose(p, np.array([0.0, 0.0]))

        x1 = (b1 - blaser) / (klaser - k1)
        y1 = (klaser * b1 - k1 * blaser) / (klaser - k1)
        if self.inpolygon(x1, y1, xv, yv, 1):
            q1 = np.array([x1, y1])
            l_q1 = np.sqrt((q1[0]-p1[0])**2 + (q1[1]-p1[1])**2)
            l_q1r = self.pixAugment(p1, aa1, aa2, aa3, [0,0], [0,0], [0,0], l_q1, 's')
            qr1 = np.array([0.0, l_q1r, 1.0])


        x2 = (b2 - blaser) / (klaser - k2)
        y2 = (klaser * b2 - k2 * blaser) / (klaser - k2)
        if self.inpolygon(x2, y2, xv, yv, 2) and changed(q1):
            q2 = np.array([x2, y2])
            l_q2 = np.sqrt((q2[0]-p2[0])**2 + (q2[1]-p2[1])**2)
            l_q2r = self.pixAugment(p2, bb1, bb2, bb3, bb01, bb02, bb03, l_q2, 'l')
            qr2 = np.array([l_q2r, 0.020, 1.0])
        elif self.inpolygon(x2, y2, xv, yv, 3):
            q1 = np.array([x2, y2])
            l_q2 = np.sqrt((q1[0]-p2[0])**2 + (q1[1]-p2[1])**2)
            l_q2r = self.pixAugment(p2, bb1, bb2, bb3, bb01, bb02, bb03, l_q2, 'l')
            qr1 = np.array([l_q2r, 0.020, 1.0])


        x3 = (b3 - blaser) / (klaser - k3)
        y3 = (klaser * b3 - k3 * blaser) / (klaser - k3)
        if self.inpolygon(x3, y3, xv, yv, 4) and changed(q1):
            q2 = np.array([x3, y3])
            l_q3 = np.sqrt((q2[0]-p4[0])**2 + (q2[1]-p4[1])**2)
            l_q3r = self.pixAugment(p4, cc1, cc2, cc3, [0,0], [0,0], [0,0], l_q3, 's')
            qr2 = np.array([0.035, l_q3r, 1.0])
        elif self.inpolygon(x3, y3, xv, yv, 5):
            q1 = np.array([x3, y3])
            l_q3 = np.sqrt((q1[0]-p4[0])**2 + (q1[1]-p4[1])**2)
            l_q3r = self.pixAugment(p4, cc1, cc2, cc3, [0,0], [0,0], [0,0], l_q3, 's')
            qr1 = np.array([0.035, l_q3r, 1.0])


        x4 = (b4 - blaser) / (klaser - k4)
        y4 = (klaser * b4 - k4 * blaser) / (klaser - k4)
        if self.inpolygon(x4, y4, xv, yv, 6):
            q2 = np.array([x4, y4])
            l_q1 = np.sqrt((q2[0]-p1[0])**2 + (q2[1]-p1[1])**2)
            l_q2r = self.pixAugment(p1, dd1, dd2, dd3, dd01, dd02, dd03, l_q1, 'l')
            qr2 = np.array([l_q2r, 0.0, 1.0])

        print("Q1:", q1, "Q2:", q2)
        img_q1, img_q2 = q1, q2

        if show:
            disp = src.copy()
            def draw_line(k, b, color):
                pt1 = (0, int(round(b)))
                pt2 = (w, int(round(k*w + b)))
                cv2.line(disp, pt1, pt2, color, 2)
            draw_line(k1, b1, (0, 0, 255))
            draw_line(k2, b2, (255, 0, 255))
            draw_line(k3, b3, (255, 0, 0))
            draw_line(k4, b4, (0, 255, 255))
            cv2.line(disp, (int(x0), int(y0)), (int(xn), int(yn)), (0, 255, 0), 1)
            cv2.circle(disp, (int(q1[0]), int(q1[1])), 6, (255, 0, 0), -1)
            cv2.circle(disp, (int(q2[0]), int(q2[1])), 6, (255, 0, 0), -1)
            cv2.putText(disp, f'Image {i+1}', (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255,255,255), 2)
            cv2.imshow('Laser Intersections', disp)
            cv2.waitKey(0)

        return img_q1, img_q2, qr1, qr2, laser_l_eq

    def calibrate(self, image_paths, ER, ET, show=False):
        camera_points_3d = []
        for i, img_path in enumerate(image_paths):
            img = cv2.imread(img_path)
            if img is None:
                continue
            corners = self.reproj_points[i]
            result = self.solveLaserIntesectingPoints(img, corners, i, show=show)
            if result is None or result[0] is None:
                continue
            _, _, qr1, qr2, _ = result

            R_m = ER[:,:, i]
            T_m = ET[i, :]
            print("R:\n", R_m)
            print("T:\n", T_m)
            
            R_c2w = self.R[:, :, i]   #
            T_w_c = self.T[i, :]
            R_w2c = R_c2w.T
            tvec = T_w_c.reshape(3,1) / 1000.0
            M_en = np.vstack([np.hstack([R_w2c, tvec]), [0,0,0,1]])

            print("R_c2w:\n", R_c2w)
            print("T_w_c:\n", T_w_c)
            
            Pc1 = M_en @ np.array([qr1[0], qr1[1], 0, 1]).reshape(4,1)
            Pc2 = M_en @ np.array([qr2[0], qr2[1], 0, 1]).reshape(4,1)
            camera_points_3d.append(Pc1[:3].flatten())
            camera_points_3d.append(Pc2[:3].flatten())

        if len(camera_points_3d) < 3:
            raise RuntimeError("有效交点数量不足")

        pts = np.array(camera_points_3d)
        A_mat = pts
        b_vec = -np.ones((pts.shape[0], 1))
        X, _, _, _ = np.linalg.lstsq(A_mat, b_vec, rcond=None)
        self.a, self.b, self.c = X.flatten()

        D = np.abs(pts @ X + 1) / np.sqrt(self.a**2 + self.b**2 + self.c**2)
        self.mean_error = np.mean(D)

        print(f"平面参数: a={self.a:.6f}, b={self.b:.6f}, c={self.c:.6f}")
        print(f"平均距离误差: {self.mean_error:.6f} 米")
        return self.a, self.b, self.c, self.mean_error