class KalmanFilter:
    def __init__(self):
        # --- STM32 filter.c 参数复刻 ---
        self.Q_angle = 0.001  # 过程噪声（角度）
        self.Q_gyro = 0.003   # 过程噪声（偏差）
        self.R_angle = 0.3    # 测量噪声（关键！）
        self.dt = 0.005       # 5ms 采样周期

        # 状态量
        self.angle = 0.0      # 角度
        self.bias = 0.0       # 陀螺仪零漂
        self.P = [[1.0, 0.0], [0.0, 1.0]] # 协方差矩阵

    def compute(self, acc_angle, gyro_rate, dt=None):
        # 如果传入了真实的 dt，就更新一下（虽然 STM32 是锁死 0.005 的）
        if dt is not None:
            self.dt = dt

        # 1. 先验估计
        self.angle += (gyro_rate - self.bias) * self.dt

        # 2. 协方差微分 (Pdot)
        # Pdot[0] = Q_angle - P[0][1] - P[1][0]
        # Pdot[1] = -P[1][1]
        # Pdot[2] = -P[1][1]
        # Pdot[3] = Q_gyro

        P00_temp = self.P[0][0]
        P01_temp = self.P[0][1]
        P10_temp = self.P[1][0]
        P11_temp = self.P[1][1]

        self.P[0][0] += (self.Q_angle - P01_temp - P10_temp) * self.dt
        self.P[0][1] += (-P11_temp) * self.dt
        self.P[1][0] += (-P11_temp) * self.dt
        self.P[1][1] += (self.Q_gyro) * self.dt

        # 3. 计算卡尔曼增益 K
        angle_err = acc_angle - self.angle
        E = self.R_angle + self.P[0][0]

        K0 = self.P[0][0] / E
        K1 = self.P[1][0] / E

        # 4. 后验估计 (修正)
        self.angle += K0 * angle_err
        self.bias  += K1 * angle_err

        # 5. 更新协方差矩阵
        P00_temp = self.P[0][0]
        P01_temp = self.P[0][1]

        self.P[0][0] -= K0 * P00_temp
        self.P[0][1] -= K0 * P01_temp
        self.P[1][0] -= K1 * P00_temp
        self.P[1][1] -= K1 * P01_temp

        return self.angle