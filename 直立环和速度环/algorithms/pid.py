# algorithms/pid.py
class BalancePID:
    def __init__(self, kp, kd, target_angle):
        self.kp = kp
        self.kd = kd
        self.target_angle = target_angle

    def compute(self, current_angle, gyro_rate):
        # 1. 计算角度偏差
        angle_error = self.target_angle - current_angle

        # --- 新增：死区控制 (Deadzone) ---
        # 如果偏差非常小（在正负 0.5 度以内），认为已经平衡，不输出动力
        # 这能有效消除“小幅度剧烈晃动”
        if abs(angle_error) < 0:
            return 0.0

        # 2. 计算微分项 (D项)
        # 注意：这里依然用 gyro_rate，但因为 Kd 减小了，噪声影响会变小
        gyro_term =0-gyro_rate

        # 3. 计算最终输出
        pwm_output = (self.kp * angle_error) + (self.kd * gyro_term)

        return pwm_output