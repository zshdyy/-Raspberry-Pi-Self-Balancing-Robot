# config.py (更新版)

# --- 树莓派 GPIO (BCM编码) ---
PIN_MOTOR_L_PWM = 12
PIN_MOTOR_L_IN1 = 5
PIN_MOTOR_L_IN2 = 6

PIN_MOTOR_R_PWM = 16
PIN_MOTOR_R_IN1 = 26
PIN_MOTOR_R_IN2 = 19

PIN_ENC_L_A = 20
PIN_ENC_L_B = 21
PIN_ENC_R_A = 27
PIN_ENC_R_B = 17

# --- I2C ---
IMU_ADDRESS = 0x68
IMU_BUS = 1

# --- 机械参数 ---
# 这里填你刚才测出的静止角度，如果是-7就填-7
# 稍后小车如果往一边跑，就微调这个值
MECHANICAL_ZERO_ANGLE = -0.5

# --- 电机物理参数 ---
# 这是克服静摩擦力需要的最小 PWM
# 建议先设为 1200 左右 (假设满量程10000)，根据实际情况调整
MOTOR_BASE_PWM = 0
# --- PID 参数 (直立环) ---
# 这是起步参数，可能需要微调
# Kp: 比例项，负责“回复力”，太小站不起来，太大高频抖动
# Kd: 微分项，负责“阻尼”，太小低频晃动，太大噪声大
BALANCE_KP = 550
BALANCE_KD = 35

# --- 速度环 PID 参数 (新增) ---
# 速度环通常运行频率较低 (10ms一次)，或者参数要给小一点
# 这里的参数需要你根据实际调试：
# 如果车子往一个方向跑停不下来，说明 VELOCITY_KI 太小
# 如果车子前后以很低频率摆动（点头），说明 VELOCITY_KP 太大
VELOCITY_KP = 50
VELOCITY_KI = 0.1